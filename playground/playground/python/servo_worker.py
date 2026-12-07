"""Official STS SDK bridge: connect/read, Run a complete pose, Stop and hold."""
import json
import math
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[6]
SDK = Path(os.environ.get('GENKI_SERVO_SDK', str(ROOT / 'SDK/ftservo-wiki/sdk/FTServo_Python')))
sys.path.insert(0, str(SDK))
from scservo_sdk import (GroupSyncRead, GroupSyncWrite, PortHandler, SMS_STS_ACC,
                         SMS_STS_GOAL_POSITION_L, SMS_STS_GOAL_SPEED_L, sms_sts)

port = None
servo = None
max_torque = {}
speed_scales = {}
servo_phases = {}
prepared = set()
pid_baseline = {}
teaching = False
teleop = None
leader_connection = None
individual_read_buses = set()
SPEED = 200
ACCELERATION = 10
POLICY = json.loads((Path(__file__).resolve().parents[1] / 'hardwarePolicy.json').read_text())

def word(data, index):
    return data[index] | data[index + 1] << 8

def alarm_message(code):
    names = [name for mask, name in POLICY['alarmBits'] if code & mask]
    unknown = code & ~sum(mask for mask, _ in POLICY['alarmBits'])
    if unknown:
        names.append(f'未知报警0x{unknown:x}')
    return '、'.join(names)

def read_response(sid, address, count, device=None):
    device = servo if device is None else device
    # Read requests are safe to retry. Never retry an uncertain motion write.
    for _ in range(2):
        data, comm, error = device.readTxRx(sid, address, count)
        if comm == 0:
            if len(data) != count:
                raise RuntimeError(f'{sid}号回复数据长度异常：{len(data)}/{count}')
            # A device alarm is not a transport failure. Keep its valid telemetry.
            return data, error
    raise RuntimeError(f'{sid}号通信读取失败: comm={comm}, error={error}')

def read(sid, address, count, allow_alarm=False):
    data, error = read_response(sid, address, count)
    if error and not allow_alarm:
        raise RuntimeError(f'{sid}号{alarm_message(error)}（报警码{error}）')
    return data

def sample(sid, device=None):
    d, packet_error = read_response(sid, 40, 31, device)
    return decode_sample(sid, d, packet_error)

def decode_sample(sid, d, packet_error):
    position = word(d, 16)
    if not 0 <= position <= 4095:
        raise RuntimeError(f'{sid}号位置范围异常')
    status = d[25] | packet_error
    return dict(id=sid, position=position, voltage=d[22]/10, temperature=d[23],
                status=status, register_status=d[25], packet_error=packet_error,
                alarm_message=alarm_message(status), torque=d[0], moving=d[26],
                acceleration=d[1], goal_speed=word(d, 6), torque_limit=word(d, 8))

def read_pid():
    rows = []
    for sid in range(1, 7):
        try:
            d, alarm = read_response(sid, 21, 13)
            lock, lock_alarm = read_response(sid, 55, 1)
            rows.append(dict(id=sid, P=d[0], I=d[2], D=d[1], mode=d[12], lock=lock[0], alarm=alarm | lock_alarm))
        except Exception as error:
            rows.append(dict(id=sid, error=str(error)))
    return dict(rows=rows, baseline=[dict(id=sid, **values) for sid, values in sorted(pid_baseline.items())])

def validate_pid(values):
    if not isinstance(values, dict) or set(values) != {'P', 'I', 'D'}:
        raise ValueError('PID需要P、I、D三个参数')
    if any(type(value) is not int or not 0 <= value <= 254 for value in values.values()):
        raise ValueError('PID原始值必须为0～254的整数')

def change_pid(values=None, restore=False):
    if restore:
        if len(pid_baseline) != 6:
            raise ValueError('缺少本次连接的原始PID，不能恢复')
        targets = {sid: dict(gains) for sid, gains in pid_baseline.items()}
    else:
        validate_pid(values)
        targets = {sid: dict(values) for sid in range(1, 7)}
    for gains in targets.values():
        validate_pid(gains)
    before = read_pid()
    # Complete preflight for every joint before the first parameter write.
    for row in before['rows']:
        sid = row['id']
        if row.get('error'):
            raise RuntimeError(row['error'])
        if row['mode'] != 0 or row['lock'] != 1:
            raise RuntimeError(f'{sid}号模式或写入锁不符；不解锁EEPROM，未修改PID')
        live = sample(sid)
        if not restore and (row['alarm'] or live['status'] or live['moving']):
            raise RuntimeError(f'{sid}号存在报警或仍在运动；请先停止，未修改PID')
        if not restore and not 6 <= live['voltage'] <= 7.4:
            raise RuntimeError(f'{sid}号供电异常：{live["voltage"]}V；未修改PID')
    attempted, failures = [], []
    for row in before['rows']:
        sid = row['id']; target = targets[sid]
        if all(row[key] == target[key] for key in ('P', 'I', 'D')):
            continue
        try:
            # Lock stays 1. This model accepts volatile changes without EEPROM unlock.
            lock = read(sid, 55, 1, allow_alarm=restore)
            if lock[0] != 1:
                raise RuntimeError(f'{sid}号写入锁发生变化，取消后续PID写入')
            if not restore:
                live = sample(sid)
                if live['status'] or live['moving']:
                    raise RuntimeError(f'{sid}号状态变化，取消后续PID写入')
            attempted.append(sid)
            # Hardware register order is P, D, I; the interface always uses P, I, D.
            comm, alarm = servo.writeTxRx(sid, 21, 3, [target['P'], target['D'], target['I']])
            if comm != 0 or (alarm and not restore):
                raise RuntimeError(f'{sid}号PID写入回包异常：comm={comm}, alarm={alarm}；不自动重发')
            d, alarm = read_response(sid, 21, 3)
            if d != [target['P'], target['D'], target['I']]:
                raise RuntimeError(f'{sid}号PID读回不一致；不自动重发')
            if alarm and not restore:
                raise RuntimeError(f'{sid}号{alarm_message(alarm)}；取消后续PID写入')
        except Exception as error:
            failures.append(str(error)); break
    after = read_pid()
    verified = not failures and all(not row.get('error') and row['lock'] == 1 and
                    all(row[key] == targets[row['id']][key] for key in ('P', 'I', 'D')) for row in after['rows'])
    if not verified and not failures:
        failures.append('六个舵机的PID未全部读回确认')
    return dict(**after, verified=verified, attempted_ids=attempted, errors=failures,
                action='restore' if restore else 'apply', before=before['rows'])

def write(sid, address, value, size=1):
    if address not in (40, 48) or (address == 40 and value not in (0, 1)):
        raise ValueError('禁止写入此寄存器')
    fn = servo.write1ByteTxRx if size == 1 else servo.write2ByteTxRx
    comm, error = fn(sid, address, value)
    if comm != 0 or error != 0:
        raise RuntimeError(f'{sid}号写入回包异常: comm={comm}, error={error}；不自动重发')

def sync_positions(positions, speeds=None, *, acceleration=ACCELERATION, maximum_speed=False):
    """Only SRAM 41..47; all selected goals travel in one SDK sync-write packet."""
    servo.groupSyncWrite.clearParam()
    try:
        for sid, position in positions.items():
            velocity = speeds[sid-1] if speeds is not None else 20
            speed = 0 if maximum_speed else max(1, round(velocity / speed_scales.get(sid, .0876)))
            acc = 0 if maximum_speed else acceleration
            if not servo.SyncWritePosEx(sid, position, speed, acc):
                raise RuntimeError(f'{sid}号目标打包失败')
        comm = servo.groupSyncWrite.txPacket()
        if comm != 0:
            raise RuntimeError(f'目标发送失败: comm={comm}；不自动重发')
    finally:
        servo.groupSyncWrite.clearParam()

def sync_goal_positions(positions):
    """LeRobot-style position-only Sync Write; preserve each servo's speed profile."""
    writer = GroupSyncWrite(servo, SMS_STS_GOAL_POSITION_L, 2)
    try:
        for sid, position in positions.items():
            if type(position) is not int or not 0 <= position <= 4095:
                raise ValueError(f'{sid}号目标位置无效')
            if not writer.addParam(sid, [position & 0xff, (position >> 8) & 0xff]):
                raise RuntimeError(f'{sid}号目标打包失败')
        comm = writer.txPacket()
        if comm != 0:
            raise RuntimeError(f'目标发送失败: comm={comm}；不自动重发')
    finally:
        writer.clearParam()

def read_motion_profile():
    """Read-only diagnostic: phase map and current RAM speed profile."""
    rows = []
    for sid in range(1, 7):
        try:
            phase = read(sid, 18, 1, allow_alarm=True)[0]
            maximum_speed = read(sid, 84, 1)[0]
            minimum_speed = read(sid, 83, 1)[0]
            acceleration_limit = read(sid, 85, 1)[0]
            acceleration_multiplier = read(sid, 86, 1)[0]
            acceleration = read(sid, 41, 1)[0]
            goal_speed = word(read(sid, 46, 2), 0)
            moving = read(sid, 66, 1)[0]
            rows.append(dict(id=sid, phase=phase, maximum_speed=maximum_speed,
                             minimum_speed=minimum_speed, acceleration_limit=acceleration_limit,
                             acceleration_multiplier=acceleration_multiplier,
                             acceleration=acceleration, goal_speed=goal_speed, moving=moving))
        except Exception as error:
            rows.append(dict(id=sid, error=str(error)))
    return rows

def prepare_teleop_motion_profile(live):
    """Clear stale web speed/acceleration targets before position-only teleop."""
    acceleration = GroupSyncWrite(servo, SMS_STS_ACC, 1)
    speed = GroupSyncWrite(servo, SMS_STS_GOAL_SPEED_L, 2)
    expected_speeds = {}
    try:
        for axis in live:
            sid = axis['id']
            phase = servo_phases[sid]
            maximum_speed = read(sid, 84, 1)[0]
            # Goal speed 0 is "highest speed" only on phase BIT3. Without that
            # bit, 0 means stop, so use the servo's own maximum-speed limit.
            goal_speed = 0 if phase & 8 else maximum_speed
            if goal_speed == 0 and (phase & 8) == 0:
                raise RuntimeError(f'{sid}号舵机速度上限读数为0，当前相位设置下无法请求硬件最高速度')
            expected_speeds[sid] = goal_speed
            if not acceleration.addParam(sid, [0]):
                raise RuntimeError(f'{sid}号最大加速度配置打包失败')
            if not speed.addParam(sid, [goal_speed & 0xff, (goal_speed >> 8) & 0xff]):
                raise RuntimeError(f'{sid}号硬件最大速度配置打包失败')
        comm = acceleration.txPacket()
        if comm != 0:
            raise RuntimeError(f'舵机最大加速度配置发送失败: comm={comm}；不自动重发')
        comm = speed.txPacket()
        if comm != 0:
            raise RuntimeError(f'舵机硬件最大速度配置发送失败: comm={comm}；不自动重发')
        # Read the actual RAM values back instead of assuming the sync write
        # reached every servo (the previous fix did not verify this).
        applied = []
        for axis in live:
            sid = axis['id']
            acc = read(sid, 41, 1)[0]
            speed_value = word(read(sid, 46, 2), 0)
            expected = expected_speeds[sid]
            if acc != 0 or speed_value != expected:
                raise RuntimeError(f'{sid}号速度/加速度未生效：acc={acc}, speed={speed_value}, 期望 acc=0, speed={expected}')
            applied.append(dict(id=sid, acceleration=acc, goal_speed=speed_value))
        return applied
    finally:
        acceleration.clearParam()
        speed.clearParam()

def stop_motion():
    # Stop must remain callable even after a partial Run or an earlier read fault.
    holds = {}
    failures = []
    for sid in range(1, 7):
        try:
            s = sample(sid)
            if s['torque'] == 1:
                holds[sid] = s['position']
        except Exception as error:
            failures.append(str(error))
    if holds:
        try:
            sync_positions(holds)
            # Alarms may still be present; verify the hold target without clearing them.
            for sid, position in holds.items():
                if word(read(sid, 42, 2, allow_alarm=True), 0) != position:
                    failures.append(f'{sid}号停止目标未确认')
        except Exception as error:
            failures.append(str(error))
    if failures:
        raise RuntimeError('；'.join(failures))
    return dict(held_ids=list(holds), goals_verified=True)

def validate_positions(positions):
    if not isinstance(positions, list) or len(positions) != 6 or any(type(p) is not int or not 0 <= p <= 4095 for p in positions):
        raise ValueError('六个目标位置必须为有效编码器值')
    for index, position in enumerate(positions):
        angle = (position - 2048) * 360 / 4096 * POLICY['directions'][index] - POLICY['zeroOffsetsDeg'][index]
        minimum, maximum = POLICY['jointLimits'][index]
        if not minimum <= angle <= maximum:
            raise ValueError(f'{index+1}号目标超出软件限位 {minimum}°～{maximum}°')

def validate_pose(positions, speeds):
    validate_positions(positions)
    if not isinstance(speeds, list) or len(speeds) != 6 or any(type(v) not in (int, float) or not 0 < v <= 180 for v in speeds):
        raise ValueError('关节速度无效')

def run_pose(positions, speeds=None, live=None, before_write=None, *, min_voltage=6.0,
             acceleration=ACCELERATION):
    if speeds is None:
        speeds = [20] * 6
    try:
        return checked_run_pose(positions, speeds, live, before_write, min_voltage=min_voltage,
                                acceleration=acceleration)
    except Exception as error:
        # Preflight failures are known rejections; only the write section marks uncertainty.
        if not hasattr(error, 'motion_uncertain'):
            error.motion_uncertain = False
        raise

def run_act_target(angles, live=None):
    if not isinstance(angles,list) or len(angles)!=6 or any(type(v) not in (int,float) or not math.isfinite(v) for v in angles):
        raise ValueError('ACT六轴目标无效')
    positions=[];applied=[];clipped=[]
    for index,angle in enumerate(angles):
        minimum,maximum=POLICY['jointLimits'][index]
        target=min(max(angle,minimum),maximum)
        if target!=angle:
            clipped.append(dict(joint=index+1,requested=angle,applied=target))
        applied.append(target)
        raw=round(2048 + (target + POLICY['zeroOffsetsDeg'][index]) * POLICY['directions'][index] * 4096 / 360)
        if not 0<=raw<=4095:raise ValueError('ACT目标超出舵机编码器范围')
        positions.append(raw)
    if live is None:
        live=[sample(sid) for sid in range(1,7)]
    if len(live)!=6 or [item.get('id') for item in live]!=list(range(1,7)):
        raise ValueError('ACT从臂反馈不完整')
    for item in live:
        if item['status']:raise RuntimeError(f"{item['id']}号{item['alarm_message']}；ACT推理已停止")
        if not 5.0<=item['voltage']<=7.4:raise RuntimeError(f"从臂{item['id']}号电压 {item['voltage']:.1f} V 超出 5.0–7.4 V")
    if any(type(max_torque.get(sid)) is not int or not 1<=max_torque[sid]<=1000 for sid in range(1,7)):
        raise RuntimeError('缺少舵机原有转矩设置，请重新连接')
    try:
        for sid in range(1,7):
            if sid not in prepared:
                write(sid,48,max_torque[sid],2);prepared.add(sid)
        enabling=[item for item in live if item['torque']==0]
        if enabling:
            sync_positions({item['id']:item['position'] for item in enabling})
            for item in enabling:
                write(item['id'],40,1)
        sync_positions({sid:position for sid,position in enumerate(positions,1)},maximum_speed=True)
        return {'sent':True,'positions':positions,'angles':applied,'clipped':clipped}
    except Exception as error:
        failure=RuntimeError(str(error));failure.motion_uncertain=True
        try:stop_motion()
        except Exception as stopped:failure.args=(f'{error}；停止也未确认：{stopped}',)
        raise failure from error

def checked_run_pose(positions, speeds, live=None, before_write=None, *, min_voltage=6.0,
                     acceleration=ACCELERATION):
    validate_pose(positions, speeds)
    if live is None:
        live = [sample(sid) for sid in range(1, 7)]
    for s in live:
        if s['status']:
            raise RuntimeError(f"{s['id']}号{s['alarm_message']}（报警码{s['status']}）；未发送新目标")
        if not min_voltage <= s['voltage'] <= 7.4:
            raise RuntimeError(f"{s['id']}号供电异常：{s['voltage']}V；未发送新目标")
    if any(type(max_torque.get(sid)) is not int or not 1 <= max_torque[sid] <= 1000 for sid in range(1, 7)):
        raise RuntimeError('缺少舵机原有转矩设置，请重新连接')
    if before_write:
        before_write()
    try:
        # Prepare each servo once per connection. Already-enabled joints retarget
        # directly on subsequent drag/key frames; do not brake them at each update.
        for sid in range(1, 7):
            if sid not in prepared:
                write(sid, 48, max_torque[sid], 2)
                prepared.add(sid)
        enabling = [s for s in live if s['torque'] == 0]
        if enabling:
            sync_positions({s['id']: s['position'] for s in enabling})
        for s in enabling:
            sid = s['id']
            if word(read(sid, 42, 2), 0) != s['position']:
                raise RuntimeError(f'{sid}号当前位置预置未确认')
            if before_write:
                before_write()
            write(sid, 40, 1)
        if before_write:
            before_write()
        sync_positions({sid: positions[sid-1] for sid in range(1, 7)}, speeds, acceleration=acceleration)
        for sid in range(1, 7):
            if word(read(sid, 42, 2), 0) != positions[sid-1]:
                raise RuntimeError(f'{sid}号目标寄存器读回不一致')
        return dict(sent=True, positions=positions)
    except Exception as error:
        failure = RuntimeError(str(error))
        failure.motion_uncertain = True
        try:
            stop_motion()
        except Exception as stop_error:
            failure.args = (f'{error}；停止也未确认：{stop_error}',)
            raise failure from error
        failure.args = (f'{error}；已尝试保持当前位置',)
        raise failure from error

def run_teleop_target(positions, live, before_write=None):
    """Write position plus the hardware max acceleration/speed each frame."""
    validate_positions(positions)
    if len(live) != 6 or [axis.get('id') for axis in live] != list(range(1, 7)):
        raise ValueError('遥操作从臂反馈不完整')
    for axis in live:
        if axis['status']:
            raise RuntimeError(f"{axis['id']}号{axis['alarm_message']}；遥操作已停止")
        if not TELEOP_MIN_VOLTAGE <= axis['voltage'] <= MOTION_MAX_VOLTAGE:
            raise RuntimeError(f"从臂{axis['id']}号电压 {axis['voltage']:.1f} V，超出供电检查范围")
    if any(type(max_torque.get(sid)) is not int or not 1 <= max_torque[sid] <= 1000 for sid in range(1, 7)):
        raise RuntimeError('缺少舵机原有转矩设置，请重新连接')
    if before_write:
        before_write()
    try:
        for sid in range(1, 7):
            if sid not in prepared:
                write(sid, 48, max_torque[sid], 2)
                prepared.add(sid)
        enabling = [axis for axis in live if axis['torque'] == 0]
        if enabling:
            # Preset the current position with the same max-speed packet used
            # below; enabling torque can reset the RAM speed profile.
            sync_positions({axis['id']: axis['position'] for axis in enabling}, maximum_speed=True)
            for axis in enabling:
                sid = axis['id']
                if word(read(sid, 42, 2), 0) != axis['position']:
                    raise RuntimeError(f'{sid}号当前位置预置未确认')
                if before_write:
                    before_write()
                write(sid, 40, 1)
        if before_write:
            before_write()
        # The STS firmware restores its previous RAM acceleration/speed on the
        # first position/torque-enable write. A position-only packet therefore
        # reverted the profile to the old slow values (acc=10, speed=228) and
        # made following feel inconsistent. Write position, acceleration=0 and
        # speed=0 (hardware maximum) in the same SyncWrite packet every frame.
        sync_positions({sid: positions[sid - 1] for sid in range(1, 7)}, maximum_speed=True)
        return dict(sent=True, positions=positions)
    except Exception as error:
        failure = RuntimeError(str(error))
        failure.motion_uncertain = True
        try:
            stop_motion()
        except Exception as stop_error:
            failure.args = (f'{error}；停止也未确认：{stop_error}',)
            raise failure from error
        failure.args = (f'{error}；已尝试保持当前位置',)
        raise failure from error


def bus_paths():
    return sorted(Path('/dev/serial/by-id').glob('*USB_Single_Serial*'))


def open_bus(path):
    handler = PortHandler(str(path))
    try:
        if not handler.openPort():
            raise RuntimeError('串口打开失败')
        handler.ser.exclusive = True
        return handler, sms_sts(handler)
    except Exception:
        if handler.is_open:
            handler.closePort()
        raise


def find_bus(first_id, setting):
    configured = os.environ.get(setting)
    paths = [Path(configured)] if configured else bus_paths()
    problems = []
    for path in paths:
        if port is not None and path.resolve() == Path(port.port_name).resolve():
            model, comm, _ = servo.ping(first_id)
            if (model, comm) == (777, 0):
                return port, servo
            continue
        handler = None
        try:
            handler, device = open_bus(path)
            model, comm, _ = device.ping(first_id) if not configured else (777, 0, 0)
            if (model, comm) == (777, 0):
                return handler, device
        except OSError as error:
            problems.append(str(error))
        if handler is not None:
            handler.closePort()
    detail = f'（{"；".join(problems)}）' if problems else ''
    raise RuntimeError(f'找不到 {first_id} 号舵机所在的串口，请检查供电或设置 {setting}{detail}')


COUNTS_PER_DEGREE = 4096 / 360
TELEOP_PAIRING = tuple(zip(range(7, 13), range(1, 7)))
TELEOP_MIN_VOLTAGE = 5.0
MOTION_MAX_VOLTAGE = 7.4


def leader_bus():
    global leader_connection
    if leader_connection is None:
        leader_connection = find_bus(7, 'GENKI_LEADER_PORT')
    return leader_connection


def close_leader_bus():
    global leader_connection
    if leader_connection is not None:
        handler, device = leader_connection
        leader_connection = None
        individual_read_buses.discard(device)
        if handler is not port:
            handler.closePort()


def read_leader_positions():
    _, leader = leader_bus()
    try:
        return read_teleop_group(leader, tuple(sid for sid, _ in TELEOP_PAIRING))
    except Exception:
        close_leader_bus()
        raise


def read_teleop_group(device, ids):
    # One group request per bus, like LeRobot. Retain each motor's alarm byte.
    if device not in individual_read_buses:
        start, length = 40, 31
        group = GroupSyncRead(device, start, length)
        for sid in ids:
            group.addParam(sid)
        if group.txRxPacket() == 0:
            replies = [group.isAvailable(sid, start, length) for sid in ids]
            if all(ok for ok, _ in replies):
                return [decode_sample(sid, [group.getData(sid, address, 1)
                                            for address in range(start, start + length)], error)
                        for sid, (_, error) in zip(ids, replies)]
        # A bus that cannot return a complete group frame uses the existing
        # per-ID reads for this connection. Never use overlapping partial data.
        individual_read_buses.add(device)
    return [sample(sid, device) for sid in ids]


def teleop_feedback(device, ids, *, leader=False):
    feedback = read_teleop_group(device, ids)
    arm = '主臂' if leader else '从臂'
    for axis in feedback:
        label = f"{arm} {axis['id']} 号舵机"
        voltage = axis['voltage']
        if axis['status']:
            raise RuntimeError(f"{label}报告{alarm_message(axis['status'])}（报警码 {axis['status']}，读数 {voltage:.1f} V）")
        if not TELEOP_MIN_VOLTAGE <= voltage <= MOTION_MAX_VOLTAGE:
            raise RuntimeError(f'{label}电压 {voltage:.1f} V，超出网页供电检查范围 '
                               f'{TELEOP_MIN_VOLTAGE:.1f}–{MOTION_MAX_VOLTAGE:.1f} V')
        if leader and axis['torque'] != 0:
            raise RuntimeError(f"{axis['id']}号示教臂扭矩未关闭")
    return feedback


def teleop_start(args):
    global teleop
    if teaching or teleop is not None:
        raise RuntimeError('当前无法开始遥操作')
    signs = args.get('signs')
    if not isinstance(signs, list) or len(signs) != 6 or any(type(v) is not int or v not in (-1, 1) for v in signs):
        raise ValueError('请确认六轴跟随方向')
    handler, leader = leader_bus()
    try:
        caldir = ROOT / 'hardware_calibration/second_arm'
        record_path = os.environ.get('GENKI_LEADER_CALIBRATION')
        if record_path is None:
            record_path = max(caldir.glob('zero_calibration_[0-9]*.json'), default=None)
        if record_path is None:
            raise RuntimeError('找不到示教臂零位标定')
        record = json.loads(Path(record_path).read_text())
        if not record.get('calibration_verified') or not record.get('power_cycle_verified'):
            raise RuntimeError('示教臂零位标定还未验证掉电保存')
        offsets = {unit['id']: unit['offset_raw'] for unit in record['units']}
        for sid, _ in TELEOP_PAIRING:
            data, error = read_response(sid, 0, 40, leader)
            if (error or word(data, 3) != 777 or data[5:7] != [sid, 0] or
                    data[30] != 1 or data[33] != 0 or word(data, 31) != offsets.get(sid)):
                raise RuntimeError(f'{sid}号示教臂型号、模式或零位标定不匹配')
        source, follower = read_teleop_arms(leader)
        if any(axis['moving'] for axis in source + follower):
            raise RuntimeError('请等两台机械臂停稳')
        prepare_teleop_motion_profile(follower)
        teleop = dict(leader=leader, signs=signs, initial=source, previous=source,
                      following=False, active_torque=False, last_goal=None)
        return dict(leader_port=handler.port_name, leader=source)
    except Exception:
        close_leader_bus()
        raise


def read_teleop_arms(leader):
    source_ids, follower_ids = zip(*TELEOP_PAIRING)
    return (teleop_feedback(leader, source_ids, leader=True),
            teleop_feedback(servo, follower_ids))


def intended_positions(source, signs):
    positions = []
    for i, (axis, sign) in enumerate(zip(source, signs)):
        nominal = 2048 + sign * (axis['position'] - 2048)
        raw_bounds = sorted(2048 + (angle + POLICY['zeroOffsetsDeg'][i]) * POLICY['directions'][i] * COUNTS_PER_DEGREE
                            for angle in POLICY['jointLimits'][i])
        lower, upper = raw_bounds
        positions.append(max(math.ceil(lower), min(math.floor(upper), nominal)))
    return positions


def teleop_tick(args):
    if teleop is None:
        raise RuntimeError('遥操作尚未启动')
    deadline = args.get('deadline_ms')

    def check_deadline():
        if type(deadline) is not int or time.time_ns() // 1_000_000 >= deadline:
            raise RuntimeError('遥操作反馈超时')

    check_deadline()
    read_started = time.perf_counter()
    source, follower = read_teleop_arms(teleop['leader'])
    frame = dict(leader=source, follower=dict(samples=follower, updatedAt=time.time_ns() // 1_000_000,
                                              durationMs=(time.perf_counter() - read_started) * 1000))
    if any(abs(a['position'] - b['position']) > 35 * COUNTS_PER_DEGREE for a, b in zip(source, teleop['previous'])):
        raise RuntimeError('示教臂位置变化过大或越过编码器边界')
    teleop['previous'] = source
    if not teleop['following']:
        teleop['following'] = any(abs(a['position'] - b['position']) > 3
                                  for a, b in zip(source, teleop['initial']))
        if not teleop['following']:
            return frame
    if teleop['active_torque'] and any(axis['torque'] != 1 for axis in follower):
        raise RuntimeError('执行臂扭矩反馈丢失')
    goals = intended_positions(source, teleop['signs'])
    measured = [axis['position'] for axis in follower]
    needs_move = any(abs(goal - pos) > 3 for goal, pos in zip(goals, measured))
    if goals != teleop['last_goal'] and (needs_move or
            (teleop['active_torque'] and any(axis['moving'] for axis in follower))):
        run_teleop_target(goals, follower, check_deadline)
        teleop['active_torque'] = True
        teleop['last_goal'] = goals
        frame['positions'] = goals
    return frame


def teleop_end():
    global teleop
    teleop = None
    close_leader_bus()
    return True

def handle(command):
    global port, servo, max_torque, speed_scales, servo_phases, prepared, pid_baseline, teaching
    op = command['op']
    args = command.get('args') or {}
    if op == 'connect':
        if port is not None:
            raise ValueError('串口已经打开')
        candidate, device = find_bus(1, 'GENKI_SERVO_PORT')
        path = getattr(candidate, 'port_name', os.environ.get('GENKI_SERVO_PORT'))
        try:
            port, servo = candidate, device
            max_torque = {}; speed_scales = {}; servo_phases = {}; prepared = set(); pid_baseline = {}
            for sid in range(1, 7):
                model, comm, error = servo.ping(sid)
                if model != 777 or comm != 0:
                    raise RuntimeError(f'{sid}号型号或通信不匹配: {model}/{comm}/{error}')
                ep = read(sid, 0, 40, allow_alarm=True)
                expected = json.loads((ROOT / f'hardware_calibration/servo{sid}_calibration_status.json').read_text())
                if ep[5] != sid or word(ep, 31) != expected['offset_raw'] or not expected['power_cycle_verified']:
                    raise RuntimeError(f'{sid}号编号或标定不匹配')
                max_torque[sid] = word(ep, 16)
                speed_scales[sid] = (.0146 if ep[18] & 4 else .732) * 6
                servo_phases[sid] = ep[18]
                pid_baseline[sid] = dict(P=ep[21], I=ep[23], D=ep[22])
            return dict(port=path, baud=1000000, pid=read_pid())
        except Exception:
            candidate.closePort()
            port = servo = None
            raise
    if op == 'disconnect':
        teleop_end()
        individual_read_buses.clear()
        if port is not None:
            port.closePort()
        port = servo = None
        max_torque = {}; speed_scales = {}; servo_phases = {}; prepared = set(); pid_baseline = {}
        teaching = False
        return True
    if port is None:
        raise ValueError('串口尚未连接')
    if op == 'read':
        return [sample(sid) for sid in range(1, 7)]
    if op == 'profile':
        return read_motion_profile()
    if op == 'leader_read':
        return read_leader_positions()
    if op == 'teleop_start':
        return teleop_start(args)
    if op == 'teleop_tick':
        return teleop_tick(args)
    if op == 'teleop_end':
        return teleop_end()
    if teleop is not None and op not in ('stop', 'pid_read'):
        raise RuntimeError('请先停止遥操作')
    if op == 'teach_release':
        teaching = True
        failures = []
        for sid in range(1, 7):
            try:
                if read(sid, 40, 1, allow_alarm=True)[0] != 0:
                    write(sid, 40, 0)
            except Exception as error:
                failures.append(str(error))
        for sid in range(1, 7):
            try:
                if read(sid, 40, 1, allow_alarm=True)[0] != 0:
                    failures.append(f'{sid}号扭矩未释放')
            except Exception as error:
                failures.append(str(error))
        if failures:
            raise RuntimeError('扭矩未全部确认：' + '；'.join(failures))
        return True
    if op == 'teach_exit':
        teaching = False
        return True
    if teaching and op in ('run', 'stop', 'pid_set', 'pid_restore'):
        raise RuntimeError('示教模式锁定运动和PID写入')
    if op == 'pid_read':
        return read_pid()
    if op == 'pid_set':
        return change_pid(args)
    if op == 'pid_restore':
        return change_pid(restore=True)
    if op == 'run':
        return run_pose(args.get('positions'), args.get('speeds_deg_s'))
    if op == 'act_target':
        return run_act_target(args.get('angles'),args.get('live'))
    if op == 'act_reset':
        return True
    if op == 'stop':
        return stop_motion()
    raise ValueError('不支持的操作')

if __name__ == '__main__':
    try:
        for line in sys.stdin:
            request = {}
            try:
                request = json.loads(line)
                reply = dict(id=request['id'], ok=True, result=handle(request))
            except Exception as error:
                reply = dict(id=request.get('id'), ok=False, error=str(error),
                             motion_uncertain=getattr(error, 'motion_uncertain', None))
            print(json.dumps(reply, ensure_ascii=False), flush=True)
    finally:
        teleop_end()
        if port is not None:
            port.closePort()
