"""Official STS SDK bridge: connect/read, Run a complete pose, Stop and hold."""
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[6]
SDK = Path(os.environ.get('GENKI_SERVO_SDK', str(ROOT / 'SDK/ftservo-wiki/sdk/FTServo_Python')))
sys.path.insert(0, str(SDK))
from scservo_sdk import PortHandler, sms_sts

port = None
servo = None
max_torque = {}
speed_scales = {}
prepared = set()
teaching = False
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

def read_response(sid, address, count):
    # Read requests are safe to retry. Never retry an uncertain motion write.
    for _ in range(2):
        data, comm, error = servo.readTxRx(sid, address, count)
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

def sample(sid):
    d, packet_error = read_response(sid, 40, 31)
    position = word(d, 16)
    if not 0 <= position <= 4095:
        raise RuntimeError(f'{sid}号位置范围异常')
    status = d[25] | packet_error
    return dict(id=sid, position=position, voltage=d[22]/10, temperature=d[23],
                status=status, register_status=d[25], packet_error=packet_error,
                alarm_message=alarm_message(status), torque=d[0])

def write(sid, address, value, size=1):
    if address not in (40, 48) or (address == 40 and value not in (0, 1)):
        raise ValueError('禁止写入此寄存器')
    fn = servo.write1ByteTxRx if size == 1 else servo.write2ByteTxRx
    comm, error = fn(sid, address, value)
    if comm != 0 or error != 0:
        raise RuntimeError(f'{sid}号写入回包异常: comm={comm}, error={error}；不自动重发')

def sync_positions(positions, speeds=None):
    """Only SRAM 41..47; all selected goals travel in one SDK sync-write packet."""
    servo.groupSyncWrite.clearParam()
    try:
        for sid, position in positions.items():
            velocity = speeds[sid-1] if speeds is not None else 20
            speed = max(1, round(velocity / speed_scales.get(sid, .0876)))
            if not servo.SyncWritePosEx(sid, position, speed, ACCELERATION):
                raise RuntimeError(f'{sid}号目标打包失败')
        comm = servo.groupSyncWrite.txPacket()
        if comm != 0:
            raise RuntimeError(f'目标发送失败: comm={comm}；不自动重发')
    finally:
        servo.groupSyncWrite.clearParam()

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

def validate_pose(positions, speeds):
    if not isinstance(positions, list) or len(positions) != 6 or any(type(p) is not int or not 0 <= p <= 4095 for p in positions):
        raise ValueError('六个目标位置必须为有效编码器值')
    for index, position in enumerate(positions):
        angle = (position - 2048) * 360 / 4096 * POLICY['directions'][index] - POLICY['zeroOffsetsDeg'][index]
        minimum, maximum = POLICY['jointLimits'][index]
        if not minimum <= angle <= maximum:
            raise ValueError(f'{index+1}号目标超出软件限位 {minimum}°～{maximum}°')
    if not isinstance(speeds, list) or len(speeds) != 6 or any(type(v) not in (int, float) or not 0 < v <= 180 for v in speeds):
        raise ValueError('关节速度无效')

def run_pose(positions, speeds=None):
    if speeds is None:
        speeds = [20] * 6
    try:
        return checked_run_pose(positions, speeds)
    except Exception as error:
        # Preflight failures are known rejections; only the write section marks uncertainty.
        if not hasattr(error, 'motion_uncertain'):
            error.motion_uncertain = False
        raise

def checked_run_pose(positions, speeds):
    validate_pose(positions, speeds)
    live = [sample(sid) for sid in range(1, 7)]
    for s in live:
        if s['status']:
            raise RuntimeError(f"{s['id']}号{s['alarm_message']}（报警码{s['status']}）；未发送新目标")
        if not 6 <= s['voltage'] <= 7.4:
            raise RuntimeError(f"{s['id']}号供电异常：{s['voltage']}V；未发送新目标")
    if any(type(max_torque.get(sid)) is not int or not 1 <= max_torque[sid] <= 1000 for sid in range(1, 7)):
        raise RuntimeError('缺少舵机原有转矩设置，请重新连接')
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
            write(sid, 40, 1)
        sync_positions({sid: positions[sid-1] for sid in range(1, 7)}, speeds)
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

def handle(command):
    global port, servo, max_torque, speed_scales, prepared, teaching
    op = command['op']
    args = command.get('args') or {}
    if op == 'connect':
        if port is not None:
            raise ValueError('串口已经打开')
        path = os.environ.get('GENKI_SERVO_PORT')
        if not path:
            matches = sorted(Path('/dev/serial/by-id').glob('*USB_Single_Serial*'))
            if len(matches) != 1:
                raise ValueError('未找到唯一URT-2，请用GENKI_SERVO_PORT指定串口')
            path = str(matches[0])
        candidate = PortHandler(path)
        try:
            if not candidate.openPort():
                raise RuntimeError('串口打开失败')
            candidate.ser.exclusive = True
            if not candidate.setBaudRate(1000000):
                raise RuntimeError('波特率设置失败')
            port, servo = candidate, sms_sts(candidate)
            max_torque = {}; speed_scales = {}; prepared = set()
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
            return dict(port=path, baud=1000000)
        except Exception:
            candidate.closePort()
            port = servo = None
            raise
    if op == 'disconnect':
        if port is not None:
            port.closePort()
        port = servo = None
        max_torque = {}; prepared = set()
        teaching = False
        return True
    if port is None:
        raise ValueError('串口尚未连接')
    if op == 'read':
        return [sample(sid) for sid in range(1, 7)]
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
    if teaching and op in ('run', 'stop'):
        raise RuntimeError('示教模式锁定运动')
    if op == 'run':
        return run_pose(args.get('positions'), args.get('speeds_deg_s'))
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
        if port is not None:
            port.closePort()
