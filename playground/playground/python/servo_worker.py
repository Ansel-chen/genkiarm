"""Local JSON-lines bridge. Reads by default; only explicit commands write volatile STS registers."""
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
active = None

def word(data, index):
    return data[index] | data[index + 1] << 8

def read(sid, address, count):
    data, comm, error = servo.readTxRx(sid, address, count)
    if comm != 0 or error != 0:
        raise RuntimeError(f'{sid}号读取失败: comm={comm}, error={error}')
    return data

def sample(sid):
    d = read(sid, 40, 31)
    position = word(d, 16)
    if not 0 <= position <= 4095:
        raise RuntimeError(f'{sid}号位置范围异常')
    return dict(id=sid, position=position, voltage=d[22]/10, temperature=d[23], status=d[25], torque=d[0])

def healthy(sid):
    s = sample(sid)
    if s['status'] != 0 or not 6 <= s['voltage'] <= 7.4:
        raise RuntimeError(f'{sid}号状态或电压异常')
    return s

def write(sid, address, value, size=1):
    if address not in (40, 41, 42, 46, 48) or (address == 40 and value != 0):
        raise ValueError('禁止写入此寄存器')
    fn = servo.write1ByteTxRx if size == 1 else servo.write2ByteTxRx
    comm, error = fn(sid, address, value)
    if comm != 0 or error != 0:
        raise RuntimeError(f'{sid}号写入回包异常: comm={comm}, error={error}；操作可能已生效，请检查实物')

def handle(command):
    global port, servo, active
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
            for sid in range(1, 7):
                model, comm, error = servo.ping(sid)
                if (model, comm, error) != (777, 0, 0):
                    raise RuntimeError(f'{sid}号型号或通信不匹配: {model}/{comm}/{error}')
                ep = read(sid, 0, 40)
                expected = json.loads((ROOT / f'hardware_calibration/servo{sid}_calibration_status.json').read_text())
                if ep[5] != sid or word(ep, 31) != expected['offset_raw'] or not expected['power_cycle_verified']:
                    raise RuntimeError(f'{sid}号编号或标定不匹配')
            return dict(port=path, baud=1000000)
        except Exception:
            candidate.closePort()
            port = servo = None
            raise
    if op == 'disconnect':
        if port is not None:
            port.closePort()
        port = servo = None
        active = None
        return True
    if port is None:
        raise ValueError('串口尚未连接')
    if op == 'read':
        return [sample(sid) for sid in range(1, 7)]
    if op == 'release':
        active = None
        failures = []
        for sid in range(1, 7):
            try:
                write(sid, 40, 0)
            except Exception as error:
                failures.append(str(error))
        if failures:
            raise RuntimeError('; '.join(failures))
        return True
    sid = args.get('id')
    if type(sid) is not int or not 1 <= sid <= 6:
        raise ValueError('舵机编号无效')
    if op == 'arm':
        if active is not None or any(sample(i)['torque'] != 0 for i in range(1, 7)):
            raise ValueError('只能从全部扭矩关闭状态启用一个关节')
        s = healthy(sid)
        if abs(s['position'] - args['position']) > 2:
            raise ValueError('启用前位置发生变化，请保持稳定重试')
        write(sid, 48, 150, 2)  # volatile 15% torque cap; support the arm by hand
        write(sid, 41, 5)
        write(sid, 46, 60, 2)
        # STS goal-position writes can enable torque. First goal MUST be the live position.
        active = sid
        write(sid, 42, s['position'], 2)
        if healthy(sid)['torque'] != 1:
            raise RuntimeError('未确认扭矩开启；请检查实物')
        return True
    if op == 'move':
        if active != sid:
            raise ValueError('该关节未启用')
        s = healthy(sid)
        target = args.get('position')
        if type(target) is not int or not 0 <= target <= 4095 or abs(target - s['position']) > 12:
            raise ValueError('原始目标超出单次小幅范围')
        if s['torque'] != 1:
            raise ValueError('舵机扭矩未开启')
        write(sid, 42, target, 2)
        return True
    if op == 'hold':
        if active != sid:
            raise ValueError('该关节不是当前控制关节')
        s = healthy(sid)
        if s['torque'] == 1:
            write(sid, 42, s['position'], 2)
        active = None
        return True
    raise ValueError('不支持的操作')

if __name__ == '__main__':
    try:
        for line in sys.stdin:
            request = {}
            try:
                request = json.loads(line)
                result = handle(request)
                reply = dict(id=request['id'], ok=True, result=result)
            except Exception as error:
                reply = dict(id=request.get('id'), ok=False, error=str(error))
            print(json.dumps(reply, ensure_ascii=False), flush=True)
    finally:
        # Never silently drop holding torque when the local service exits.
        if port is not None:
            port.closePort()
