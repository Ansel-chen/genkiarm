"""Offline safety checks: no serial port is opened by these tests."""
import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('servo_worker', Path(__file__).resolve().parents[1] / 'python/servo_worker.py')
worker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)

class FakeServo:
    def __init__(self):
        self.positions = [2048] * 6
        self.torque = [0] * 6
        self.writes = []
    def readTxRx(self, sid, address, count):
        assert address == 40 and count == 31
        d = [0] * 31
        d[0] = self.torque[sid-1]
        d[16] = self.positions[sid-1] & 255
        d[17] = self.positions[sid-1] >> 8
        d[22], d[23], d[25] = 67, 30, 0
        return d, 0, 0
    def write1ByteTxRx(self, sid, address, value):
        self.writes.append((sid, address, value, 1))
        if address == 40:
            self.torque[sid-1] = value
        return 0, 0
    def write2ByteTxRx(self, sid, address, value):
        self.writes.append((sid, address, value, 2))
        if address == 42:
            self.positions[sid-1] = value
            self.torque[sid-1] = 1
        return 0, 0

class WorkerTests(unittest.TestCase):
    def setUp(self):
        worker.port = object()
        worker.servo = self.servo = FakeServo()
        worker.active = None
    def test_reads_never_write(self):
        data = worker.handle({'op': 'read'})
        self.assertEqual(len(data), 6)
        self.assertEqual(data[0]['position'], 2048)
        self.assertEqual(self.servo.writes, [])
    def test_arm_sets_volatile_caps_then_live_position_with_two_bytes(self):
        worker.handle({'op': 'arm', 'args': {'id': 4, 'position': 2048}})
        self.assertEqual(self.servo.writes, [(4,48,150,2),(4,41,5,1),(4,46,60,2),(4,42,2048,2)])
        self.assertEqual(self.servo.torque, [0,0,0,1,0,0])
    def test_moved_pose_rejected_before_any_write(self):
        self.servo.positions[0] = 2055
        with self.assertRaises(ValueError):
            worker.handle({'op': 'arm', 'args': {'id': 1, 'position': 2048}})
        self.assertEqual(self.servo.writes, [])
    def test_forbid_eeprom_broadcast_and_oversized_step(self):
        with self.assertRaises(ValueError): worker.write(1, 5, 2)
        with self.assertRaises(ValueError): worker.write(1, 40, 1)
        with self.assertRaises(ValueError): worker.handle({'op': 'arm', 'args': {'id': 254, 'position': 2048}})
        worker.handle({'op': 'arm', 'args': {'id': 1, 'position': 2048}})
        with self.assertRaises(ValueError): worker.handle({'op': 'move', 'args': {'id': 1, 'position': 2061}})
    def test_release_is_explicit_and_addresses_all_six(self):
        worker.handle({'op': 'release'})
        self.assertEqual(self.servo.writes, [(i, 40, 0, 1) for i in range(1,7)])

if __name__ == '__main__': unittest.main()
