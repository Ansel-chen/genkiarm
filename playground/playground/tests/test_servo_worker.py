"""Offline transport tests; these never open a serial device."""
import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
spec=importlib.util.spec_from_file_location('servo_worker',Path(__file__).resolve().parents[1]/'python/servo_worker.py')
worker=importlib.util.module_from_spec(spec)
spec.loader.exec_module(worker)

class FakeGroup:
    def __init__(self,servo):self.servo=servo;self.params={}
    def clearParam(self):self.params={}
    def txPacket(self):
        self.servo.events.append(('sync',dict(self.params)))
        if not self.servo.ignore_goals:self.servo.goals.update(self.params)
        return 0
class FakeServo:
    def __init__(self):
        self.positions={i:2048+i for i in range(1,7)};self.goals={i:100 for i in range(1,7)}
        self.speeds={};self.torque={i:0 for i in range(1,7)};self.events=[];self.groupSyncWrite=FakeGroup(self);self.corrupt=0;self.bad_id=None;self.voltage=69
        self.alarms={};self.register_status={};self.reads=[];self.short=False;self.ignore_goals=False
    def readTxRx(self,sid,address,count):
        self.reads.append((sid,address,count))
        if self.corrupt:self.corrupt-=1;return [],-7,0
        if sid==self.bad_id:return [],-7,0
        if self.short:return [],0,self.alarms.get(sid,0)
        if address==0 and count==40:
            d=[0]*40;d[5]=sid;d[16]=232;d[17]=3;d[18]=4;d[31]=100
            return d,0,self.alarms.get(sid,0)
        if address==42:return [self.goals[sid]&255,self.goals[sid]>>8],0,self.alarms.get(sid,0)
        assert address==40 and count==31
        d=[0]*31;d[0]=self.torque[sid];d[16]=self.positions[sid]&255;d[17]=self.positions[sid]>>8;d[22]=self.voltage;d[23]=30
        d[25]=self.register_status.get(sid,0)
        return d,0,self.alarms.get(sid,0)
    def ping(self,sid):return 777,0,self.alarms.get(sid,0)
    def write1ByteTxRx(self,sid,address,value):
        self.events.append(('write1',sid,address,value))
        if address==40:self.torque[sid]=value
        return 0,0
    def write2ByteTxRx(self,sid,address,value):self.events.append(('write2',sid,address,value));return 0,0
    def SyncWritePosEx(self,sid,position,speed,acc):
        assert speed>0 and acc>0
        self.speeds[sid]=speed
        self.groupSyncWrite.params[sid]=position
        return True
class WorkerTests(unittest.TestCase):
    def setUp(self):
        worker.port=object();worker.servo=self.servo=FakeServo();worker.max_torque={i:1000 for i in range(1,7)};worker.speed_scales={i:.0876 for i in range(1,7)};worker.prepared=set()
    def test_reads_never_write(self):
        data=worker.handle({'op':'read'});self.assertEqual(len(data),6);self.assertEqual(self.servo.events,[])
    def test_run_preloads_live_pose_then_explicitly_enables_and_sends_arbitrary_pose(self):
        target=[1536,2389,1365,1877,2276,2162]
        worker.handle({'op':'run','args':{'positions':target}})
        events=self.servo.events;syncs=[e for e in events if e[0]=='sync']
        self.assertEqual(syncs[0][1],self.servo.positions)
        self.assertEqual(syncs[1][1],dict(enumerate(target,1)))
        first_sync=next(i for i,e in enumerate(events) if e[0]=='sync')
        enables=[i for i,e in enumerate(events) if e[0]=='write1' and e[2]==40 and e[3]==1]
        self.assertEqual(len(enables),6);self.assertTrue(all(i>first_sync for i in enables))
        self.assertTrue(all(self.servo.torque.values()));self.assertEqual(self.servo.groupSyncWrite.params,{})
    def test_invalid_pose_or_voltage_rejected_before_any_write(self):
        for target in [[0],[2048]*5+[2036],[2048]*5+[5000]]:
            with self.assertRaises(ValueError):worker.run_pose(target)
        self.servo.voltage=55
        with self.assertRaises(RuntimeError):worker.run_pose([2048]*6)
        self.assertEqual(self.servo.events,[])
    def test_stop_holds_enabled_joints_without_enabling_others(self):
        self.servo.torque[1]=1;self.servo.torque[5]=1
        worker.handle({'op':'stop'})
        self.assertEqual(self.servo.events,[('sync',{1:2049,5:2053})])
        self.assertEqual(sum(self.servo.torque.values()),2)
    def test_stop_is_best_effort_if_one_servo_does_not_reply(self):
        self.servo.torque[1]=1;self.servo.torque[5]=1;self.servo.bad_id=5
        with self.assertRaises(RuntimeError):worker.stop_motion()
        self.assertEqual(self.servo.events,[('sync',{1:2049})])
    def test_one_corrupt_read_retries_but_never_writes(self):
        self.servo.corrupt=1;self.assertEqual(worker.sample(1)['position'],2049);self.assertEqual(self.servo.events,[])
    def test_speed_values_are_converted_using_the_actual_sts_speed_unit(self):
        worker.run_pose([2048]*6,[10,20,30,40,50,60])
        self.assertEqual(self.servo.speeds[1],114)
        self.assertEqual(self.servo.speeds[6],685)
    def test_continuous_targets_do_not_reenable_or_brake_enabled_joints(self):
        worker.run_pose([2048]*6)
        self.servo.events.clear()
        worker.run_pose([2050]*6)
        self.assertEqual(self.servo.events,[('sync',dict(enumerate([2050]*6,1)))])
    def test_invalid_speed_cannot_write_motion(self):
        with self.assertRaises(ValueError):worker.run_pose([2048]*6,[0]*6)
        self.assertEqual(self.servo.events,[])
    def test_eeprom_writes_remain_forbidden(self):
        with self.assertRaises(ValueError):worker.write(1,5,2)
        self.assertEqual(self.servo.events,[])
    def test_limits_are_enforced_again_in_serial_worker_before_any_write(self):
        for sid, bounds in enumerate([(967,3129), (955,3141), (898,3198), (887,3209), (1023,3186), (2036,3073)], 1):
            for raw in bounds:
                targets=[2048]*6;targets[sid-1]=raw
                with self.assertRaisesRegex(ValueError,'软件限位'):worker.run_pose(targets)
        self.assertEqual(self.servo.events,[])
        worker.run_pose([968,956,3197,3208,1024,3072])
        worker.run_pose([3128,3140,899,888,3185,2037])
        worker.run_pose([2048,2048,2048,2048,2105,2037])
        self.assertEqual(self.servo.goals[6],2037)
    def test_joint5_software_offset_is_applied_to_limits_without_changing_stop_positions(self):
        targets=[2048]*6;targets[4]=3185
        worker.run_pose(targets)
        targets[4]=3186
        with self.assertRaisesRegex(ValueError,'5号目标超出软件限位'):worker.run_pose(targets)
        self.servo.events.clear();self.servo.positions[5]=2105;worker.stop_motion()
        self.assertEqual(self.servo.goals[5],2105)
        self.assertFalse(any(event[0].startswith('write') for event in self.servo.events))
    def test_alarm_payload_is_retained_without_retry_and_all_six_are_read(self):
        self.servo.alarms[3]=32;self.servo.positions[3]=3206
        result=worker.handle({'op':'read'})
        self.assertEqual(len(result),6);self.assertEqual(len(self.servo.reads),6)
        self.assertEqual(result[2]['position'],3206);self.assertEqual(result[2]['status'],32)
        self.assertEqual(result[2]['packet_error'],32);self.assertEqual(result[2]['alarm_message'],'负载过载')
        self.assertEqual(self.servo.events,[])
    def test_status_register_and_packet_alarm_bits_are_combined(self):
        self.servo.alarms[3]=32;self.servo.register_status[3]=4
        self.assertEqual(worker.sample(3)['status'],36)
    def test_run_rejects_alarm_before_any_write_and_does_not_clear_protection(self):
        self.servo.alarms[3]=32
        with self.assertRaisesRegex(RuntimeError,'3号负载过载') as caught:worker.run_pose([2048]*6)
        self.assertFalse(caught.exception.motion_uncertain)
        self.assertEqual(self.servo.events,[])
    def test_stop_includes_alarming_servo_and_holds_out_of_limit_actual_position(self):
        self.servo.alarms[3]=32;self.servo.torque[3]=1;self.servo.positions[3]=3206
        result=worker.stop_motion()
        self.assertEqual(result['held_ids'],[3]);self.assertTrue(result['goals_verified'])
        self.assertEqual(self.servo.events,[('sync',{3:3206})])
        self.assertEqual(self.servo.alarms[3],32)
    def test_successful_transport_with_truncated_alarm_payload_is_not_accepted(self):
        self.servo.alarms[3]=32;self.servo.short=True
        with self.assertRaisesRegex(RuntimeError,'长度异常'):worker.sample(3)
    def test_stop_reports_a_goal_that_the_servo_did_not_accept(self):
        self.servo.torque[3]=1;self.servo.alarms[3]=32;self.servo.ignore_goals=True
        with self.assertRaisesRegex(RuntimeError,'3号停止目标未确认'):worker.stop_motion()
    def test_connect_can_monitor_an_alarm_without_writing_or_clearing_it(self):
        self.servo.alarms[3]=32;worker.port=None
        candidate=SimpleNamespace(ser=SimpleNamespace(),openPort=lambda:True,setBaudRate=lambda rate:True,closePort=lambda:None)
        with TemporaryDirectory() as folder:
            root=Path(folder);(root/'hardware_calibration').mkdir()
            for sid in range(1,7):
                (root/f'hardware_calibration/servo{sid}_calibration_status.json').write_text(json.dumps({'offset_raw':100,'power_cycle_verified':True}))
            with patch.object(worker,'ROOT',root),patch.object(worker,'PortHandler',return_value=candidate),patch.object(worker,'sms_sts',return_value=self.servo),patch.dict(worker.os.environ,{'GENKI_SERVO_PORT':'/offline-fake-device'}):
                worker.handle({'op':'connect'})
                samples=worker.handle({'op':'read'})
                self.assertEqual(samples[2]['status'],32);self.assertEqual(self.servo.events,[])
                worker.handle({'op':'disconnect'})
if __name__=='__main__':unittest.main()
