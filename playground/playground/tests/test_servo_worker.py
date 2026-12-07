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
        self.speeds={};self.accelerations={};self.torque={i:0 for i in range(1,7)};self.events=[];self.groupSyncWrite=FakeGroup(self);self.corrupt=0;self.bad_id=None;self.voltage=69
        self.alarms={};self.register_status={};self.reads=[];self.short=False;self.ignore_goals=False
        self.pid={i:dict(P=32,I=0,D=32) for i in range(1,7)};self.locks={i:1 for i in range(1,7)};self.modes={i:0 for i in range(1,7)};self.moving={};self.pid_lost_reply=None;self.pid_ignore_id=None
    def readTxRx(self,sid,address,count):
        self.reads.append((sid,address,count))
        if self.corrupt:self.corrupt-=1;return [],-7,0
        if sid==self.bad_id:return [],-7,0
        if self.short:return [],0,self.alarms.get(sid,0)
        if address==21 and count in (3,13):
            gains=self.pid[sid];d=[gains['P'],gains['D'],gains['I']]+[0]*(count-3)
            if count==13:d[12]=self.modes[sid]
            return d,0,self.alarms.get(sid,0)
        if address==55 and count==1:return [self.locks[sid]],0,self.alarms.get(sid,0)
        if address==0 and count==40:
            d=[0]*40;d[5]=sid;d[16]=232;d[17]=3;d[18]=4;d[31]=100
            d[21]=self.pid[sid]['P'];d[22]=self.pid[sid]['D'];d[23]=self.pid[sid]['I']
            return d,0,self.alarms.get(sid,0)
        if address==42:return [self.goals[sid]&255,self.goals[sid]>>8],0,self.alarms.get(sid,0)
        if address==40 and count==1:return [self.torque[sid]],0,self.alarms.get(sid,0)
        assert address==40 and count==31
        d=[0]*31;d[0]=self.torque[sid];d[16]=self.positions[sid]&255;d[17]=self.positions[sid]>>8;d[22]=self.voltage;d[23]=30
        d[25]=self.register_status.get(sid,0)
        d[15]=self.locks[sid];d[26]=self.moving.get(sid,0)
        return d,0,self.alarms.get(sid,0)
    def ping(self,sid):return 777,0,self.alarms.get(sid,0)
    def write1ByteTxRx(self,sid,address,value):
        self.events.append(('write1',sid,address,value))
        if address==40:self.torque[sid]=value
        return 0,0
    def write2ByteTxRx(self,sid,address,value):self.events.append(('write2',sid,address,value));return 0,0
    def writeTxRx(self,sid,address,count,data):
        assert address==21 and count==3
        self.events.append(('pid_write',sid,tuple(data)))
        if sid!=self.pid_ignore_id:self.pid[sid]=dict(P=data[0],D=data[1],I=data[2])
        return (-7 if sid==self.pid_lost_reply else 0),self.alarms.get(sid,0)
    def SyncWritePosEx(self,sid,position,speed,acc):
        assert speed>=0 and acc>=0
        self.speeds[sid]=speed
        self.accelerations[sid]=acc
        self.groupSyncWrite.params[sid]=position
        return True
class WorkerTests(unittest.TestCase):
    def setUp(self):
        worker.port=object();worker.servo=self.servo=FakeServo();worker.max_torque={i:1000 for i in range(1,7)};worker.speed_scales={i:.0876 for i in range(1,7)};worker.prepared=set()
        worker.pid_baseline={i:dict(gains) for i,gains in self.servo.pid.items()}
        worker.teaching=False
    def test_reads_never_write(self):
        data=worker.handle({'op':'read'});self.assertEqual(len(data),6);self.assertEqual(self.servo.events,[])
    def test_teaching_releases_all_axes_and_blocks_every_position_write(self):
        self.servo.torque.update({sid:1 for sid in range(1,7)})
        worker.handle({'op':'teach_release'})
        self.assertEqual(self.servo.events,[('write1',sid,40,0) for sid in range(1,7)])
        self.servo.positions[6]=2200
        self.assertEqual(worker.handle({'op':'read'})[5]['position'],2200)
        for op in ('run','stop','pid_set','pid_restore'):
            with self.assertRaisesRegex(RuntimeError,'示教模式'):
                worker.handle({'op':op})
        worker.handle({'op':'teach_exit'})
        self.assertEqual(len(self.servo.events),6)
        self.assertFalse(any(self.servo.torque.values()))
    def test_teaching_latches_even_if_one_release_cannot_be_verified(self):
        self.servo.torque.update({sid:1 for sid in range(1,7)})
        self.servo.bad_id=2
        with self.assertRaisesRegex(RuntimeError,'扭矩未全部确认'):
            worker.handle({'op':'teach_release'})
        self.assertEqual(self.servo.torque[2],1)
        self.assertTrue(all(self.servo.torque[sid]==0 for sid in (1,3,4,5,6)))
        with self.assertRaisesRegex(RuntimeError,'示教模式'):
            worker.handle({'op':'run'})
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
    def test_act_targets_use_native_maximum_speed_and_acceleration_without_step_limiting(self):
        target=[40,-20,35,-30,15,12]
        result=worker.run_act_target(target)
        self.assertEqual(result['angles'],target)
        self.assertEqual(self.servo.groupSyncWrite.params,{})
        syncs=[event for event in self.servo.events if event[0]=='sync']
        expected={sid:round(2048+(target[sid-1]+worker.POLICY['zeroOffsetsDeg'][sid-1])*worker.POLICY['directions'][sid-1]*4096/360) for sid in range(1,7)}
        self.assertEqual(syncs[-1][1],expected)
        self.assertEqual(self.servo.speeds,{sid:0 for sid in range(1,7)})
        self.assertEqual(self.servo.accelerations,{sid:0 for sid in range(1,7)})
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
    def test_pid_read_is_read_only_and_keeps_interface_order_P_I_D(self):
        self.servo.pid[4]=dict(P=24,I=3,D=40)
        data=worker.handle({'op':'pid_read'})
        self.assertEqual(data['rows'][3],dict(id=4,P=24,I=3,D=40,mode=0,lock=1,alarm=0))
        self.assertEqual(self.servo.events,[])
    def test_apply_all_pid_uses_one_P_D_I_packet_per_joint_and_never_unlocks_eeprom_or_moves(self):
        result=worker.handle({'op':'pid_set','args':dict(P=24,I=2,D=40)})
        self.assertTrue(result['verified']);self.assertEqual(result['attempted_ids'],[1,2,3,4,5,6])
        self.assertEqual(self.servo.events,[('pid_write',sid,(24,40,2)) for sid in range(1,7)])
        self.assertTrue(all(value==1 for value in self.servo.locks.values()))
        self.assertEqual(worker.pid_baseline[4],dict(P=32,I=0,D=32))
        self.servo.events.clear();worker.change_pid(dict(P=24,I=2,D=40));self.assertEqual(self.servo.events,[])
    def test_pid_restore_uses_each_joint_connection_baseline_including_previous_manual_changes(self):
        worker.pid_baseline[4]['I']=32
        worker.change_pid(dict(P=24,I=2,D=40));result=worker.handle({'op':'pid_restore'})
        self.assertTrue(result['verified']);self.assertEqual(self.servo.pid,worker.pid_baseline)
        self.assertEqual(self.servo.pid[4]['I'],32);self.assertEqual(self.servo.pid[3]['I'],0)
    def test_invalid_pid_never_writes(self):
        for values in [dict(P=32,I=-1,D=32),dict(P=255,I=0,D=32),dict(P=32,I=True,D=32),dict(P=32,I=0.5,D=32),dict(P='32',I=0,D=32),dict(P=32,I=0,D=32,id=4)]:
            with self.assertRaises(ValueError):worker.change_pid(values)
        self.assertEqual(self.servo.events,[])
    def test_all_joints_preflight_before_first_pid_write(self):
        for mapping,bad in [(self.servo.locks,0),(self.servo.modes,1),(self.servo.moving,1),(self.servo.alarms,32)]:
            previous=mapping.get(6,0);mapping[6]=bad
            with self.assertRaises(RuntimeError):worker.change_pid(dict(P=24,I=2,D=40))
            mapping[6]=previous
        self.assertEqual(self.servo.events,[])
    def test_lost_pid_write_reply_stops_batch_and_reports_partial_actual_values_without_retry(self):
        self.servo.pid_lost_reply=3
        result=worker.change_pid(dict(P=24,I=2,D=40))
        self.assertFalse(result['verified']);self.assertEqual(result['attempted_ids'],[1,2,3]);self.assertTrue(result['errors'])
        self.assertEqual(result['rows'][2]['I'],2);self.assertEqual(result['rows'][3]['I'],0)
        self.assertEqual(len(self.servo.events),3)
    def test_ignored_pid_write_is_not_reported_successful(self):
        self.servo.pid_ignore_id=4
        result=worker.change_pid(dict(P=24,I=2,D=40))
        self.assertFalse(result['verified']);self.assertEqual(result['rows'][3]['I'],0)
        self.assertEqual(result['attempted_ids'],[1,2,3,4])
    def test_pid_restore_can_recover_gains_while_alarm_remains_without_clearing_protection(self):
        self.servo.pid[4]['I']=32;self.servo.alarms[4]=32;self.servo.moving[4]=1
        result=worker.change_pid(restore=True)
        self.assertTrue(result['verified']);self.assertEqual(self.servo.pid[4]['I'],0)
        self.assertEqual(result['rows'][3]['alarm'],32)
        self.assertEqual(self.servo.events,[('pid_write',4,(32,32,0))])
if __name__=='__main__':unittest.main()

class TeleopProfileTests(unittest.TestCase):
    def setUp(self):
        worker.servo_phases = {sid: 12 for sid in range(1, 7)}

    def _run(self, phase, maximum_speed=68, readback_speed=0):
        written = {}
        class FakeGroup:
            def __init__(self, servo, address, size):
                self.address = address
            def addParam(self, sid, data):
                written.setdefault(self.address, {})[sid] = list(data)
                return True
            def txPacket(self):
                return 0
            def clearParam(self):
                pass
        def fake_read(sid, address, count, allow_alarm=False):
            if address == 84:
                return [maximum_speed]
            if address == 41:
                return [0]
            if address == 46:
                return [readback_speed & 255, readback_speed >> 8]
            raise AssertionError(address)
        worker.servo_phases = {sid: phase for sid in range(1, 7)}
        with patch.object(worker, 'GroupSyncWrite', FakeGroup), patch.object(worker, 'read', fake_read):
            applied = worker.prepare_teleop_motion_profile([{'id': sid} for sid in range(1, 7)])
        return written, applied

    def test_phase_bit3_requests_zero_speed_and_verifies_readback(self):
        written, applied = self._run(phase=12)
        self.assertEqual(written[41], {sid: [0] for sid in range(1, 7)})
        self.assertEqual(written[46], {sid: [0, 0] for sid in range(1, 7)})
        self.assertTrue(all(row['goal_speed'] == 0 and row['acceleration'] == 0 for row in applied))

    def test_without_phase_bit3_falls_back_to_maximum_speed_limit(self):
        written, applied = self._run(phase=4, maximum_speed=68, readback_speed=68)
        self.assertEqual(written[46], {sid: [68, 0] for sid in range(1, 7)})
        self.assertTrue(all(row['goal_speed'] == 68 for row in applied))

    def test_readback_mismatch_is_reported_instead_of_silently_slow_teleop(self):
        with self.assertRaisesRegex(RuntimeError, '速度/加速度未生效'):
            self._run(phase=12, readback_speed=228)

class ActClampTests(unittest.TestCase):
    def setUp(self):
        worker.max_torque = {i: 1000 for i in range(1, 7)}
        worker.prepared = set(range(1, 7))

    def test_act_target_beyond_limit_is_clamped_and_reported(self):
        captured = {}
        live = [dict(id=i, status=0, voltage=6.9, torque=1, alarm_message='',
                     position=2048, moving=0) for i in range(1, 7)]
        with patch.object(worker, 'sync_positions', lambda positions, **kw: captured.update(positions)):
            result = worker.run_act_target([0, 0, 0, -500, 0, 0], live)
        self.assertEqual(result['angles'][3], -102)
        self.assertEqual(result['clipped'][0]['joint'], 4)
        expected = round(2048 + (-102 + worker.POLICY['zeroOffsetsDeg'][3]) *
                         worker.POLICY['directions'][3] * 4096 / 360)
        self.assertEqual(captured[4], expected)

class TeleopTargetTests(unittest.TestCase):
    def setUp(self):
        worker.max_torque = {i: 1000 for i in range(1, 7)}
        worker.prepared = set(range(1, 7))

    def test_every_teleop_frame_uses_the_hardware_max_speed_packet(self):
        live = [dict(id=i, status=0, voltage=6.9, torque=1, alarm_message='',
                     position=2048, moving=0) for i in range(1, 7)]
        captured = []
        with patch.object(worker, 'sync_positions',
                          lambda positions, **kw: captured.append((positions, kw))):
            worker.run_teleop_target([2048, 2049, 2050, 2051, 2052, 2053], live)
        self.assertEqual(len(captured), 1)
        self.assertEqual(captured[0][0], {1: 2048, 2: 2049, 3: 2050, 4: 2051, 5: 2052, 6: 2053})
        self.assertIs(captured[0][1].get('maximum_speed'), True)
