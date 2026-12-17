"""UR5e, Robotiq and RealSense device adapted from RoboLOOP.

Only this module talks to the hardware. Reads never create RTDE control.
Motion is bounded, cancelled by an epoch, and additionally latched off by Q.
"""
from __future__ import annotations

from contextlib import contextmanager
import copy
import fcntl
import json
import math
from pathlib import Path
import threading
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from drivers.registry import driver_class

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']


def matrix(tcp):
    result = np.eye(4)
    result[:3, :3] = Rotation.from_rotvec(np.asarray(tcp)[3:]).as_matrix()
    result[:3, 3] = np.asarray(tcp)[:3]
    return result


def profile(q0, q1, velocity=.06, acceleration=.15, period=.008):
    delta = np.asarray(q1) - np.asarray(q0)
    distance = float(np.max(np.abs(delta)))
    duration = max(.3, 1.875 * distance / velocity,
                   math.sqrt(5.774 * distance / acceleration))
    ticks = max(1, math.ceil(duration / period))
    fractions = np.arange(1, ticks+1) / ticks
    blend = 10*fractions**3 - 15*fractions**4 + 6*fractions**5
    return np.asarray(q0)[None] + blend[:, None]*delta[None], period


class UR5Device:
    def __init__(self, config):
        import rtde_receive
        Camera = driver_class("camera", config["camera_driver"])
        Gripper = driver_class("gripper", config["gripper_driver"])
        self.config = dict(config)
        self.legacy_lock = None
        self.root = Path(config['project_root']).resolve()
        self.output = Path(config['session_dir']).resolve()
        self.output.mkdir(parents=True, exist_ok=True)
        self.stopping, self.quit_latch, self.abort_return = (threading.Event() for _ in range(3))
        self.quit_requested = threading.Event()
        self.state_lock, self.send_lock = threading.Lock(), threading.RLock()
        self.action_lock = threading.Lock()
        self.log_lock = threading.Lock()
        self.epoch, self.feedback, self.feedback_error = 0, None, None
        self.control, self.initial, self.waypoints = None, None, []
        self.calibration_depth = 0
        self.calibrated = False
        self.returning = False
        self.closed = False
        self.cameras = {}
        self.gripper = self.receive = self.motion_file = None
        self.event_path = self.output/'device-events.jsonl'
        self.receiver_thread = None
        self.configuration_thread = None
        self.configuration_feedback = {}
        try:
            self.receive = rtde_receive.RTDEReceiveInterface(config['robot_ip'], 50.)
            self.gripper = Gripper(config['gripper_ip'], port=config['gripper_port'], enable_write=config.get('enable_motion', False), speed=config.get('gripper_speed_raw',50), force=config.get('gripper_force_raw',20))
            self.receiver_thread = threading.Thread(target=self._feedback, daemon=True, name='ur-feedback')
            self.receiver_thread.start()
            self.configuration_thread=threading.Thread(target=self._configuration_feedback,daemon=True,name='ur-primary-readonly')
            self.configuration_thread.start()
            for spec in config['cameras']:
                self.cameras[spec['uid']] = Camera(spec, self.stopping)
            deadline = time.monotonic()+8
            while True:
                try:
                    self.read()
                    break
                except RuntimeError:
                    if time.monotonic() > deadline:
                        raise
                    time.sleep(.05)
            row=self.state()
            self.initial={'joints':row['q'].tolist(),'tcp':row['tcp'].tolist(),
                          'timestamp':time.time(),'active_tcp_offset':list(config['tcp_offset'])}
            self.waypoints=[row['q'].copy()]
            (self.output/'initial_pose.json').write_text(json.dumps(self.initial,indent=2)+'\n')
            self.event('device_connected', robot_ip=config['robot_ip'], motion_enabled=config.get('enable_motion', False))
        except BaseException:
            self.close()
            raise

    def event(self, kind, **values):
        def convert(value):
            if isinstance(value, np.ndarray): return value.tolist()
            if isinstance(value, np.generic): return value.item()
            raise TypeError(type(value).__name__)
        with self.log_lock, self.event_path.open('a') as stream:
            stream.write(json.dumps({**values, 'timestamp':time.time(), 'event':kind},
                                    default=convert, allow_nan=False)+'\n')

    def _feedback(self):
        previous_time, advanced = None, time.monotonic()
        last_record = 0.
        while not self.stopping.is_set():
            try:
                started = time.monotonic()
                device_time = self.receive.getTimestamp()
                if device_time != previous_time:
                    previous_time, advanced = device_time, started
                if started-advanced > .5:
                    raise RuntimeError('UR feedback timestamp stopped advancing')
                q = np.asarray(self.receive.getActualQ(), dtype=float)
                dq = np.asarray(self.receive.getActualQd(), dtype=float)
                tcp = np.asarray(self.receive.getActualTCPPose(), dtype=float)
                mode = self.receive.getRobotMode()
                if q.shape != (6,) or dq.shape != (6,) or tcp.shape != (6,) or not np.isfinite(np.r_[q,dq,tcp]).all():
                    raise RuntimeError('Invalid measured UR feedback')
                gripper_state = self.gripper.read_state()
                hand = gripper_state['measured_normalized_position']
                row = {'timestamp':time.time(), 'monotonic':started, 'controller_time':device_time,
                    'q':q, 'dq':dq, 'tcp':tcp, 'hand':hand, 'mode':mode,
                    'gripper_state':gripper_state,
                    'tcp_force':np.asarray(self.receive.getActualTCPForce(),dtype=float),
                    'tcp_speed':np.asarray(self.receive.getActualTCPSpeed(),dtype=float),
                    'protective_stop':self.receive.isProtectiveStopped(),
                    'emergency_stop':self.receive.isEmergencyStopped()}
                from drivers.robots.extended_telemetry import read_extended
                row['extended_sensors']=read_extended(self.receive,row['timestamp'])
                with self.state_lock:
                    row['configuration_sensors']=copy.deepcopy(self.configuration_feedback)
                    self.feedback = row
                    self.feedback_error = None
                if started-last_record >= .1:
                    self.event('measured_feedback', **{k:v for k,v in row.items() if k not in ('timestamp','monotonic')})
                    last_record = started
                self.stopping.wait(max(0, .02-(time.monotonic()-started)))
            except Exception as error:
                self.feedback_error = str(error)
                self.stopping.wait(.05)

    def state(self, require_motion=False):
        with self.state_lock:
            row = None if self.feedback is None else dict(self.feedback)
        if self.feedback_error or row is None or time.monotonic()-row['monotonic'] > .5:
            raise RuntimeError('Fresh robot feedback unavailable: '+str(self.feedback_error))
        if row['mode'] not in (5,6,7):
            raise RuntimeError('Joint feedback unavailable in robot mode '+str(row['mode']))
        if require_motion and (row.get('gripper_state',{}).get('fault_raw',0) != 0 or row['mode'] != 7 or row['protective_stop'] or row['emergency_stop']):
            raise RuntimeError('Motion requires RUNNING and no hardware stops')
        return row

    def describe(self):
        result = {'robot_uid':'ur5_robotiq_realsense', 'label':'UR5e + Robotiq 2F-85',
            'base_frame':'base', 'tcp_frame':'tcp', 'primary_camera_uid':'front',
            'device_description':'Measured UR5e state and separate Robotiq/RealSense interfaces. Q stops and exits without automatic return. No task is running.',
            'hand':{'gripper':{'limits':[0.,1.], 'open':0., 'closed':1., 'tolerance':.02}},
            'cameras':[{'uid':s['uid'], 'width':640, 'height':480, 'depth_display_max_m':1.5,
                        'mounted':s['uid']=='wrist', 'mount_link':'tcp', 'serial':s['serial'], 'model':s.get('model')} for s in self.config['cameras']],
            'model':{'urdf':self.config['urdf'], 'joint_names':JOINTS,
                     'exclude_attached_tools':True}}
        if not Path(self.config['urdf']).is_file():
            result.pop('model')
        return result

    def read(self):
        row = self.state()
        # Fetch both live views before copying any bulky auxiliary sensor data.
        cameras = {}
        for uid, camera in self.cameras.items():
            read = camera.read
            if self.config.get('console_preview'):
                read = getattr(camera, 'read_preview', read)
            cameras[uid] = read()
        if not self.config.get('publish_depth',False):
            for camera in cameras.values():
                camera.pop('depth_m',None)
        stamps = [row['timestamp'], *(c['timestamp'] for c in cameras.values())]
        if max(stamps)-min(stamps) > .25:
            raise RuntimeError('Camera/robot acquisition skew exceeds .25 s')
        packet = {'timestamp':min(stamps), 'tcp_pose_base':matrix(row['tcp']).tolist(),
                'hand':{'gripper':row['hand']}, 'joint_positions':dict(zip(JOINTS,row['q'].tolist())),
                'gripper_state':dict(row['gripper_state']),
                'sensors':{
                    'robot_joint_velocity':{'kind':'joint_velocity','values':row['dq'].tolist(),'units':'rad/s','frame':'joint','timestamp':row['timestamp'],'max_age_s':.5,'status':'ok'},
                    'robot_tcp_speed':{'kind':'tcp_velocity','values':row['tcp_speed'].tolist(),'units':['m/s']*3+['rad/s']*3,'frame':'base','timestamp':row['timestamp'],'max_age_s':.5,'status':'ok'},
                    'robot_tcp_wrench':{'kind':'tcp_wrench','values':row['tcp_force'].tolist(),'units':['N']*3+['Nm']*3,'frame':'base','timestamp':row['timestamp'],'max_age_s':.5,'status':'ok','description':'Controller-reported compensated estimate; not an independent contact or grasp verdict.'},
                    'robot_status':{'kind':'robot_status','values':{'robot_mode':row['mode'],'protective_stop':row['protective_stop'],'emergency_stop':row['emergency_stop']},'units':'native_status','frame':'base','timestamp':row['timestamp'],'max_age_s':.5,'status':'ok'},
                }, 'cameras':cameras}
        packet['sensors'].update(copy.deepcopy(row.get('extended_sensors',{})))
        packet['sensors'].update(copy.deepcopy(row.get('configuration_sensors',{})))
        packet['sensors']['robot_controller_time']={'kind':'controller_time','units':'s','frame':'controller',**({'values':row['controller_time'],'timestamp':row['timestamp'],'max_age_s':.5,'status':'ok'} if 'controller_time' in row else {'status':'unavailable','message':'Controller time not supplied'})}
        for uid,camera in cameras.items():
            packet['sensors'][uid+'_camera_metadata']={'kind':'camera_metadata','units':'SDK_native_fields','frame':uid+'_optical','timestamp':camera['timestamp'],'max_age_s':.6,'status':'ok','values':{k:copy.deepcopy(camera[k]) for k in ['frame_metadata','frame_number','device_timestamp_ms','device_timestamp_domain','raw_depth_timestamp_ms','raw_depth_frame_number','depth_valid_fraction'] if k in camera}}
            if 'camera_profiles' in camera:
                packet['sensors'][uid+'_camera_factory_configuration']={'kind':'camera_factory_configuration','units':'mixed_explicit_in_fields','frame':uid+'_native_optical_frames','timestamp':camera['timestamp'],'max_age_s':.6,'status':'ok','description':'Factory internal calibration and startup options; not robot hand-eye geometry. Option sample timestamps are preserved.','values':{'profiles':camera['camera_profiles'],'options_at_start':camera.get('device_options_at_start',{}),'imu_calibration':camera.get('imu_status',{})}}
            for kind in ('accel','gyro'):
                m=camera.get('imu',{}).get(kind)
                name=uid+'_'+kind
                packet['sensors'][name]=({'kind':'imu_'+kind,'max_age_s':.5,'source':'RealSense motion sensor',**copy.deepcopy(m)} if m else {'kind':'imu_'+kind,'units':'m/s^2' if kind=='accel' else 'rad/s','frame':name+'_native','status':'unavailable','message':camera.get('imu_status',{}).get('message','No sample received')})
        return packet

    def _configuration_feedback(self):
        from drivers.robots.extended_telemetry import read_primary_tcp
        while not self.stopping.is_set():
            row={'kind':'tcp_installation_offset','units':['m']*3+['rad']*3,'frame':'tool_flange','max_age_s':5.,'source':'UR primary CartesianInfo','description':'Live controller TCP configuration; not a measured fingertip/contact geometry.'}
            try:
                value=read_primary_tcp(self.config['robot_ip']);row.update(values=value,status='ok',timestamp=time.time())
            except Exception as exc:row.update(status='unavailable',message=str(exc))
            with self.state_lock:self.configuration_feedback={'robot_tcp_installation_offset':row}
            self.stopping.wait(2.)

    def _open_control(self):
        if not self.config.get('enable_motion'):
            raise RuntimeError('Observation-only session: motion is disabled')
        self.state(require_motion=True)
        if self.control is not None:
            return
        import rtde_control
        runtime = self.root / '.run'
        runtime.mkdir(exist_ok=True)
        self.motion_file = (runtime / 'motion.lock').open('a')
        fcntl.flock(self.motion_file, fcntl.LOCK_EX|fcntl.LOCK_NB)
        # Coexist with the previous installation without creating or writing its files.
        legacy = self.config.get('legacy_lock')
        if legacy and Path(legacy).is_file():
            self.legacy_lock = open(legacy, 'rb')
            fcntl.flock(self.legacy_lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
        flags = rtde_control.RTDEControlInterface.FLAG_UPLOAD_SCRIPT
        if self.config.get('upper_registers', True):
            flags |= rtde_control.RTDEControlInterface.FLAG_UPPER_RANGE_REGISTERS
        self.event('control_connect_begin', frequency_hz=125., flags=int(flags))
        self.control = rtde_control.RTDEControlInterface(self.config['robot_ip'], frequency=125., flags=flags)
        self.event('control_interface_created')
        active_tcp = np.asarray(self.control.getTCPOffset(), dtype=float)
        self.event('control_tcp_offset_read', active_tcp=active_tcp)
        expected = np.asarray(self.config['tcp_offset'], dtype=float)
        if active_tcp.shape != (6,) or not np.allclose(active_tcp,expected,atol=1e-4,rtol=0):
            raise RuntimeError('Active controller TCP differs from the checked robot model')
        deadline=time.monotonic()+4
        while True:
            try:row=self.state(require_motion=True);break
            except RuntimeError:
                if time.monotonic()>deadline or self.feedback_error:raise
                time.sleep(.02)
        if np.max(np.abs(row['q']-np.asarray(self.initial['joints'])))>.02:
            raise RuntimeError('Robot moved since session startup; start a fresh session')
        self.event('control_connected_start_saved', **self.initial)

    def _check(self, stop, epoch, returning=False):
        if stop() or self.stopping.is_set() or (self.quit_latch.is_set() and not returning):
            raise InterruptedError('Cancelled by operator/stop')
        if returning:
            if self.abort_return.is_set(): raise InterruptedError('Return aborted by second Q')
        elif epoch != self.epoch:
            raise InterruptedError('Cancelled by stop epoch')
        return self.state(require_motion=True)

    def _check_workspace(self, tcp):
        xyz=np.asarray(tcp)[:3]
        if not np.isfinite(tcp).all() or np.any(xyz < self.config['workspace_min_m']) or np.any(xyz > self.config['workspace_max_m']):
            raise ValueError('TCP target or interpolated path is outside the configured workspace')

    def _move_joints(self, target, stop, epoch, returning=False):
        row=self._check(stop,epoch,returning)
        q0=row['q'].copy(); target=np.asarray(target,dtype=float)
        if target.shape!=(6,) or not np.isfinite(target).all() or np.max(np.abs(target-q0)) > 1.3:
            raise ValueError('Joint target invalid or too far from the measured start')
        path,period=profile(q0,target)
        if len(path)*period>40:
            raise ValueError('Bounded motion would exceed 40 seconds')
        # Precheck every dispatched joint target; the actual active TCP is explicit.
        for q in path[::4]:
            self._check(stop,epoch,returning)
            if not self.control.isJointsWithinSafetyLimits(q.tolist()):
                raise ValueError('UR controller rejected joint safety limits')
            with self.send_lock:
                self._check(stop,epoch,returning)
                tcp=self.control.getForwardKinematics(q.tolist(),self.config['tcp_offset'])
            self._check_workspace(tcp)
        if np.max(np.abs(self.state()['q']-q0))>.02:
            raise RuntimeError('Robot moved during path preflight')
        if not returning: self.waypoints.append(q0.copy())
        try:
            for q in path:
                started=time.monotonic();row=self._check(stop,epoch,returning)
                if np.max(np.abs(row['q']-q))>.08:
                    raise RuntimeError('Measured joint tracking error exceeded .08 rad')
                with self.send_lock:
                    self._check(stop,epoch,returning)
                    if self.control.servoJ(q.tolist(),0.,0.,period,.1,300) is False:
                        raise RuntimeError('UR rejected servoJ')
                time.sleep(max(0,period-(time.monotonic()-started)))
            deadline=time.monotonic()+3
            while np.max(np.abs(self._check(stop,epoch,returning)['q']-target))>.0015:
                if time.monotonic()>deadline: raise RuntimeError('Joint target did not settle')
                time.sleep(.02)
        finally:
            self._physical_stop()
        row=self.state()
        if not returning:self.waypoints.append(row['q'].copy())
        self.event('joint_motion_complete',target=target,actual=row['q'],returning=returning)
        return row

    def move_to(self, pose_base, *, stop):
        with self.action_lock:
            if not self.config.get('enable_motion',False):raise RuntimeError('Observation-only: motion disabled')
            epoch=self.epoch;self._check(stop,epoch)
            row=self.state(require_motion=True)
            goal=np.asarray(pose_base,dtype=float)
            if goal.shape!=(4,4) or not np.isfinite(goal).all():raise ValueError('Invalid target matrix')
            if not np.allclose(goal[3],[0,0,0,1],atol=1e-8) or not np.allclose(goal[:3,:3].T@goal[:3,:3],np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(goal[:3,:3]),1.,atol=1e-6):
                raise ValueError('Target must be a rigid SE(3) transform')
            start=matrix(row['tcp'])
            distance=np.linalg.norm(goal[:3,3]-start[:3,3])
            angle=Rotation.from_matrix(goal[:3,:3]@start[:3,:3].T).magnitude()
            # Upstream validates the requested increment at 30 mm. This device
            # rechecks an absolute goal against newer measured feedback, so allow
            # at most 2 mm of bounded observation/settling discrepancy.
            limits=(.18,math.radians(65)) if self.calibration_depth else (.032,math.radians(15.1))
            if not self.calibration_depth and not self.config.get('tcp_geometry_verified', False) and angle>math.radians(.1):
                raise ValueError('Rotation requires verified physical TCP geometry')
            if distance>limits[0] or angle>limits[1]:raise ValueError('Requested motion exceeds this operation limit')
            tcp=np.r_[goal[:3,3],Rotation.from_matrix(goal[:3,:3]).as_rotvec()]
            self._check_workspace(tcp)
            self._open_control()
            with self.send_lock:
                self._check(stop,epoch)
                if not self.control.isPoseWithinSafetyLimits(tcp.tolist()):raise ValueError('UR rejected TCP safety limits')
                q=self.control.getInverseKinematics(tcp.tolist(),row['q'].tolist())
            result=self._move_joints(q,stop,epoch)
            error=np.linalg.norm(result['tcp'][:3]-tcp[:3])
            rotation_error=Rotation.from_matrix(matrix(result['tcp'])[:3,:3]@goal[:3,:3].T).magnitude()
            reached=error<.002 and rotation_error<math.radians(1.)
            if self.calibration_depth and not reached:
                raise RuntimeError('Calibration target was not reached in measured TCP feedback')
            return {'tcp_pose_base':matrix(result['tcp']).tolist(),'stop_reason':'reached' if reached else 'no_progress'}

    def set_hand(self, targets, *, stop):
        with self.action_lock:
            if not self.config.get('enable_motion',False):raise RuntimeError('Observation-only: gripper writes disabled')
            if set(targets)!={'gripper'}:raise ValueError('Only gripper channel is supported')
            epoch=self.epoch;self._check(stop,epoch)
            self._physical_stop()
            value=float(targets['gripper'])
            if not math.isfinite(value) or not 0<=value<=1:raise ValueError('Invalid gripper target')
            with self.send_lock:
                self._check(stop,epoch);self.gripper.write(value)
            deadline=time.monotonic()+4;previous=None;still=0
            while True:
                row=self._check(stop,epoch);actual=row['hand']
                still=still+1 if previous is not None and abs(actual-previous)<.004 else 0
                previous=actual
                if abs(actual-value)<.02:reason='reached';break
                if still>=12:reason='closure_settled';break
                if time.monotonic()>deadline:reason='timeout';break
                time.sleep(.05)
            self.event('hand_complete',requested=value,measured=actual,stop_reason=reason)
            return {'hand':{'gripper':actual},'stop_reason':reason}

    @contextmanager
    def calibration_scope(self):
        self.calibration_depth+=1
        try:yield
        finally:self.calibration_depth-=1

    def _physical_stop(self):
        if self.control is None:return
        with self.send_lock:
            if self.control.servoStop(.5) is False:raise RuntimeError('Physical stop rejected')
        requested=time.time();deadline=time.monotonic()+2
        while True:
            row=self.state()
            if row['timestamp']>requested and np.max(np.abs(row['dq']))<.01:return
            if time.monotonic()>deadline:raise RuntimeError('Physical stop is not confirmed by fresh velocity feedback')
            time.sleep(.02)

    def stop(self):
        self.epoch+=1
        self._physical_stop()

    def request_quit(self):
        if self.quit_latch.is_set():self.abort_return.set()
        self.quit_latch.set();self.quit_requested.set();self.epoch+=1
        self.event('operator_q',second=self.abort_return.is_set())
        self._physical_stop()

    def return_to_start(self):
        if not self.config.get('allow_start_return',False):
            self._physical_stop()
            return {'returned':False,'reason':'Automatic return disabled; stopped in place.'}
        if self.control is None or self.initial is None:
            return {'returned':False,'reason':'No control motion was started'}
        if not self.action_lock.acquire(timeout=8):raise RuntimeError('Active action did not exit; return refused')
        self.returning=True
        try:
            self._physical_stop();row=self.state(require_motion=True)
            start=np.asarray(self.initial['joints'])
            if np.max(np.abs(row['q']-start))<.0015:
                self.event('return_verified',actual=row['q'],already_at_start=True)
                return {'returned':True,'already_at_start':True}
            deadline=time.monotonic()+180
            # Retrace the short joint segments used by this session; do not use
            # a direct unrecorded shortcut across the workspace.
            for q in [*reversed(self.waypoints),start]:
                if self.abort_return.is_set() or time.monotonic()>deadline:raise InterruptedError('Return aborted or timed out')
                if np.max(np.abs(self.state()['q']-start))<.0015:break
                if np.max(np.abs(self.state()['q']-q))<.0015:continue
                self._move_joints(q,lambda:False,self.epoch,returning=True)
            row=self.state()
            if np.max(np.abs(row['q']-start))>.002:raise RuntimeError('Startup pose return not verified')
            self.event('return_verified',actual=row['q'],already_at_start=False)
            return {'returned':True,'actual_joints':row['q'].tolist()}
        finally:
            self._physical_stop();self.returning=False;self.action_lock.release()

    def close(self):
        if self.closed:return
        self.closed=True;self.quit_latch.set();self.abort_return.set()
        try:self.stop()
        except Exception as error:self.event('close_stop_error',error=str(error))
        self.stopping.set()
        for camera in self.cameras.values():
            try:camera.close()
            except Exception:pass
        if self.receiver_thread:self.receiver_thread.join(2)
        if getattr(self,"configuration_thread",None):self.configuration_thread.join(3)
        if self.control:
            try:self.control.stopScript();self.control.disconnect()
            except Exception:pass
        if self.receive:
            try:self.receive.disconnect()
            except Exception:pass
        if self.gripper:self.gripper.close()
        if self.legacy_lock:self.legacy_lock.close()
        if self.motion_file:self.motion_file.close()


def create(config):
    return UR5Device(config)
