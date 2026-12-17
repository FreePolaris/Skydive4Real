"""Independent, serial-bound RealSense SDK RGB-D acquisition. No robot controls."""
from collections import deque
import copy
import threading
import time
from drivers.cameras.discovery import model_name
import cv2
import numpy as np

class Camera:
    def __init__(self, spec, stopping):
        import pyrealsense2 as rs
        self.spec, self.stopping = spec, stopping
        self.lock, self.latest, self.error = threading.Lock(), None, None
        self.motion_sensor = None
        self.imu_latest = {}
        self.imu_buffer = deque(maxlen=8192)
        self.motion_status = {'status':'unavailable','message':'Not opened'}
        self.pipeline = rs.pipeline()
        settings = rs.config()
        settings.enable_device(spec['serial'])
        settings.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        settings.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        settings.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, 30)
        settings.enable_stream(rs.stream.infrared, 2, 640, 480, rs.format.y8, 30)
        active = self.pipeline.start(settings)
        self.align = rs.align(rs.stream.color)
        device = active.get_device()
        self.model = device.get_info(rs.camera_info.name)
        self.serial = device.get_info(rs.camera_info.serial_number)
        expected = spec.get('model', '')
        if expected and model_name(expected) != model_name(self.model):
            self.pipeline.stop()
            raise RuntimeError('Camera model does not match configured serial: '+self.model)
        self.firmware = device.get_info(rs.camera_info.firmware_version)
        self.scale = device.first_depth_sensor().get_depth_scale()
        intr = active.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intrinsic = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1.]])
        self.distortion = list(intr.coeffs)
        self.distortion_model = str(intr.model)
        self.maps = None
        if any(abs(v) > 1e-10 for v in self.distortion):
            if intr.model == rs.distortion.inverse_brown_conrady:
                # Inverse-Brown coefficients map raw pixels to ideal rays. Invert
                # that mapping to build destination-to-source maps for remap().
                grid = np.stack(np.meshgrid(np.arange(640), np.arange(480)), -1).astype(np.float32)
                mapped = cv2.undistortPoints(grid.reshape(-1, 1, 2), self.intrinsic,
                    np.asarray(self.distortion), P=self.intrinsic).reshape(480, 640, 2)
                self.maps = (mapped[..., 0], mapped[..., 1])
            elif intr.model in (rs.distortion.brown_conrady, rs.distortion.modified_brown_conrady):
                self.maps = cv2.initUndistortRectifyMap(self.intrinsic,
                    np.asarray(self.distortion), None, self.intrinsic, (640, 480), cv2.CV_32FC1)
            else:
                self.pipeline.stop()
                raise RuntimeError('Unsupported nonzero RealSense distortion model')
        self.profile_metadata = self._profiles(active)
        self.device_options = self._options(device)
        self._open_motion(device, active)
        self.thread = threading.Thread(target=self.run, daemon=True, name='camera-'+spec['uid'])
        self.thread.start()

    def run(self):
        try:
            while not self.stopping.is_set():
                native = self.pipeline.wait_for_frames(1500)
                native_depth = native.get_depth_frame()
                if not native_depth:
                    continue
                native_raw = np.asanyarray(native_depth.get_data()).copy()
                infrared = {}
                for index in (1, 2):
                    ir = native.get_infrared_frame(index)
                    if ir:
                        infrared[str(index)] = {'image':np.asanyarray(ir.get_data()).copy(),
                            'device_timestamp_ms':ir.get_timestamp(),'frame_number':ir.get_frame_number(),
                            'metadata':self._frame_metadata(ir)}
                frames = self.align.process(native)
                color, depth = frames.get_color_frame(), frames.get_depth_frame()
                if not color or not depth:
                    continue
                rgb = cv2.cvtColor(np.asanyarray(color.get_data()), cv2.COLOR_BGR2RGB)
                depth_m = np.asanyarray(depth.get_data()).astype(np.float32)*self.scale
                if self.maps:
                    rgb = cv2.remap(rgb, *self.maps, cv2.INTER_LINEAR)
                    depth_m = cv2.remap(depth_m, *self.maps, cv2.INTER_NEAREST)
                sample = {'rgb': rgb, 'depth_m': depth_m, 'intrinsic': self.intrinsic.tolist(),
                    'distortion': [], 'timestamp': time.time(), 'frame_number': color.get_frame_number(),
                    'device_timestamp_ms': color.get_timestamp(), 'rectified': self.maps is not None,
                    'source_distortion_model': self.distortion_model,
                    'serial': self.serial, 'model': self.model, 'firmware': self.firmware,
                    'timestamp_clock': 'unix_host_acquisition',
                    'device_timestamp_domain': str(color.get_frame_timestamp_domain()),
                    'depth_scale_m': self.scale, 'depth_aligned_to': 'color',
                    'depth_units': 'm_optical_z', 'optical_frame': 'x_right_y_down_z_forward',
                    'monotonic_received': time.monotonic(), 'status': 'ok'}
                sample.update(native_depth_raw=native_raw, native_depth_m=native_raw.astype(np.float32)*self.scale,
                    infrared=infrared, camera_profiles=self.profile_metadata, device_options_at_start=self.device_options,
                    frame_metadata={'color':self._frame_metadata(color),'depth':self._frame_metadata(native_depth)},
                    raw_depth_timestamp_ms=native_depth.get_timestamp(),raw_depth_frame_number=native_depth.get_frame_number(),
                    depth_valid_fraction=float(np.count_nonzero(depth_m)/depth_m.size),
                    raw_depth_aligned_to=None, calibration_scope='Factory internal camera calibration; robot mount calibration is separate')
                with self.lock:
                    sample['imu'] = copy.deepcopy(self.imu_latest)
                    # Do not rescan the entire IMU history under the frame lock.
                    cutoff = time.time() - 1.
                    while self.imu_buffer and self.imu_buffer[0]['timestamp'] < cutoff:
                        self.imu_buffer.popleft()
                    recent = self.imu_buffer
                    sample['imu_samples_last_second']={kind:{
                        'values':np.asarray([x['values'] for x in recent if x['stream']==kind],dtype=np.float32).reshape(-1,3),
                        'host_receipt_timestamps':np.asarray([x['timestamp'] for x in recent if x['stream']==kind]),
                        'device_timestamps_ms':np.asarray([x['device_timestamp_ms'] for x in recent if x['stream']==kind]),
                        'frame_numbers':np.asarray([x['frame_number'] for x in recent if x['stream']==kind],dtype=np.int64),
                        'units':'m/s^2' if kind=='accel' else 'rad/s',
                        'frame':self.spec['uid']+'_'+kind+'_native'} for kind in ('accel','gyro')}
                    sample['imu_status'] = dict(self.motion_status)
                    self.latest = sample
        except Exception as error:
            if not self.stopping.is_set():
                self.error = str(error)

    def _snapshot(self):
        with self.lock:
            sample = self.latest
        if self.error:
            raise RuntimeError('Camera '+self.spec['uid']+': '+self.error)
        if sample is None or time.monotonic()-sample['monotonic_received'] > .6:
            raise RuntimeError('No fresh frame from '+self.spec['uid'])
        return sample

    def read_preview(self):
        # Each publication replaces the sample. cvtColor/remap allocate new RGB
        # storage, so the encoder can keep this view while newer frames arrive.
        sample = self._snapshot()
        rgb = sample['rgb'].view()
        rgb.setflags(write=False)
        return dict(rgb=rgb, serial=sample['serial'], frame_number=sample['frame_number'],
                    timestamp=sample['timestamp'], intrinsic=copy.deepcopy(sample['intrinsic']),
                    distortion=list(sample['distortion']))

    def read(self):
        sample = self._snapshot()
        return copy.deepcopy({k:v for k,v in sample.items() if k != 'monotonic_received'})

    def close(self):
        if self.motion_sensor is not None:
            try:self.motion_sensor.stop()
            except Exception:pass
            try:self.motion_sensor.close()
            except Exception:pass
        try:
            self.pipeline.stop()
        finally:
            self.thread.join(2)



    @staticmethod
    def _frame_metadata(frame):
        import pyrealsense2 as rs
        out={}
        for name in dir(rs.frame_metadata_value):
            value=getattr(rs.frame_metadata_value,name)
            if not isinstance(value,rs.frame_metadata_value):continue
            try:
                if frame.supports_frame_metadata(value):out[name]=frame.get_frame_metadata(value)
            except Exception:pass
        return out

    @staticmethod
    def _profiles(active):
        out={};profiles=list(active.get_streams())
        color=next(p for p in profiles if str(p.stream_type())=='stream.color')
        for p in profiles:
            key=str(p.stream_type()).replace('stream.','')+':'+str(p.stream_index())
            v=p.as_video_stream_profile();i=v.get_intrinsics()
            row={'width':v.width(),'height':v.height(),'fps':p.fps(),'format':str(p.format()),
                'intrinsic':[[i.fx,0,i.ppx],[0,i.fy,i.ppy],[0,0,1]],
                'distortion':list(i.coeffs),'distortion_model':str(i.model)}
            try:
                e=p.get_extrinsics_to(color)
                row['extrinsics_to_color']={'rotation_column_major':list(e.rotation),'translation_m':list(e.translation)}
            except Exception as exc:row['extrinsics_to_color_unavailable']=str(exc)
            out[key]=row
        return out

    @staticmethod
    def _options(device):
        out={}
        import pyrealsense2 as rs
        for sensor in device.query_sensors():
            name=sensor.get_info(rs.camera_info.name);values={}
            for option in sensor.get_supported_options():
                try:values[str(option)]={'value':sensor.get_option(option),'read_only':sensor.is_option_read_only(option)}
                except Exception as exc:values[str(option)]={'status':'unavailable','message':str(exc)}
            out[name]={'timestamp':time.time(),'values':values,'sample_scope':'startup; per-frame exposure/gain/timestamps are in frame_metadata'}
        return out

    def _open_motion(self,device,active):
        import pyrealsense2 as rs
        try:
            motion=next(s for s in device.query_sensors() if any(p.stream_type()==rs.stream.gyro for p in s.get_stream_profiles()))
            profiles=list(motion.get_stream_profiles());selected=[]
            for stream in [rs.stream.accel,rs.stream.gyro]:
                choices=[p for p in profiles if p.stream_type()==stream]
                selected.append(min(choices,key=lambda p:abs(p.fps()-(100 if stream==rs.stream.accel else 200))))
            color=active.get_stream(rs.stream.color);calibration={}
            for p in selected:
                key='accel' if p.stream_type()==rs.stream.accel else 'gyro'
                row={'fps':p.fps(),'frame':self.spec['uid']+'_'+key+'_native'}
                try:
                    intr=p.as_motion_stream_profile().get_motion_intrinsics()
                    row['intrinsics']={'data':np.asarray(intr.data).tolist(),'noise_variances':list(intr.noise_variances),'bias_variances':list(intr.bias_variances)}
                    e=p.get_extrinsics_to(color);row['extrinsics_to_color']={'rotation_column_major':list(e.rotation),'translation_m':list(e.translation)}
                except Exception as exc:row['calibration_unavailable']=str(exc)
                calibration[key]=row
            def receive(frame):
                try:
                    m=frame.as_motion_frame();v=m.get_motion_data()
                    key='accel' if frame.profile.stream_type()==rs.stream.accel else 'gyro'
                    row={'stream':key,'values':[v.x,v.y,v.z],'units':'m/s^2' if key=='accel' else 'rad/s',
                         'timestamp':time.time(),'device_timestamp_ms':frame.get_timestamp(),
                         'timestamp_domain':str(frame.get_frame_timestamp_domain()),'frame_number':frame.get_frame_number(),
                         'frame':self.spec['uid']+'_'+key+'_native','status':'ok'}
                    with self.lock:self.imu_latest[key]=row;self.imu_buffer.append(row)
                except Exception as exc:
                    with self.lock:self.motion_status={'status':'error','message':str(exc)}
            motion.open(selected);self.motion_sensor=motion;motion.start(receive)
            self.motion_status={'status':'ok','calibration':calibration,'clock_note':'Host receipt timestamps; independent streams are not asserted hardware-synchronous.'}
        except Exception as exc:
            self.motion_status={'status':'unavailable','message':str(exc)}
