"""Read-only RTDE telemetry. Target values are never relabelled as actual measurements."""
import math
import socket
import struct
import time

# source method, units, frame, meaning
FIELDS = {
 'actual_joint_current': ('getActualCurrent','A','joint','Actual joint motor current; not joint torque.'),
 'actual_joint_voltage': ('getActualJointVoltage','V','joint','Actual joint voltage.'),
 'joint_temperature': ('getJointTemperatures','degC','joint','Controller joint temperatures.'),
 'joint_mode': ('getJointMode','UR_enum','joint','Native joint mode codes.'),
 'joint_control_output': ('getJointControlOutput','A','joint','Controller joint-current output; not actual torque.'),
 'target_joint_position': ('getTargetQ','rad','joint','Controller target joint position, not actual position.'),
 'target_joint_velocity': ('getTargetQd','rad/s','joint','Controller target joint velocity.'),
 'target_joint_acceleration': ('getTargetQdd','rad/s^2','joint','Controller target joint acceleration.'),
 'target_joint_current': ('getTargetCurrent','A','joint','Controller target joint current.'),
 'target_joint_torque': ('getTargetMoment','Nm','joint','TARGET joint torque; no actual joint-torque channel is claimed.'),
 'target_tcp_pose': ('getTargetTCPPose',['m']*3+['rad']*3,'base','Target TCP pose; orientation is a rotation vector.'),
 'target_tcp_speed': ('getTargetTCPSpeed',['m/s']*3+['rad/s']*3,'base','Target TCP spatial velocity.'),
 'tool_accelerometer': ('getActualToolAccelerometer','m/s^2','tool_sensor_native','Tool accelerometer; axes are sensor-native and not assumed BASE.'),
 'ft_raw_wrench': ('getFtRawWrench','SDK_reported_raw','controller_ft_native','Raw controller F/T output; calibration/zero/physical scaling unverified. Not contact or grasp truth.'),
 'speed_scaling': ('getSpeedScaling','ratio','controller','Controller speed scaling.'),
 'speed_scaling_combined': ('getSpeedScalingCombined','ratio','controller','Combined controller speed scaling.'),
 'target_speed_fraction': ('getTargetSpeedFraction','ratio','controller','Requested controller speed fraction.'),
 'runtime_state': ('getRuntimeState','UR_enum','controller','Native program runtime state.'),
 'robot_status_bits': ('getRobotStatus','bitmask','controller','Native robot status bitmask.'),
 'safety_mode': ('getSafetyMode','UR_enum','controller','Native safety mode; no automatic protection changes.'),
 'safety_status_bits': ('getSafetyStatusBits','bitmask','controller','Native safety-status bitmask.'),
 'digital_input_bits': ('getActualDigitalInputBits','bitmask','controller_io','Input bits; attached-device meanings not mapped.'),
 'digital_output_bits': ('getActualDigitalOutputBits','bitmask','controller_io','Output readback; never writes outputs.'),
 'analog_input_0': ('getStandardAnalogInput0','native_io_mode_unverified','controller_io','Native analog input; V/A mode must be checked before interpretation.'),
 'analog_input_1': ('getStandardAnalogInput1','native_io_mode_unverified','controller_io','Native analog input; attached device is unspecified.'),
 'analog_output_0': ('getStandardAnalogOutput0','native_io_mode_unverified','controller_io','Native analog output readback; never writes.'),
 'analog_output_1': ('getStandardAnalogOutput1','native_io_mode_unverified','controller_io','Native analog output readback; never writes.'),
 'main_voltage': ('getActualMainVoltage','V','controller','Actual main voltage.'),
 'robot_voltage': ('getActualRobotVoltage','V','controller','Actual robot voltage.'),
 'robot_current': ('getActualRobotCurrent','A','controller','Actual robot current.'),
 'momentum': ('getActualMomentum','kg*m/s','controller','Controller-reported robot momentum norm.'),
 'controller_execution_time': ('getActualExecutionTime','ms','controller','Controller execution-time telemetry, not API latency.'),
 'configured_payload': ('getPayload','kg','tool_configuration','Controller payload SETTING; actual physical load has not been independently validated.'),
 'configured_payload_cog': ('getPayloadCog','m','tool_configuration','Configured payload centre of gravity, not a measured object centre.'),
 'configured_payload_inertia': ('getPayloadInertia','kg*m^2','tool_configuration','Configured inertia [Ixx,Iyy,Izz,Ixy,Ixz,Iyz].'),
}

def finite(value):
    if isinstance(value,(list,tuple)):return all(finite(x) for x in value)
    return isinstance(value,(bool,int,float)) and math.isfinite(value)

def read_extended(receive, timestamp):
    result={}
    for key,(method,units,frame,description) in FIELDS.items():
        row={'kind':key,'units':units,'frame':frame,'timestamp':timestamp,'max_age_s':.5,
             'source':'rtde_receive.'+method,'description':description}
        try:
            value=getattr(receive,method)()
            if not finite(value):raise ValueError('Nonfinite or malformed SDK value')
            row.update(status='ok',values=value)
        except Exception as exc:
            row.update(status='unavailable',message=type(exc).__name__+': '+str(exc)[:240])
        result['robot_'+key]=row
    return result

def read_primary_tcp(host, timeout=2.):
    """Read CartesianInfo on primary port; never uploads URScript."""
    def exact(sock,n):
        data=b''
        while len(data)<n:
            b=sock.recv(n-len(data))
            if not b:raise RuntimeError('Primary stream closed')
            data+=b
        return data
    deadline=time.monotonic()+timeout
    with socket.create_connection((host,30001),timeout=timeout) as sock:
        while time.monotonic()<deadline:
            sock.settimeout(max(.05,deadline-time.monotonic()))
            size,kind=struct.unpack('>IB',exact(sock,5))
            if not 5<=size<=1000000:raise RuntimeError('Invalid primary message size')
            body=exact(sock,size-5)
            if kind!=16:continue
            i=0
            while i+5<=len(body):
                length,subtype=struct.unpack('>IB',body[i:i+5])
                if length<5 or i+length>len(body):break
                if subtype==4 and length>=101:
                    return list(struct.unpack('>12d',body[i+5:i+101])[6:12])
                i+=length
    raise TimeoutError('No primary CartesianInfo received')
