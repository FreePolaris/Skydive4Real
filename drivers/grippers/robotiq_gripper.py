"""Separate Modbus interface. Construction and reads never activate or write."""
import math
import threading
import time


def decode_registers(registers, timestamp=None):
    if len(registers) != 3 or any(not isinstance(x,int) or not 0 <= x <= 65535 for x in registers):
        raise RuntimeError('Invalid gripper feedback registers')
    # Standard Robotiq register byte layout. The existing lab gateway's
    # position mapping is confirmed by old scripts; other fields stay raw
    # and explicitly unvalidated until hardware acceptance.
    status = registers[0] >> 8
    return {
        'timestamp': time.time() if timestamp is None else timestamp,
        'raw_registers': list(registers),
        'measured_normalized_position': (registers[2] >> 8) / 255.,
        'measured_position_raw': registers[2] >> 8,
        'requested_position_raw': registers[1] & 255,
        'current_raw': registers[2] & 255,
        'status_raw': status, 'activated_bit': status & 1,
        'activation_status_raw': (status >> 4) & 3,
        'object_status_raw': (status >> 6) & 3,
        'fault_raw': registers[1] >> 8,
        'status_mapping': 'standard_robotiq_unvalidated_on_lab_gateway',
        'open': 0., 'closed': 1., 'jaw_width_m': None,
        'grasp_verified': None,
    }


class Gripper:
    def __init__(self, ip, *, port=502, enable_write=False, speed=50, force=20):
        from pymodbus.client import ModbusTcpClient
        if any(type(x) is not int or not 0 <= x <= 255 for x in (speed,force)):
            raise ValueError('Speed/force must be raw register integers [0,255]')
        self.enable_write, self.speed, self.force = enable_write, speed, force
        self.client = ModbusTcpClient(ip,port=port,timeout=.2,retries=0)
        self.lock = threading.Lock()
        if not self.client.connect():
            self.client.close()
            raise RuntimeError('Gripper Modbus connection failed')

    def read_state(self):
        with self.lock:
            reply=self.client.read_input_registers(0,count=3,device_id=1)
        if reply.isError():raise RuntimeError('Gripper measured feedback unavailable')
        return decode_registers(reply.registers)

    def read(self):
        return self.read_state()['measured_normalized_position']

    def write(self,value):
        if not self.enable_write:raise RuntimeError('Observation-only: gripper writes disabled')
        if not math.isfinite(value) or not 0 <= value <= 1:raise ValueError('Invalid gripper target')
        state=self.read_state()
        if state['fault_raw'] or not state['activated_bit']:
            raise RuntimeError('Gripper is not confirmed activated/fault-free; no automatic activation')
        with self.lock:
            reply=self.client.write_registers(0,[0x0900,round(value*255),(self.speed<<8)|self.force,0,0,0,0,1],device_id=1)
        if reply.isError():raise RuntimeError('Gripper rejected command')

    def activate(self, *, stop=lambda:False):
        if not self.enable_write:raise RuntimeError('Observation-only: activation disabled')
        for values in [[0,0,0,0,0,0,0,1],[0x0100,0,(self.speed<<8)|self.force,0,0,0,0,1]]:
            if stop():raise InterruptedError('Activation cancelled')
            with self.lock:
                reply=self.client.write_registers(0,values,device_id=1)
            if reply.isError():raise RuntimeError('Gripper activation rejected')
            time.sleep(.2)
        deadline=time.monotonic()+8
        while time.monotonic()<deadline:
            if stop():raise InterruptedError('Activation cancelled')
            state=self.read_state()
            if state['activated_bit'] and state['activation_status_raw']==3 and not state['fault_raw']:
                return state
            time.sleep(.1)
        raise RuntimeError('Activation was not confirmed by measured registers')

    def close(self):
        self.client.close()
