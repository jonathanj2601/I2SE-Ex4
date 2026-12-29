"""Explicitly authorized UDP transport and verified proportional byte mapping."""
from dataclasses import dataclass
import ipaddress
import json
from pathlib import Path
import socket
import time

from .protocol import build_packet


REQUIRED_VERIFICATIONS=('camera_verified','neutral_verified','steering_verified',
    'throttle_verified','emergency_stop_verified','watchdog_verified','orientation_verified')


@dataclass(frozen=True)
class ActuatorCalibration:
    steering_left: int=64
    steering_center: int=128
    steering_right: int=192
    throttle_neutral: int=128
    throttle_forward: int=192
    steering_limit: float=.5
    throttle_limit: float=.15
    steering_deadband: int=0
    throttle_deadband: int=0
    # Measured separately when the two sides differ; None uses steering_deadband.
    steering_deadband_left: int|None=None
    steering_deadband_right: int|None=None

    def __post_init__(self):
        for key in ('steering_left','steering_center','steering_right','throttle_neutral','throttle_forward'):
            value=getattr(self,key)
            if type(value) is not int or not 0<=value<=255: raise ValueError('Invalid calibrated byte value')
        if not min(self.steering_left,self.steering_right)<self.steering_center<max(self.steering_left,self.steering_right):
            raise ValueError('Steering center must lie between verified limits')
        if self.throttle_neutral==self.throttle_forward or not 0<self.throttle_limit<=1 or not 0<self.steering_limit<=1:
            raise ValueError('Invalid calibrated forward/steering limits')
        for left in (True,False):
            end,deadband=self.steering_side(left)
            if type(deadband) is not int or not 0<=deadband<abs(end-self.steering_center):
                raise ValueError('Deadbands must fit inside the verified actuator range')
        if (type(self.steering_deadband) is not int or self.steering_deadband<0 or
                type(self.throttle_deadband) is not int or not 0<=self.throttle_deadband<abs(self.throttle_forward-self.throttle_neutral)):
            raise ValueError('Deadbands must fit inside the verified actuator range')

    def steering_side(self,left):
        """End byte and deadband of one side."""
        own=self.steering_deadband_left if left else self.steering_deadband_right
        return (self.steering_left if left else self.steering_right,
                self.steering_deadband if own is None else own)

    def encode(self,command):
        steering=command.steering*self.steering_limit
        end,deadband=self.steering_side(steering<0)
        sign=1 if end>self.steering_center else -1
        amount=(deadband+abs(steering)*(abs(end-self.steering_center)-deadband)) if steering else 0
        wheel=round(self.steering_center+sign*amount)
        sign=1 if self.throttle_forward>self.throttle_neutral else -1
        amount=(self.throttle_deadband+command.throttle*self.throttle_limit*(abs(self.throttle_forward-self.throttle_neutral)-self.throttle_deadband)) if command.throttle else 0
        gas=round(self.throttle_neutral+sign*amount)
        return build_packet(wheel,gas)


def load_verified_profile(path):
    profile=json.loads(Path(path).read_text(encoding='utf-8'))
    missing=[key for key in REQUIRED_VERIFICATIONS if profile.get(key) is not True]
    if missing: raise PermissionError('Physical operation is locked; unverified: '+', '.join(missing))
    if not profile.get('verification_evidence'):
        raise PermissionError('Document actual verification evidence before physical operation')
    if profile.get('control_mode','image') not in {'image','metric'}:
        raise ValueError('Choose image or metric control mode')
    if profile.get('control_mode','image')=='metric' and profile.get('calibration_verified') is not True:
        raise PermissionError('Metric control requires verified lens, ground and dynamics calibration')
    calibration=ActuatorCalibration(**profile['actuator_calibration'])
    # Wider ranges than the bench check exist only in a profile built from measurements.
    limits=profile.get('measured_limits') or {}
    wide=[b for b in (calibration.steering_left,calibration.steering_right) if not 96<=b<=160]
    if any(b not in limits.get('steering_bytes',()) for b in wide):
        raise PermissionError('Steering beyond 96-160 needs a profile built by scripts/build_profile_v2')
    if calibration.throttle_forward>152 or calibration.throttle_forward>144 and calibration.throttle_forward not in limits.get('throttle_bytes',()):
        raise PermissionError('Throttle above 144 needs a profile built by scripts/build_profile_v2, at most 152')
    endpoint=profile.get('control_endpoint',{})
    address=ipaddress.ip_address(endpoint['host']);port=endpoint['port']
    if (address.version!=4 or not address.is_private or address.is_loopback or address.is_multicast
            or address.is_unspecified or address.is_reserved
            or type(port) is not int or not 1<=port<=65535):
        raise ValueError('A verified private unicast IPv4 control endpoint is required')
    return profile,calibration,(str(address),port)


class UdpTransport:
    def __init__(self,endpoint,*,authorized=False,operator_present=False,socket_factory=None):
        if not authorized or not operator_present:
            raise PermissionError('Explicit hardware authorization and operator presence required')
        self.endpoint=endpoint
        self.socket=(socket_factory or socket.socket)(socket.AF_INET,socket.SOCK_DGRAM)
        self.socket.settimeout(.02)

    def send(self,packet):
        if len(packet)!=16: raise ValueError('Unexpected control packet length')
        if self.socket.sendto(packet,self.endpoint)!=len(packet):
            raise OSError('Incomplete UDP datagram')

    def close(self): self.socket.close()


class CalibratedActuator:
    def __init__(self,transport,calibration,clock=time.monotonic_ns):
        self.transport,self.calibration,self.clock=transport,calibration,clock
        self.last_packet=None
        self.last_sent_ns=None

    def apply(self,command):
        if not command.is_valid_at(self.clock()):
            raise TimeoutError('Expired actuator request')
        packet=self.calibration.encode(command)
        self.transport.send(packet)
        # Successful local UDP send, not a vehicle acknowledgment/speed sensor.
        self.last_packet=packet
        self.last_sent_ns=self.clock()

    def close(self): self.transport.close()
