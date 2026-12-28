"""Explicitly authorized UDP transport and verified proportional byte mapping."""
from dataclasses import dataclass
import ipaddress
import json
from pathlib import Path
import socket
import time

from .protocol import build_packet


REQUIRED_VERIFICATIONS=('camera_verified','neutral_verified','steering_verified',
    'throttle_verified','emergency_stop_verified','watchdog_verified','calibration_verified')


@dataclass(frozen=True)
class ActuatorCalibration:
    steering_left: int=64
    steering_center: int=128
    steering_right: int=192
    throttle_neutral: int=128
    throttle_forward: int=192
    steering_limit: float=.5
    throttle_limit: float=.15

    def __post_init__(self):
        for key in ('steering_left','steering_center','steering_right','throttle_neutral','throttle_forward'):
            value=getattr(self,key)
            if type(value) is not int or not 0<=value<=255: raise ValueError('Invalid calibrated byte value')
        if not min(self.steering_left,self.steering_right)<self.steering_center<max(self.steering_left,self.steering_right):
            raise ValueError('Steering center must lie between verified limits')
        if self.throttle_neutral==self.throttle_forward or not 0<self.throttle_limit<=1 or not 0<self.steering_limit<=1:
            raise ValueError('Invalid calibrated forward/steering limits')

    def encode(self,command):
        steering=command.steering*self.steering_limit
        end=self.steering_left if steering<0 else self.steering_right
        wheel=round(self.steering_center+abs(steering)*(end-self.steering_center))
        gas=round(self.throttle_neutral+command.throttle*self.throttle_limit*(self.throttle_forward-self.throttle_neutral))
        return build_packet(wheel,gas)


def load_verified_profile(path):
    profile=json.loads(Path(path).read_text(encoding='utf-8'))
    missing=[key for key in REQUIRED_VERIFICATIONS if profile.get(key) is not True]
    if missing: raise PermissionError('Physical operation is locked; unverified: '+', '.join(missing))
    if not profile.get('verification_evidence'):
        raise PermissionError('Document actual verification evidence before physical operation')
    calibration=ActuatorCalibration(**profile['actuator_calibration'])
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

    def apply(self,command):
        if not command.is_valid_at(self.clock()):
            raise TimeoutError('Expired actuator request')
        self.transport.send(self.calibration.encode(command))

    def close(self): self.transport.close()
