"""Starter protocol facts only; compatibility with the physical unit is unverified."""
BASE_PACKET=bytes.fromhex("ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99")


def build_packet(steering: int=128, throttle: int=128) -> bytes:
    if type(steering) is not int or type(throttle) is not int:
        raise ValueError("Wire values must be integers")
    if not 0<=steering<=255 or not 0<=throttle<=255:
        raise ValueError("Wire values must be within byte range")
    packet=bytearray(BASE_PACKET)
    packet[9],packet[10]=steering,throttle
    packet[14]=packet[9]^packet[10]^packet[11]
    return bytes(packet)
