"""The link to the real car: builds drive packets and sends them over UDP.

Based on beginner_car_control.py from the my-car-control repository. Driving forward
and steering were tested on our car.
"""

from __future__ import annotations

import socket
import time

import config
from commands import Command, degrees_from_steering, largest_wheel_degrees


def steering_byte(steering: float) -> int:
    """Convert steering from 0-100 to the byte of the car.

    Steering is the wanted direction, and the wheels reach only a part of the scale.
    The outermost byte of each side is taken as the largest wheel angle of that side,
    and a command beyond it gets that byte. So the same command gives the same wheel
    angle to both sides, as long as both sides can reach it.
    """
    angle = degrees_from_steering(steering)
    is_left = angle < 0
    share = min(1.0, abs(angle) / largest_wheel_degrees(is_left))
    outermost = config.STEERING_BYTE_LEFT if is_left else config.STEERING_BYTE_RIGHT
    return round(config.CENTER_BYTE + share * (outermost - config.CENTER_BYTE))


def throttle_byte(speed: float) -> int:
    """Convert speed from 0-100 to the byte of the car. It never drives backward."""
    share = speed / config.SPEED_MAX
    return round(config.STOP_BYTE + share * (config.FORWARD_BYTE - config.STOP_BYTE))


def build_packet(steering: int, throttle: int) -> bytes:
    """The packet for a steering byte and a throttle byte, with its checksum."""
    packet = bytearray(config.BASE_PACKET)
    packet[config.STEERING_OFFSET] = steering
    packet[config.THROTTLE_OFFSET] = throttle
    checksum = 0
    for offset in config.CHECKSUM_INPUT_OFFSETS:
        checksum ^= packet[offset]
    packet[config.CHECKSUM_OFFSET] = checksum
    return bytes(packet)


class CarLink:
    """Turns commands into packets. A subclass decides what happens to a packet."""

    def send(self, command: Command) -> None:
        """The last guard of the speed limit, whatever the command says."""
        speed = min(command.speed, config.SPEED_LIMIT)
        self.send_bytes(steering_byte(command.steering), throttle_byte(speed))

    def send_bytes(self, steering: int, throttle: int) -> bool:
        """True if the packet left the computer. Nobody confirms that it arrived."""
        return self._transmit(build_packet(steering, throttle))

    def stop(self) -> None:
        """Send the stop several times, because a UDP packet can get lost.

        Without a network it keeps trying, because the car may still be driving.
        """
        sent_count = 0
        give_up_at = time.perf_counter() + config.STOP_TIMEOUT
        while sent_count < config.STOP_REPEATS and time.perf_counter() < give_up_at:
            sent_count += self.send_bytes(config.CENTER_BYTE, config.STOP_BYTE)
            time.sleep(config.STOP_INTERVAL)
        if sent_count < config.STOP_REPEATS:
            print("THE CAR MAY STILL BE DRIVING. Switch it off by hand.")

    def close(self) -> None:
        """Release what the link uses."""

    def _transmit(self, packet: bytes) -> bool:
        raise NotImplementedError


class DryRunLink(CarLink):
    """Prints packets and sends nothing. A repeated packet is counted, not printed."""

    def __init__(self):
        self.packet_count = 0
        self._last_packet = None

    def close(self) -> None:
        print(f"Dry run: {self.packet_count} packets were made, none was sent")

    def _transmit(self, packet: bytes) -> bool:
        self.packet_count += 1
        if packet != self._last_packet:
            print(f"Dry run, packet {self.packet_count}: {packet.hex(' ')}  "
                  f"steering {packet[config.STEERING_OFFSET]}, "
                  f"throttle {packet[config.THROTTLE_OFFSET]}")
            self._last_packet = packet
        return True


class UdpLink(CarLink):
    """Sends packets to the car."""

    def __init__(self, address: str = config.CAR_ADDRESS, port: int = config.CONTROL_PORT):
        self._target = (address, port)
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._failed_count = 0

    def close(self) -> None:
        self._socket.close()
        if self._failed_count:
            print(f"{self._failed_count} packets could not be sent to the car")

    def _transmit(self, packet: bytes) -> bool:
        """A failed packet counts as a lost one: the next packet is sent as usual."""
        try:
            self._socket.sendto(packet, self._target)
        except OSError:
            self._failed_count += 1
            return False
        return True
