"""Links and receivers that keep the packets, so that tests can check them."""

import socket
import threading
import time

import config
from car_link import CarLink, UdpLink

# The reference layout: centered steering, stopped throttle and its checksum.
STOP_PACKET = bytes.fromhex("ca 47 d5 00 00 00 00 00 66 80 80 80 00 00 80 99")
STOP_COUNT = 10  # FR-004


class RecordingLink(CarLink):
    """Keeps every packet and the time it was made."""

    def __init__(self):
        self.times = []
        self.packets = []
        self.closed = False

    def close(self):
        self.closed = True

    def _transmit(self, packet):
        self.times.append(time.perf_counter())
        self.packets.append(packet)
        return True


class UdpReceiver:
    """A car on this computer: receives packets on a free port of 127.0.0.1."""

    def __enter__(self):
        self.times = []
        self.packets = []
        self._socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._socket.bind(("127.0.0.1", 0))
        self._socket.settimeout(0.05)
        self.port = self._socket.getsockname()[1]
        self._done = threading.Event()
        self._thread = threading.Thread(target=self._receive, daemon=True)
        self._thread.start()
        return self

    def __exit__(self, *error):
        time.sleep(0.2)  # the last packets may still be on the way
        self._done.set()
        self._thread.join()
        self._socket.close()

    def _receive(self):
        while not self._done.is_set():
            try:
                packet = self._socket.recv(1024)
            except socket.timeout:
                continue
            self.times.append(time.perf_counter())
            self.packets.append(packet)


def assert_ends_stopped(packets):
    """FR-004: the last packets are centered and stopped, after a real drive."""
    assert packets[-STOP_COUNT:] == [STOP_PACKET] * STOP_COUNT
    drove = any(packet[config.THROTTLE_OFFSET] != config.STOP_BYTE for packet in packets)
    assert drove, "the car never drove"


def longest_gap(times):
    return max(later - earlier for earlier, later in zip(times, times[1:]))


class DroppingSocket:
    """Keeps the packets. Sending fails during an outage, as when WiFi drops."""

    def __init__(self):
        self.sent = []  # time and packet
        self.outage = (float("inf"), float("inf"))

    def drop(self, seconds):
        """The network is gone from now on, for this many seconds."""
        self.outage = (time.perf_counter(), time.perf_counter() + seconds)

    @property
    def packets(self):
        return [record[1] for record in self.sent]

    def sendto(self, packet, target):
        now = time.perf_counter()
        if self.outage[0] <= now < self.outage[1]:
            raise OSError("network is unreachable")
        self.sent.append((now, packet))

    def close(self):
        """Nothing to release."""


def dropping_link():
    """The real UdpLink with a network that can drop, and that network."""
    link = UdpLink("127.0.0.1", 9)
    link.close()
    network = link._socket = DroppingSocket()
    return link, network
