import importlib.util
import socket
import time
from pathlib import Path

import pytest

import config
from car_link import (CarLink, DryRunLink, UdpLink, build_packet, steering_byte,
                      throttle_byte)
from commands import STOP, Command
from link_tools import (STOP_COUNT, STOP_PACKET, RecordingLink, UdpReceiver,
                        dropping_link)

REFERENCE_SCRIPT = (Path(__file__).resolve().parent.parent
                    / "my-car-control" / "beginner_car_control.py")
# The bytes of the car are read from config, because measured values will replace them.
LEFT, RIGHT = config.STEERING_BYTE_LEFT, config.STEERING_BYTE_RIGHT
FORWARD, STOPPED = config.FORWARD_BYTE, config.STOP_BYTE
LIMITED = throttle_byte(config.SPEED_LIMIT)
STEERING_BYTES = range(min(LEFT, RIGHT), max(LEFT, RIGHT) + 1)
# From backward (manual driving) to forward.
THROTTLE_BYTES = range(min(config.BACKWARD_BYTE, FORWARD),
                       max(config.BACKWARD_BYTE, FORWARD) + 1)
# Every steering value of the scale in steps of a tenth.
STEERING_VALUES = [tenth / 10 for tenth in range(1001)]


@pytest.fixture(scope="module")
def reference_script():
    """The script of the car. Loading it defines its functions and runs nothing."""
    if not REFERENCE_SCRIPT.exists():
        pytest.skip("beginner_car_control.py is missing")
    specification = importlib.util.spec_from_file_location("reference_car", REFERENCE_SCRIPT)
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def assert_valid_packet(packet):
    """FR-002: 16 bytes, byte 14 is the XOR of 9 to 11, the rest is the reference."""
    assert len(packet) == 16
    assert packet[14] == packet[9] ^ packet[10] ^ packet[11]
    for offset in set(range(16)) - {9, 10, 14}:
        assert packet[offset] == STOP_PACKET[offset], f"byte {offset}"


def test_every_packet_equals_the_packet_of_the_reference_script(reference_script):
    for steering in STEERING_BYTES:
        for throttle in THROTTLE_BYTES:
            packet = build_packet(steering, throttle)
            assert packet == bytes(reference_script.build_packet(steering, throttle))
            assert (packet[9], packet[10]) == (steering, throttle)
            assert_valid_packet(packet)


def test_stopped_packet_is_the_reference_layout():
    assert build_packet(0x80, 0x80) == STOP_PACKET


def test_building_a_packet_does_not_change_the_base_packet():
    base = bytes(config.BASE_PACKET)
    build_packet(LEFT, FORWARD)
    assert config.BASE_PACKET == base


@pytest.mark.parametrize("steering, throttle", [(-1, 128), (256, 128), (128, -1), (128, 256)])
def test_values_that_are_no_bytes_are_rejected(steering, throttle):
    with pytest.raises(ValueError):
        build_packet(steering, throttle)


@pytest.mark.parametrize("steering, expected", [
    (0, LEFT), (50, config.CENTER_BYTE), (100, RIGHT)])
def test_steering_byte_of_the_ends_and_the_center(steering, expected):
    assert steering_byte(steering) == expected


def test_steering_byte_is_monotonic_and_stays_in_the_range():
    values = [steering_byte(steering) for steering in STEERING_VALUES]
    assert values == sorted(values, reverse=LEFT > RIGHT)
    assert min(values) == min(LEFT, RIGHT) and max(values) == max(LEFT, RIGHT)


def test_same_angle_gives_a_byte_farther_from_the_center_on_the_left(monkeypatch):
    """The left turning radius is larger, so the same angle needs more of the lock."""
    for setting, value in [("CENTER_BYTE", 128), ("STEERING_BYTE_LEFT", 64),
                           ("STEERING_BYTE_RIGHT", 192), ("TURNING_RADII_LEFT", ((0.0, 8.0),)),
                           ("TURNING_RADII_RIGHT", ((0.0, 6.0),)), ("WHEELBASE", 4.0)]:
        monkeypatch.setattr(config, setting, value)
    # 14 units are 25.2 degrees, inside the limits of 27.3 left and 35.3 right.
    for units in range(1, 15):
        left = 128 - steering_byte(50 - units)
        right = steering_byte(50 + units) - 128
        assert left > right > 0, f"{units} units: left {left}, right {right}"


def test_steering_byte_with_the_measured_radii():
    assert (config.TURNING_RADII_LEFT[0][1], config.TURNING_RADII_RIGHT[0][1]) == (16.0, 11.5)
    # 45 degrees is more than both sides reach, so each gets its outermost byte.
    assert (steering_byte(25), steering_byte(75)) == (LEFT, RIGHT)
    # 5 units are 9 degrees: 9 / 14.14 of the left lock and 9 / 19.45 of the right.
    left, right = steering_byte(45), steering_byte(55)
    assert (left, right) == (82, 161)  # 128 - 0.636 * 72 and 128 + 0.463 * 72
    assert config.CENTER_BYTE - left > right - config.CENTER_BYTE


@pytest.mark.parametrize("speed, expected", [
    (0, STOPPED), (100, FORWARD), (50, round((STOPPED + FORWARD) / 2))])
def test_throttle_byte(speed, expected):
    assert throttle_byte(speed) == expected


@pytest.mark.parametrize("speed, expected", [(20, 0x99), (60, 0xCC), (100, 0xFF)])
def test_throttle_bytes_of_the_measured_speeds(speed, expected):
    assert throttle_byte(speed) == expected


def test_send_never_exceeds_the_speed_limit(monkeypatch):
    for limit, expected in ((20.0, 0x99), (60.0, 0xCC)):
        monkeypatch.setattr(config, "SPEED_LIMIT", limit)
        link = RecordingLink()
        link.send(Command(50, 100))
        assert link.packets[-1][config.THROTTLE_OFFSET] == expected


def test_throttle_byte_never_drives_backward():
    values = [throttle_byte(speed) for speed in STEERING_VALUES]
    assert values == sorted(values, reverse=FORWARD < STOPPED)
    assert min(values) == min(STOPPED, FORWARD) and max(values) == max(STOPPED, FORWARD)


@pytest.mark.parametrize("command, steering, throttle", [
    (Command(50, 0), config.CENTER_BYTE, STOPPED),
    (Command(0, 100), LEFT, LIMITED),
    (Command(100, 100), RIGHT, LIMITED),
    (Command(-20, -100), LEFT, STOPPED),  # a command outside the scale is limited first
    (Command(500, 500), RIGHT, LIMITED),
])
def test_send_turns_a_command_into_one_packet(command, steering, throttle):
    link = RecordingLink()
    link.send(command)
    assert link.packets == [build_packet(steering, throttle)]


def test_command_that_is_not_a_number_makes_no_packet():
    link = RecordingLink()
    with pytest.raises(ValueError):
        link.send(Command(float("nan"), 50))
    assert link.packets == []


def test_stop_sends_the_stopped_packet_several_times():
    link = RecordingLink()
    link.send(Command(0, 100))
    link.stop()
    assert link.packets[1:] == [STOP_PACKET] * STOP_COUNT
    # Spread over time, so that one short loss does not take all of them.
    assert link.times[-1] - link.times[1] >= 0.8 * 9 * config.STOP_INTERVAL


def test_link_without_a_way_to_transmit_is_an_error():
    link = CarLink()
    link.close()
    with pytest.raises(NotImplementedError):
        link.send(STOP)


def test_dry_run_counts_packets_prints_changes_and_opens_no_socket(monkeypatch, capsys):
    def forbidden_socket(*arguments):
        raise AssertionError("a dry run opened a socket")

    monkeypatch.setattr(socket, "socket", forbidden_socket)
    link = DryRunLink()
    for _repeat in range(3):
        link.send(STOP)
    link.send(Command(100, 100))
    link.close()

    lines = capsys.readouterr().out.splitlines()
    assert link.packet_count == 4
    assert len(lines) == 3
    assert STOP_PACKET.hex(" ") in lines[0] and "steering 128, throttle 128" in lines[0]
    assert "packet 4" in lines[1]
    assert f"steering {RIGHT}, throttle {LIMITED}" in lines[1]
    assert lines[2] == "Dry run: 4 packets were made, none was sent"


def test_udp_link_sends_the_packets_over_the_network():
    with UdpReceiver() as receiver:
        link = UdpLink("127.0.0.1", receiver.port)
        link.send(Command(0, 100))
        link.stop()
        link.close()

    assert receiver.packets == [build_packet(LEFT, LIMITED)] + [STOP_PACKET] * STOP_COUNT


def test_send_bytes_tells_whether_the_packet_left():
    link, network = dropping_link()
    assert link.send_bytes(config.CENTER_BYTE, STOPPED) is True
    network.drop(60)
    assert link.send_bytes(config.CENTER_BYTE, STOPPED) is False
    assert DryRunLink().send_bytes(config.CENTER_BYTE, STOPPED) is True


def test_failed_packets_are_counted_and_reported_on_close(capsys):
    link, network = dropping_link()
    network.drop(60)
    for _attempt in range(3):
        link.send(STOP)
    assert capsys.readouterr().out == ""
    link.close()
    assert capsys.readouterr().out == "3 packets could not be sent to the car\n"


def test_link_without_failures_reports_nothing(capsys):
    link, _network = dropping_link()
    link.send(STOP)
    link.close()
    assert capsys.readouterr().out == ""


def test_stop_during_an_outage_sends_all_packets_when_the_network_returns(capsys):
    link, network = dropping_link()
    network.drop(2.0)
    link.stop()

    assert network.packets == [STOP_PACKET] * STOP_COUNT
    assert network.sent[0][0] >= network.outage[1]
    assert "MAY STILL BE DRIVING" not in capsys.readouterr().out


def test_stop_without_a_network_gives_up_and_warns(monkeypatch, capsys):
    monkeypatch.setattr(config, "STOP_TIMEOUT", 0.5)
    link, network = dropping_link()
    network.drop(60)
    start = time.perf_counter()
    link.stop()

    assert 0.5 <= time.perf_counter() - start < 1.0
    assert network.packets == []
    assert "THE CAR MAY STILL BE DRIVING" in capsys.readouterr().out


def test_safety_rule_blocks_other_addresses():
    """The fixture in conftest.py must keep the tests away from the real car."""
    link = UdpLink("192.0.2.1", 9)
    try:
        with pytest.raises(AssertionError):
            link.send(STOP)
    finally:
        link.close()
