"""Tests for telling servos that share an id apart."""

import random

import pytest

from feetech_cli import cli
from feetech_cli import separate
from feetech_cli.protocol import BROADCAST_ID
from feetech_cli.registers import BAUDRATE_INDEX
from feetech_cli.registers import BAUDRATE_TABLE
from feetech_cli.registers import CONTROL_TABLE

ID = CONTROL_TABLE["id"].address
BAUD = CONTROL_TABLE["baud_rate"].address
TORQUE = CONTROL_TABLE["torque_enable"].address
LOCK = CONTROL_TABLE["lock"].address

#: Pulse width, in seconds, below which no fake servo sees a start bit and
#: above which every one does. In between each servo decides by chance.
NEVER_BELOW = 14e-6
ALWAYS_ABOVE = 18e-6


class SharedServo:
    """A servo reduced to what telling it apart touches.

    Parameters
    ----------
    servo_id : int
        Id it answers to.
    reading : int
        Stands in for its position, voltage and so on: servos with different
        readings give different answers.
    baudrate : int, optional
        Speed it listens at.
    """

    def __init__(self, servo_id, reading, baudrate=1000000):
        self.servo_id = servo_id
        self.reading = reading
        self.baudrate = baudrate
        self.locked = True
        self.torque = 1

    def write(self, address, value):
        """Apply a one byte register write."""
        if address == ID:
            self.servo_id = value
        elif address == BAUD:
            self.baudrate = BAUDRATE_TABLE[value]
        elif address == LOCK:
            self.locked = bool(value)
        elif address == TORQUE:
            self.torque = value


class SharedBus:
    """Stand-in for :class:`feetech_cli.separate.RawBus`.

    Parameters
    ----------
    servos : list of SharedServo
        Servos on the bus.
    baudrate : int, optional
        Speed the host starts at.
    stalled : sequence of int, optional
        Host speeds the adapter refuses to send a pulse at.
    seed : int, optional
        Seed of the chance each servo decides by.
    """

    def __init__(self, servos, baudrate=1000000, stalled=(), seed=0):
        self.servos = servos
        self.baudrate = baudrate
        self.stalled = set(stalled)
        self.random = random.Random(seed)
        self.pulses = []

    def set_baudrate(self, baudrate):
        self.baudrate = baudrate

    def transmits_at(self, baudrate):
        return baudrate not in self.stalled

    def _listening(self, servo_id):
        return [
            servo
            for servo in self.servos
            if servo_id in (servo.servo_id, BROADCAST_ID) and servo.baudrate == self.baudrate
        ]

    def read_params(self, servo_id, address, size):
        answers = {servo.reading for servo in self._listening(servo_id)}
        if not answers:
            return False, None
        if len(answers) > 1:
            return True, None
        return True, bytes([answers.pop()] * size)

    def anything_answers(self, servo_id, tries=1):
        return bool(self._listening(servo_id))

    def blind_write(self, servo_id, address, data, settle=0.0):
        for servo in self._listening(servo_id):
            servo.write(address, data[0])

    def pulse_write(self, servo_id, address, data, pulse):
        # A speed the adapter cannot produce swallows the pulse silently.
        if pulse.host_baudrate in self.stalled:
            return
        self.pulses.append(pulse)
        chance = (pulse.width - NEVER_BELOW) / (ALWAYS_ABOVE - NEVER_BELOW)
        for servo in self._listening(servo_id):
            if self.random.random() < chance:
                assert not servo.locked
                servo.write(address, data[0])


def three_at_id_one():
    return [SharedServo(1, reading) for reading in (10, 20, 30)]


def test_three_servos_end_up_with_their_own_ids():
    servos = three_at_id_one()
    bus = SharedBus(servos)
    assert separate.separate_ids(bus, 1, count=3) == [1, 2, 3]
    assert sorted(servo.servo_id for servo in servos) == [1, 2, 3]
    assert all(servo.baudrate == 1000000 for servo in servos)
    assert all(servo.locked for servo in servos)
    assert all(servo.torque == 0 for servo in servos)
    assert bus.baudrate == 1000000


def test_the_number_of_servos_need_not_be_given():
    servos = three_at_id_one() + [SharedServo(1, 40)]
    assert separate.separate_ids(SharedBus(servos), 1) == [1, 2, 3, 4]


def test_an_id_that_is_taken_is_left_alone():
    bystander = SharedServo(2, 99)
    servos = three_at_id_one() + [bystander]
    assert separate.separate_ids(SharedBus(servos), 1, count=3) == [1, 3, 4]
    assert bystander.servo_id == 2
    assert bystander.baudrate == 1000000


def test_pulse_speeds_the_adapter_stalls_on_are_skipped():
    servos = three_at_id_one()
    bus = SharedBus(servos, stalled=(460800, 500000, 250000))
    assert separate.separate_ids(bus, 1, count=3) == [1, 2, 3]
    assert not {pulse.host_baudrate for pulse in bus.pulses} & bus.stalled


def test_an_adapter_that_draws_no_pulse_is_an_error_and_the_speed_is_restored():
    servos = three_at_id_one()
    bus = SharedBus(servos, stalled=separate.PULSE_BAUDRATES)
    with pytest.raises(separate.SeparationError, match="none of the speeds"):
        separate.separate_ids(bus, 1, count=3)
    assert all(servo.baudrate == 1000000 for servo in servos)


def test_a_lone_servo_is_reported_and_put_back():
    servo = SharedServo(1, 10)
    with pytest.raises(separate.SeparationError, match="only one servo"):
        separate.separate_ids(SharedBus([servo]), 1)
    assert servo.baudrate == 1000000
    assert servo.servo_id == 1


def test_a_wrong_count_is_an_error():
    servos = three_at_id_one()[:2]
    with pytest.raises(separate.SeparationError, match="3 servos were expected"):
        separate.separate_ids(SharedBus(servos), 1, count=3)
    assert all(servo.baudrate == 1000000 for servo in servos)


def test_servos_whose_answers_agree_are_found_through_the_count():
    servos = [SharedServo(1, 10), SharedServo(1, 10)]
    lines = []
    assert separate.separate_ids(SharedBus(servos), 1, count=2, report=lines.append) == [1, 2]
    assert sorted(servo.servo_id for servo in servos) == [1, 2]
    assert any("answers agreed" in line for line in lines)


def test_servos_whose_answers_agree_are_looked_for_without_a_count():
    servos = [SharedServo(1, 10), SharedServo(1, 10)]
    assert separate.separate_ids(SharedBus(servos), 1) == [1, 2]
    assert sorted(servo.servo_id for servo in servos) == [1, 2]


def test_a_servo_moved_for_a_check_keeps_its_id():
    servos = three_at_id_one()
    bus = SharedBus(servos)
    assert separate.separate_ids(bus, 1) == [1, 2, 3]
    assert sorted(servo.servo_id for servo in servos) == [1, 2, 3]


def test_twenty_two_servos():
    servos = [SharedServo(1, reading) for reading in range(22)]
    bus = SharedBus(servos)
    assert separate.separate_ids(bus, 1, count=22) == list(range(1, 23))
    assert sorted(servo.servo_id for servo in servos) == list(range(1, 23))
    assert all(servo.baudrate == 1000000 and servo.locked for servo in servos)
    assert len(bus.pulses) < 3 * len(servos)


def test_too_few_ids_set_aside_is_an_error_and_the_speed_is_restored():
    servos = three_at_id_one()
    with pytest.raises(separate.SeparationError, match="no free id is left"):
        separate.separate_ids(SharedBus(servos), 1, count=2)
    assert all(servo.baudrate == 1000000 for servo in servos)


def test_pulse_candidates_bracket_the_middle_of_the_bit():
    groups = separate.pulse_candidates(separate.WORK_BAUDRATE)
    widths = [group[0].width for group in groups]
    bit_time = 1.0 / separate.WORK_BAUDRATE
    assert widths == sorted(widths)
    assert widths[0] < 0.5 * bit_time < widths[-1]
    for group in groups:
        for pulse in group:
            assert pulse.width == pytest.approx(pulse.low_bits / pulse.host_baudrate)


def test_pulse_byte_keeps_the_low_bits_low():
    assert separate.pulse_byte(1) == 0xFF
    assert separate.pulse_byte(7) == 0xC0
    assert separate.pulse_byte(9) == 0x00


def test_parse_status_rejects_a_collided_answer():
    intact = separate.build_packet(1, 0, [0x34, 0x12])
    assert separate.parse_status(intact, 1) == bytes([0x34, 0x12])
    collided = bytearray(intact)
    collided[5] &= 0x10
    assert separate.parse_status(bytes(collided), 1) is None
    assert separate.parse_status(intact, 2) is None
    assert separate.parse_status(b"", 1) is None


def test_work_baudrate_is_the_slowest_the_servos_offer():
    assert separate.WORK_BAUDRATE == min(BAUDRATE_INDEX)


def test_separate_ids_refuses_the_simulated_bus(capsys):
    assert cli.main(["--simulate", "separate-ids", "-y"]) == 1
    assert "cannot run on the simulated one" in " ".join(capsys.readouterr().out.split())
