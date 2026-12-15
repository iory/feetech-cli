"""Give servos that share one id different ids, without unplugging any.

Servos that answer to the same id receive the same packets, so no ordinary
instruction can address one of them alone. What does differ is the moment
each servo samples the line. This module sends an id change whose first
header byte only some of the servos take as a byte, and repeats until every
id is held by a single servo.

The method rests on three things measured on three HLS3950M (firmware 3.43)
behind a CH343 adapter:

- The servo's packet parser has no timeout. A packet whose bytes arrived a
  second apart was still executed, so the host can change its own speed in
  the middle of a packet.
- A header byte 0xFF is nothing but a start bit: one bit time of low. A
  single host byte sent at a faster speed draws a shorter low pulse of a
  width that can be chosen, see :func:`pulse_candidates`.
- At 38400 baud (26 us per bit) a pulse of 17.4 us was taken as a byte every
  time and one of 14 us never. In between it is chance, and the same chance
  for each of the three servos, measured one servo at a time over 50 pulses:
  about 1 in 4 at 15.2 us, 1 in 2 at 15.6 us and 3 in 4 at 16 us. The servos
  cannot be told apart by a threshold of their own; they part because each
  decides independently.
  A servo that misses the pulse sees a single 0xFF where the header needs
  two and drops the packet. Only the header is marginal; the id, the address
  and the checksum arrive as ordinary bytes.

The threshold is not assumed. :func:`separate_ids` starts from half a bit
time and moves towards longer pulses when no servo follows and towards
shorter ones when all of them do.

Other models and other adapters have not been tried.
"""

import time
from collections import namedtuple

import serial

from feetech_cli.protocol import BROADCAST_ID
from feetech_cli.protocol import INST_PING
from feetech_cli.protocol import INST_READ
from feetech_cli.protocol import INST_WRITE
from feetech_cli.protocol import FeetechError
from feetech_cli.protocol import checksum
from feetech_cli.registers import BAUDRATE_INDEX
from feetech_cli.registers import CONTROL_TABLE
from feetech_cli.registers import EEPROM_LOCKED
from feetech_cli.registers import EEPROM_UNLOCKED
from feetech_cli.registers import SCAN_BAUDRATES

#: Bus speed the servos are moved to while they are told apart: the slowest
#: one they offer, because the longer the bit, the finer a pulse can be
#: placed inside it.
WORK_BAUDRATE = min(BAUDRATE_INDEX)

#: Speeds a marginal pulse may be drawn at. The adapter has to transmit at
#: them, which :meth:`RawBus.transmits_at` checks before one is used.
PULSE_BAUDRATES = (
    1000000,
    921600,
    768000,
    500000,
    460800,
    250000,
    230400,
    128000,
    115200,
)

#: Low bits one host byte can draw: its start bit alone, up to the start bit
#: and all eight data bits.
MIN_LOW_BITS = 1
MAX_LOW_BITS = 9

#: Pulse widths tried, as a fraction of the servo's bit time. The servos
#: measured changed their mind around 0.6.
MIN_PULSE_FRACTION = 0.3
MAX_PULSE_FRACTION = 0.9

#: Fraction of the bit time the search starts from: the middle of the bit,
#: where a receiver that samples once would look.
START_PULSE_FRACTION = 0.5

#: Pulses closer together than this, in seconds, count as the same width.
PULSE_WIDTH_RESOLUTION = 0.2e-6

#: Block read to count the servos at an id, from ``present_position`` up to
#: and including ``present_current``. Position, load, voltage, temperature
#: and current of two servos are not all equal, so their answers collide.
CENSUS_FIRST = "present_position"
CENSUS_LAST = "present_current"

#: Reads per id for a thorough count. A lone servo answers every one of them.
CENSUS_READS = 20

#: Broken answers after which a quick count calls an id shared. Three servos
#: at one id gave 0 or 1 intact answer in 20.
SHARED_BROKEN_READS = 3

#: Intact answers after which a quick count calls an id a single servo.
SINGLE_INTACT_READS = 6

#: Reads that decide an id is empty. Servos sharing an id may answer with
#: garbage but never with silence.
EMPTY_READS = 3

#: Share of the answers that must be intact to call an id a single servo.
SINGLE_VALID_RATIO = 0.9

#: Times a write nobody can confirm is repeated.
BLIND_WRITE_REPEATS = 3

#: Marginal id changes tried before giving up, whatever the number of ids.
MIN_MAX_ATTEMPTS = 200

#: Marginal id changes allowed per id set aside. Telling n servos apart takes
#: about 1.5 n of them when each servo follows a pulse half of the time.
ATTEMPTS_PER_ID = 20

#: Free ids kept ready when the number of servos was not given.
DEFAULT_POOL_SIZE = 32

#: Marginal id changes tried on every id that looks like a single servo, when
#: the number of servos is not known, to catch servos whose answers agree byte
#: for byte. Two such servos part on half of the tries at best, so six tries
#: miss them about once in 64.
DOUBT_ATTEMPTS = 6

#: Seconds to wait for a status packet. Covers the 16 ms latency timer of an
#: FTDI adapter.
REPLY_TIMEOUT = 0.03

#: Seconds a transmission may block before the adapter counts as stalled.
WRITE_TIMEOUT = 0.5

#: Bytes sent one at a time to find out whether the adapter transmits at a
#: speed. A CH343 on the cdc_acm driver took the first two writes at 576000
#: baud without complaint and never sent them; the third one timed out.
STALL_PROBE_WRITES = 4

#: Byte the probe sends: the shortest low pulse a speed can draw, one host
#: bit, too short for a servo to take as a start bit.
STALL_PROBE_BYTE = 0xFF

#: Seconds a servo is given to store an EEPROM register.
EEPROM_SETTLE = 0.05

#: Seconds between the marginal pulse and the rest of the packet.
PULSE_SETTLE = 0.003

#: Bytes in a status packet around its parameters: header, id, length,
#: error and checksum.
STATUS_OVERHEAD = 6

EMPTY = "empty"
SINGLE = "single"
SHARED = "shared"

#: One way of drawing a low pulse.
#:
#: Attributes
#: ----------
#: width : float
#:     Pulse width in seconds.
#: host_baudrate : int
#:     Speed the host byte is sent at.
#: low_bits : int
#:     Host bits held low, the start bit included.
Pulse = namedtuple("Pulse", ["width", "host_baudrate", "low_bits"])

#: What :func:`census` found at one id.
#:
#: Attributes
#: ----------
#: state : str
#:     :data:`EMPTY`, :data:`SINGLE` or :data:`SHARED`.
#: answered : int
#:     Reads that drew any bytes at all.
#: valid : int
#:     Reads that drew an intact status packet.
Occupancy = namedtuple("Occupancy", ["state", "answered", "valid"])


class SeparationError(FeetechError):
    """The servos could not be given ids of their own."""


class AdapterStallError(FeetechError):
    """The adapter accepted a speed but did not transmit at it."""


def build_packet(servo_id, instruction, params=()):
    """Assemble an instruction packet.

    Parameters
    ----------
    servo_id : int
        Target id.
    instruction : int
        One of the ``INST_*`` constants.
    params : sequence of int, optional
        Instruction parameters.

    Returns
    -------
    bytes
        The bytes to put on the wire.
    """
    body = [servo_id & 0xFF, len(params) + 2, instruction] + list(params)
    return bytes([0xFF, 0xFF] + body + [checksum(body)])


def parse_status(raw, servo_id):
    """Pick the parameters out of an intact status packet.

    Parameters
    ----------
    raw : bytes
        Everything that came back after an instruction.
    servo_id : int
        Id the packet has to come from.

    Returns
    -------
    bytes or None
        The parameter bytes, or ``None`` when ``raw`` holds no status packet
        of ``servo_id`` with a matching checksum.
    """
    start = raw.find(bytes([0xFF, 0xFF, servo_id]))
    if start < 0 or len(raw) < start + STATUS_OVERHEAD:
        return None
    length = raw[start + 3]
    end = start + 4 + length
    if length < 2 or len(raw) < end:
        return None
    if checksum(raw[start + 2:end - 1]) != raw[end - 1]:
        return None
    return bytes(raw[start + 5:end - 1])


def pulse_candidates(servo_baudrate, host_baudrates=PULSE_BAUDRATES):
    """List the low pulses a host can draw around a servo's sampling point.

    A host byte whose low order ``n - 1`` bits are zero holds the line low
    for ``n`` host bit times: its start bit and those zeros.

    Parameters
    ----------
    servo_baudrate : int
        Speed the servos listen at.
    host_baudrates : sequence of int, optional
        Speeds the host may send the pulse at.

    Returns
    -------
    list of list of Pulse
        One entry per distinct width, shortest first. Each entry lists the
        ways of drawing that width, so that another speed can stand in when
        the adapter does not transmit at one.
    """
    bit_time = 1.0 / servo_baudrate
    pulses = []
    for host_baudrate in host_baudrates:
        for low_bits in range(MIN_LOW_BITS, MAX_LOW_BITS + 1):
            width = low_bits / host_baudrate
            if MIN_PULSE_FRACTION * bit_time <= width <= MAX_PULSE_FRACTION * bit_time:
                pulses.append(Pulse(width, host_baudrate, low_bits))
    pulses.sort()
    groups = []
    for pulse in pulses:
        if groups and pulse.width - groups[-1][0].width < PULSE_WIDTH_RESOLUTION:
            groups[-1].append(pulse)
        else:
            groups.append([pulse])
    return groups


def pulse_byte(low_bits):
    """Return the host byte that holds the line low for ``low_bits`` bits.

    Parameters
    ----------
    low_bits : int
        Bits held low, the start bit included.

    Returns
    -------
    int
        The byte to send.
    """
    return (0xFF << (low_bits - 1)) & 0xFF


class RawBus:
    """A serial port that talks to servos whose answers may collide.

    :class:`~feetech_cli.protocol.PacketHandler` treats a broken answer as an
    error. Here a broken answer is the measurement: it is how several servos
    at one id show themselves.

    Parameters
    ----------
    device : str
        Serial device path.
    baudrate : int
        Initial bus speed.
    """

    def __init__(self, device, baudrate):
        self.port = serial.Serial(
            device,
            baudrate,
            timeout=REPLY_TIMEOUT,
            write_timeout=WRITE_TIMEOUT,
            exclusive=True,
        )
        self.baudrate = baudrate

    def close(self):
        """Close the serial port."""
        self.port.close()

    def set_baudrate(self, baudrate):
        """Change the speed the host talks at.

        Parameters
        ----------
        baudrate : int
            New speed.
        """
        if baudrate != self.baudrate:
            self.port.baudrate = baudrate
            self.baudrate = baudrate

    def _transmit(self, data):
        """Send bytes and wait until they have left the adapter.

        Parameters
        ----------
        data : bytes
            Bytes to send.

        Raises
        ------
        AdapterStallError
            If the adapter did not take the bytes.
        """
        try:
            self.port.write(data)
            self.port.flush()
        except serial.SerialTimeoutException as error:
            self.port.reset_output_buffer()
            raise AdapterStallError(
                f"the adapter does not transmit at {self.baudrate} baud"
            ) from error

    def transmits_at(self, baudrate):
        """Find out whether the adapter really sends at a speed.

        An adapter can accept a speed it cannot produce and then hold on to
        what it is given. A single byte does not show that, so a pulse drawn
        at such a speed would silently never reach the bus.

        Parameters
        ----------
        baudrate : int
            Speed to try. The bus returns to its present speed afterwards.

        Returns
        -------
        bool
            ``False`` when the adapter rejected the speed or stopped taking
            bytes at it.
        """
        present = self.baudrate
        try:
            self.set_baudrate(baudrate)
            for _ in range(STALL_PROBE_WRITES):
                self._transmit(bytes([STALL_PROBE_BYTE]))
        except (AdapterStallError, serial.SerialException, ValueError, OSError):
            return False
        finally:
            self.port.baudrate = present
            self.baudrate = present
            time.sleep(PULSE_SETTLE)
            self.port.reset_input_buffer()
        return True

    def exchange(self, packet, reply_size):
        """Send a packet and return whatever comes back.

        Parameters
        ----------
        packet : bytes
            Instruction packet.
        reply_size : int
            Bytes an intact answer has.

        Returns
        -------
        bytes
            The bytes received, without the adapter's echo of ``packet``.
            Empty when the bus stayed silent.
        """
        self.port.reset_input_buffer()
        self._transmit(packet)
        raw = self.port.read(reply_size)
        if raw and raw[:len(packet)] == packet[:len(raw)]:
            # A half duplex adapter that echoes what it sends: the answer
            # comes after the echo.
            raw += self.port.read(len(packet))
            raw = raw[len(packet):]
        return raw

    def read_params(self, servo_id, address, size):
        """Read registers and say whether the answer was intact.

        Parameters
        ----------
        servo_id : int
            Id to read from.
        address : int
            First register address.
        size : int
            Bytes to read.

        Returns
        -------
        tuple of (bool, bytes or None)
            Whether anything answered, and the register contents when the
            answer was an intact status packet of the right size.
        """
        packet = build_packet(servo_id, INST_READ, [address, size])
        raw = self.exchange(packet, STATUS_OVERHEAD + size)
        params = parse_status(raw, servo_id)
        if params is not None and len(params) != size:
            params = None
        return len(raw) > 0, params

    def anything_answers(self, servo_id, tries=EMPTY_READS):
        """Ping an id and report whether the bus made any sound.

        Parameters
        ----------
        servo_id : int
            Id to ping.
        tries : int, optional
            Pings sent.

        Returns
        -------
        bool
            ``True`` when at least one ping drew bytes, intact or not.
        """
        packet = build_packet(servo_id, INST_PING)
        for _ in range(tries):
            if self.exchange(packet, STATUS_OVERHEAD):
                return True
        return False

    def blind_write(self, servo_id, address, data, settle=0.0):
        """Write registers on every servo at an id, without reading an answer.

        Parameters
        ----------
        servo_id : int
            Id to write to.
        address : int
            First register address.
        data : sequence of int
            Bytes to write.
        settle : float, optional
            Seconds to wait after each write.
        """
        packet = build_packet(servo_id, INST_WRITE, [address] + list(data))
        for _ in range(BLIND_WRITE_REPEATS):
            self.exchange(packet, STATUS_OVERHEAD)
            if settle:
                time.sleep(settle)

    def pulse_write(self, servo_id, address, data, pulse):
        """Write registers with a packet only some servos will accept.

        The first header byte goes out as ``pulse``, the rest of the packet
        as ordinary bytes at the speed the bus was set to.

        Parameters
        ----------
        servo_id : int
            Id to write to.
        address : int
            First register address.
        data : sequence of int
            Bytes to write.
        pulse : Pulse
            How to draw the first header byte.

        Raises
        ------
        AdapterStallError
            If the adapter stopped taking bytes. A speed the adapter cannot
            produce does not necessarily show here; check it with
            :meth:`transmits_at` first.
        """
        packet = build_packet(servo_id, INST_WRITE, [address] + list(data))
        servo_baudrate = self.baudrate
        self.set_baudrate(pulse.host_baudrate)
        try:
            self._transmit(bytes([pulse_byte(pulse.low_bits)]))
            time.sleep(PULSE_SETTLE)
        finally:
            self.set_baudrate(servo_baudrate)
        self._transmit(packet[1:])
        time.sleep(EEPROM_SETTLE)
        self.port.reset_input_buffer()


def _register(name):
    """Return the address of a servo register.

    Parameters
    ----------
    name : str
        Register name in :data:`~feetech_cli.registers.CONTROL_TABLE`.

    Returns
    -------
    int
        The register address.
    """
    return CONTROL_TABLE[name].address


def census(bus, servo_id, thorough=False):
    """Count the servos at an id as none, one or several.

    One servo answers every read intact. Several answer at once, and unless
    every byte they send agrees the result is a broken packet.

    Parameters
    ----------
    bus : RawBus
        Bus set to the speed the servos listen at.
    servo_id : int
        Id to look at.
    thorough : bool, optional
        Read :data:`CENSUS_READS` times and call the id a single servo only
        when nearly all answers are intact. Otherwise stop as soon as
        :data:`SHARED_BROKEN_READS` broken or :data:`SINGLE_INTACT_READS`
        intact answers have settled it.

    Returns
    -------
    Occupancy
        What answered.
    """
    first = CONTROL_TABLE[CENSUS_FIRST].address
    last = CONTROL_TABLE[CENSUS_LAST]
    size = last.address + last.size - first
    answered = 0
    valid = 0
    for index in range(CENSUS_READS):
        heard, params = bus.read_params(servo_id, first, size)
        if heard:
            answered += 1
        if params is not None:
            valid += 1
        reads = index + 1
        if reads == EMPTY_READS and answered == 0:
            return Occupancy(EMPTY, 0, 0)
        if thorough:
            continue
        if reads - valid >= SHARED_BROKEN_READS:
            return Occupancy(SHARED, answered, valid)
        if valid >= SINGLE_INTACT_READS:
            return Occupancy(SINGLE, answered, valid)
    if valid >= SINGLE_VALID_RATIO * CENSUS_READS:
        return Occupancy(SINGLE, answered, valid)
    return Occupancy(SHARED, answered, valid)


def detect_baudrate(bus, servo_id, baudrates=SCAN_BAUDRATES):
    """Find the speed at which anything answers to an id.

    Servos sharing an id answer a ping with a collision as often as with a
    packet, so any bytes at all count.

    Parameters
    ----------
    bus : RawBus
        Bus to probe. Left at the speed found.
    servo_id : int
        Id to ping.
    baudrates : sequence of int, optional
        Speeds to try.

    Returns
    -------
    int
        The speed.

    Raises
    ------
    SeparationError
        If nothing answered at any speed.
    """
    for baudrate in baudrates:
        bus.set_baudrate(baudrate)
        if bus.anything_answers(servo_id):
            return baudrate
    raise SeparationError(
        "nothing answered to id {} at any of {}".format(
            servo_id, ", ".join(str(baudrate) for baudrate in baudrates)
        )
    )


def free_ids(bus, shared_id, wanted, candidates):
    """Pick ids no device answers to.

    Parameters
    ----------
    bus : RawBus
        Bus set to the speed the servos listen at.
    shared_id : int
        Id the servos share now. Always part of the result.
    wanted : int
        Ids needed, ``shared_id`` included.
    candidates : iterable of int
        Ids to consider, in order of preference.

    Returns
    -------
    list of int
        ``shared_id`` and the first silent candidates.

    Raises
    ------
    SeparationError
        If the candidates ran out first.
    """
    chosen = [shared_id]
    for candidate in candidates:
        if len(chosen) == wanted:
            break
        if candidate == shared_id:
            continue
        if not bus.anything_answers(candidate):
            chosen.append(candidate)
    if len(chosen) < wanted:
        raise SeparationError(
            f"only {len(chosen)} of the {wanted} ids needed are free"
        )
    return sorted(chosen)


def change_bus_speed(bus, servo_ids, baudrate, everyone=False):
    """Move every servo at the given ids, and the host, to another speed.

    Parameters
    ----------
    bus : RawBus
        Bus set to the speed the servos listen at now.
    servo_ids : sequence of int
        Ids to move. Ids nobody holds cost a few unanswered writes.
    baudrate : int
        Speed to move to.
    everyone : bool, optional
        Send the change as a broadcast, which costs the same for one servo
        as for many, and do not check afterwards who stayed behind. It
        reaches every device listening at the present speed, so it is only
        for the way back from :data:`WORK_BAUDRATE`, where the servos being
        told apart are the ones that were brought there. The caller has to
        count the servos at the new speed.

    Raises
    ------
    SeparationError
        If a servo still answers at the old speed afterwards.
    """
    old_baudrate = bus.baudrate
    if baudrate == old_baudrate:
        return
    left_behind = []
    if everyone:
        bus.blind_write(BROADCAST_ID, _register("lock"), [EEPROM_UNLOCKED])
        bus.blind_write(
            BROADCAST_ID, _register("baud_rate"), [BAUDRATE_INDEX[baudrate]],
            settle=EEPROM_SETTLE,
        )
    else:
        for servo_id in servo_ids:
            bus.blind_write(servo_id, _register("lock"), [EEPROM_UNLOCKED])
            bus.blind_write(
                servo_id, _register("baud_rate"), [BAUDRATE_INDEX[baudrate]],
                settle=EEPROM_SETTLE,
            )
        left_behind = [servo_id for servo_id in servo_ids if bus.anything_answers(servo_id)]
    bus.set_baudrate(baudrate)
    for servo_id in servo_ids:
        bus.blind_write(servo_id, _register("lock"), [EEPROM_LOCKED])
    if left_behind:
        raise SeparationError(
            "id {} still answers at {} baud after being told to switch to {}".format(
                ", ".join(str(servo_id) for servo_id in left_behind), old_baudrate, baudrate
            )
        )


def usable_pulses(bus):
    """List the pulses the adapter can really draw for the present speed.

    Parameters
    ----------
    bus : RawBus
        Bus set to the speed the servos listen at.

    Returns
    -------
    list of Pulse
        One pulse per distinct width, shortest first.

    Raises
    ------
    SeparationError
        If the adapter transmits at none of the pulse speeds.
    """
    transmits = {}
    pulses = []
    for alternatives in pulse_candidates(bus.baudrate):
        for pulse in alternatives:
            if pulse.host_baudrate not in transmits:
                transmits[pulse.host_baudrate] = bus.transmits_at(pulse.host_baudrate)
            if transmits[pulse.host_baudrate]:
                pulses.append(pulse)
                break
    if not pulses:
        raise SeparationError(
            "the adapter transmits at none of the speeds a pulse could be drawn at: "
            + ", ".join(str(baudrate) for baudrate in sorted(transmits))
        )
    return pulses


def split_shared_ids(bus, pool, shared_id, count=None, max_attempts=None, report=None):
    """Repeat marginal id changes until every id in the pool holds one servo.

    Each round takes an id held by several servos and a free one, sends the
    change with a marginal pulse, and counts again. Nobody moving means the
    pulse was too short for every servo, so the next one is longer; everybody
    moving means it was too long, so the next one is shorter. A round that
    moves all of them is not lost: the group is merely at another id.

    Servos whose answers agree byte for byte look like one servo. When
    ``count`` says servos are missing, or is not given, the ids that look
    single are put through the same marginal change. Two ids answering
    afterwards proves there were several; a lone servo that followed the
    pulse is sent back.

    Parameters
    ----------
    bus : RawBus
        Bus set to the speed the servos listen at, their EEPROM unlocked.
    pool : sequence of int
        Ids the servos may end up at, the shared one included. All others
        must be free.
    shared_id : int
        Id the servos share at the start.
    count : int or None, optional
        Number of servos, when known.
    max_attempts : int or None, optional
        Rounds before giving up. Defaults to :data:`ATTEMPTS_PER_ID` per id
        in the pool, and at least :data:`MIN_MAX_ATTEMPTS`.
    report : callable or None, optional
        Called with a line of text whenever the occupancy changes.

    Returns
    -------
    dict of int to Occupancy
        Final state of every id in ``pool``.

    Raises
    ------
    SeparationError
        If the rounds ran out, the pool has no free id left, or the adapter
        could not draw any of the pulses.
    AdapterStallError
        If the adapter stopped transmitting part way.
    """
    if report is None:
        report = _silent
    if max_attempts is None:
        max_attempts = max(MIN_MAX_ATTEMPTS, ATTEMPTS_PER_ID * len(pool))
    pulses = usable_pulses(bus)
    start_width = START_PULSE_FRACTION / bus.baudrate
    index = min(
        range(len(pulses)), key=lambda position: abs(pulses[position].width - start_width)
    )
    state = {servo_id: Occupancy(EMPTY, 0, 0) for servo_id in pool}
    state[shared_id] = census(bus, shared_id)
    doubts = {}
    for attempt in range(1, max_attempts + 1):
        shared = [servo_id for servo_id in pool if state[servo_id].state == SHARED]
        singles = [servo_id for servo_id in pool if state[servo_id].state == SINGLE]
        empty = [servo_id for servo_id in pool if state[servo_id].state == EMPTY]
        doubting = not shared
        if shared:
            source = shared[0]
        else:
            if count is None:
                suspects = [
                    servo_id for servo_id in singles
                    if doubts.get(servo_id, 0) < DOUBT_ATTEMPTS
                ]
            elif len(singles) < count:
                suspects = singles
            else:
                suspects = []
            if not suspects:
                report(f"done after {attempt - 1} rounds")
                return state
            source = min(suspects, key=lambda servo_id: doubts.get(servo_id, 0))
            doubts[source] = doubts.get(source, 0) + 1
        if not empty:
            if doubting:
                raise SeparationError(
                    f"all {len(pool)} ids set aside are in use, so none is left to check "
                    "whether an id hides a second servo; pass the number of servos"
                )
            raise SeparationError(
                f"id {source} is still shared but no free id is left; more servos "
                f"share it than the {len(pool)} ids set aside"
            )
        target = empty[0]
        pulse = pulses[index]
        bus.pulse_write(source, _register("id"), [target], pulse)
        state[target] = census(bus, target)
        if state[target].state == EMPTY:
            index = min(index + 1, len(pulses) - 1)
            continue
        state[source] = census(bus, source)
        microseconds = pulse.width * 1e6
        if state[source].state == EMPTY:
            index = max(index - 1, 0)
            if doubting:
                # One servo, and it followed the pulse. Send it back.
                bus.blind_write(target, _register("id"), [source], settle=EEPROM_SETTLE)
                state[target] = census(bus, target)
                state[source] = census(bus, source)
                if state[target].state != EMPTY or state[source].state == EMPTY:
                    raise SeparationError(
                        f"a servo moved from id {source} to {target} for a check did not "
                        f"return: {describe(state)}"
                    )
                continue
        elif doubting:
            doubts[source] = 0
            doubts[target] = 0
            report(f"id {source} held servos whose answers agreed; they are apart now")
        report(
            f"round {attempt}: {microseconds:.1f} us pulse, id {source} -> {target}: "
            f"{describe(state)}"
        )
    expected = "" if count is None else f"; {count} servos were expected"
    raise SeparationError(
        f"ids still not sorted out after {max_attempts} rounds: {describe(state)}{expected}"
    )


def describe(state):
    """Summarise an occupancy table in one line.

    Parameters
    ----------
    state : dict of int to Occupancy
        Occupancy of each id.

    Returns
    -------
    str
        For example ``"2 single (2, 3), shared: 1"``; empty ids are left out.
    """
    shared = [servo_id for servo_id in sorted(state) if state[servo_id].state == SHARED]
    singles = [servo_id for servo_id in sorted(state) if state[servo_id].state == SINGLE]
    if not shared and not singles:
        return "nothing answers"
    parts = []
    if singles:
        parts.append(f"{len(singles)} single ({_id_list(singles)})")
    if shared:
        parts.append(f"shared: {_id_list(shared)}")
    return ", ".join(parts)


def _id_list(servo_ids):
    """Format ids as a comma separated list.

    Parameters
    ----------
    servo_ids : iterable of int
        Ids to list.

    Returns
    -------
    str
        For example ``"1, 2, 3"``.
    """
    return ", ".join(str(servo_id) for servo_id in servo_ids)


def separate_ids(
    bus,
    shared_id,
    count=None,
    candidates=None,
    max_attempts=None,
    report=None,
):
    """Give every servo that answers to ``shared_id`` an id of its own.

    The servos are moved to :data:`WORK_BAUDRATE`, told apart there, and put
    back at the speed they started at, also when the attempt fails. Their
    torque is switched off first, as for any id change: a servo holding a
    position can reject EEPROM writes.

    Parameters
    ----------
    bus : RawBus
        Bus set to the speed the servos listen at now.
    shared_id : int
        Id several servos answer to.
    count : int or None, optional
        Number of servos sharing the id, when known. The work goes on until
        that many ids hold one servo. Without it, every id that looks single
        is tested :data:`DOUBT_ATTEMPTS` times for a second servo whose
        answers agree with the first, which is likely but not certain to
        find one.
    candidates : iterable of int or None, optional
        Ids to hand out, in order of preference. Defaults to 1 upwards.
    max_attempts : int or None, optional
        Marginal id changes tried before giving up, see
        :func:`split_shared_ids`.
    report : callable or None, optional
        Called with a line of text as the work progresses.

    Returns
    -------
    list of int
        The ids now held by one servo each.

    Raises
    ------
    SeparationError
        If the servos could not be told apart, or the result does not match
        ``count``.
    """
    if report is None:
        report = _silent
    if candidates is None:
        candidates = range(1, 254)
    wanted = DEFAULT_POOL_SIZE if count is None else count
    original_baudrate = bus.baudrate
    # At the work speed a broadcast reaches only the servos brought there,
    # unless the bus already runs at that speed and nobody is moved at all.
    everyone = original_baudrate != WORK_BAUDRATE
    if census(bus, shared_id, thorough=True).state == EMPTY:
        raise SeparationError(f"nothing answers to id {shared_id}")
    pool = free_ids(bus, shared_id, wanted, candidates)
    report(f"ids set aside: {_id_list(pool)}")

    bus.blind_write(shared_id, _register("torque_enable"), [0])
    # Until the outcome is known a servo may be at any id of the pool.
    occupied = pool
    try:
        change_bus_speed(bus, [shared_id], WORK_BAUDRATE)
        bus.blind_write(shared_id, _register("lock"), [EEPROM_UNLOCKED])
        state = split_shared_ids(
            bus, pool, shared_id, count=count, max_attempts=max_attempts, report=report
        )
        occupied = [servo_id for servo_id in pool if state[servo_id].state != EMPTY]
    finally:
        for servo_id in occupied:
            bus.blind_write(servo_id, _register("lock"), [EEPROM_LOCKED])
        change_bus_speed(bus, occupied, original_baudrate, everyone=everyone)

    final = {servo_id: census(bus, servo_id, thorough=True) for servo_id in pool}
    singles = [servo_id for servo_id in pool if final[servo_id].state == SINGLE]
    if any(occupancy.state == SHARED for occupancy in final.values()):
        raise SeparationError(
            f"back at {original_baudrate} baud the ids do not check out: {describe(final)}"
        )
    if count is None and len(singles) == 1:
        raise SeparationError(
            f"only one servo answers to id {shared_id}; there is nothing to separate"
        )
    if count is not None and len(singles) != count:
        raise SeparationError(
            f"expected {count} servos but {len(singles)} ids hold one: {describe(final)}"
        )
    if singles != [servo_id for servo_id in pool if state[servo_id].state == SINGLE]:
        raise SeparationError(
            f"the ids changed while the bus speed was restored: {describe(final)}"
        )
    return singles


def _silent(line):
    """Discard a progress line.

    Parameters
    ----------
    line : str
        Text that would have been reported.
    """
