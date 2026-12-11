"""Control table of the FEETECH STS/SMS serial bus servos.

Register addresses follow the STS/SMS memory table used by the STS3215 and
its siblings. The baud rate index table is the one implemented by FEETECH's
own tooling; note that some third party tables (notably LeRobot's) list
indices 5-7 as 57600/38400/19200 instead, which does not match the servos.

Sources
-------
- https://github.com/commanderfun/STS3215/blob/main/REGISTER_REFERENCE.md
- https://github.com/hello-robot/stretch4_body/blob/master/stretch4_body/core/feetech/feetech_SM_servo.py
- https://github.com/AkariGroup/feetech_setup/blob/main/set_baudrate.py
- https://github.com/huggingface/lerobot/blob/main/src/lerobot/motors/feetech/tables.py
"""

from collections import namedtuple

#: One entry of the control table.
#:
#: Attributes
#: ----------
#: address : int
#:     Register address on the servo.
#: size : int
#:     Register width in bytes.
#: area : str
#:     ``"eeprom"`` for persistent registers, ``"sram"`` for volatile ones.
#: writable : bool
#:     Whether the register accepts writes.
#: sign_bit : int or None
#:     Index of the sign bit for sign-magnitude encoded registers.
#: twos_complement : bool
#:     Whether the value is a two's complement signed integer. FEETECH servos
#:     use sign-magnitude, but devices that share the bus may not.
Register = namedtuple(
    "Register",
    ["address", "size", "area", "writable", "sign_bit", "twos_complement"],
    defaults=(False,),
)


def _eeprom(address, size, writable=True, sign_bit=None):
    """Build an EEPROM register entry.

    Parameters
    ----------
    address : int
        Register address.
    size : int
        Register width in bytes.
    writable : bool, optional
        Whether the register accepts writes.
    sign_bit : int or None, optional
        Sign bit index for sign-magnitude registers.

    Returns
    -------
    Register
        The register entry.
    """
    return Register(address, size, "eeprom", writable, sign_bit)


def _sram(address, size, writable=True, sign_bit=None):
    """Build an SRAM register entry.

    Parameters
    ----------
    address : int
        Register address.
    size : int
        Register width in bytes.
    writable : bool, optional
        Whether the register accepts writes.
    sign_bit : int or None, optional
        Sign bit index for sign-magnitude registers.

    Returns
    -------
    Register
        The register entry.
    """
    return Register(address, size, "sram", writable, sign_bit)


CONTROL_TABLE = {
    # --- EEPROM -----------------------------------------------------------
    "firmware_major": _eeprom(0, 1, writable=False),
    "firmware_minor": _eeprom(1, 1, writable=False),
    "model_number": _eeprom(3, 2, writable=False),
    "id": _eeprom(5, 1),
    "baud_rate": _eeprom(6, 1),
    "return_delay": _eeprom(7, 1),
    "response_status_level": _eeprom(8, 1),
    "min_position_limit": _eeprom(9, 2),
    "max_position_limit": _eeprom(11, 2),
    "max_temperature_limit": _eeprom(13, 1),
    "max_voltage_limit": _eeprom(14, 1),
    "min_voltage_limit": _eeprom(15, 1),
    "max_torque_limit": _eeprom(16, 2),
    "phase": _eeprom(18, 1),
    "unloading_condition": _eeprom(19, 1),
    "led_alarm_condition": _eeprom(20, 1),
    "p_coefficient": _eeprom(21, 1),
    "d_coefficient": _eeprom(22, 1),
    "i_coefficient": _eeprom(23, 1),
    "minimum_startup_force": _eeprom(24, 2),
    "cw_dead_zone": _eeprom(26, 1),
    "ccw_dead_zone": _eeprom(27, 1),
    "protection_current": _eeprom(28, 2),
    "angular_resolution": _eeprom(30, 1),
    "homing_offset": _eeprom(31, 2, sign_bit=11),
    "operating_mode": _eeprom(33, 1),
    "protective_torque": _eeprom(34, 1),
    "protection_time": _eeprom(35, 1),
    "overload_torque": _eeprom(36, 1),
    "velocity_p_coefficient": _eeprom(37, 1),
    "over_current_protection_time": _eeprom(38, 1),
    "velocity_i_coefficient": _eeprom(39, 1),
    # --- SRAM -------------------------------------------------------------
    "torque_enable": _sram(40, 1),
    "acceleration": _sram(41, 1),
    "goal_position": _sram(42, 2, sign_bit=15),
    "goal_time": _sram(44, 2),
    "goal_velocity": _sram(46, 2, sign_bit=15),
    "torque_limit": _sram(48, 2),
    "lock": _sram(55, 1),
    "present_position": _sram(56, 2, writable=False, sign_bit=15),
    "present_velocity": _sram(58, 2, writable=False, sign_bit=15),
    "present_load": _sram(60, 2, writable=False, sign_bit=10),
    "present_voltage": _sram(62, 1, writable=False),
    "present_temperature": _sram(63, 1, writable=False),
    "async_write_flag": _sram(64, 1, writable=False),
    "status": _sram(65, 1, writable=False),
    "moving": _sram(66, 1, writable=False),
    # Bit 15 carries the sign, as in FEETECH's SMS_STS::ReadCurrent:
    # https://github.com/adityakamath/SCServo_Linux/blob/main/src/SMS_STS.cpp
    "present_current": _sram(69, 2, writable=False, sign_bit=15),
}

#: ``model_number`` values of the HLS series. Their control table differs from
#: the STS one at a few addresses.
#:
#: - 4618: seen on an HLS3960M and an HLS3950M.
#: - 5130: seen on an HLS3915. ORCA hand's driver maps it to the HLS3915 and
#:   drives it through the HLS table:
#:   https://github.com/orcahand/orca_core/blob/6114f2ad/orca_core/hardware/feetech_client.py
HLS_MODEL_NUMBERS = frozenset({4618, 5130})

#: ``model_number`` values that have been run against a real servo, and the
#: servo they were read from. Any other model is still read, through the STS
#: table, but the tool says it has not been checked: a servo of another series
#: answers with values that look plausible and mean something else, as the
#: HLS3915 did before 5130 was added to :data:`HLS_MODEL_NUMBERS`.
#:
#: To add a model, see "Supported servos" in the README.
VERIFIED_MODELS = {
    777: "STS3215",
    4618: "HLS3950M / HLS3960M",
    5130: "HLS3915",
}

#: Control table of the HLS series: the STS table with the addresses whose
#: meaning differs replaced.
#:
#: - 7 is a secondary id, not a return delay.
#: - 31 ``homing_offset`` carries its sign in bit 15, not bit 11.
#: - 44 is the goal current (6.5 mA per count, sign in bit 15), not a goal
#:   time. Outside the constant current mode it caps the motor current, so a
#:   0 written there leaves the servo unable to drive. In PWM mode (3) it is
#:   the PWM duty instead.
#:
#: - 24 ``minimum_startup_force`` is one byte, and 25 is the integral limit
#:   of the position loop. Written as two bytes, the startup force would
#:   overwrite the integral limit. On an HLS3950M (firmware 3.43) a value
#:   written to 25, like one written to the position-loop I gain at 23, read
#:   back but was 0 again after a power cycle, and a position-loop I gain
#:   written to 52 changed nothing in position mode.
#: - 46 ``goal_velocity`` of 0 means stop, not maximum speed: a servo in
#:   position mode with 0 there does not drive towards its goal. Changing
#:   ``operating_mode`` sets it to 0 (seen on an HLS3950M, firmware 3.43).
#:
#: The layout 41 acceleration, 42 goal position, 44 goal current, 46 goal
#: speed is the one FEETECH's ``HLSCL::SyncWritePosEx`` writes.
#:
#: Sources
#: -------
#: - https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-hls/
#: - https://github.com/adityakamath/SCServo_Linux/blob/main/include/scservo/HLSCL.h
HLS_CONTROL_TABLE = {
    name: register
    for name, register in CONTROL_TABLE.items()
    if name not in ("return_delay", "goal_time", "homing_offset")
}
HLS_CONTROL_TABLE.update({
    "secondary_id": _eeprom(7, 1),
    "homing_offset": _eeprom(31, 2, sign_bit=15),
    "goal_current": _sram(44, 2, sign_bit=15),
    "minimum_startup_force": _eeprom(24, 1),
    "integral_limit": _eeprom(25, 1),
})

#: ``operating_mode`` values of the HLS series.
HLS_OPERATING_MODES = {
    0: "position",
    1: "wheel",
    2: "current",
    3: "pwm",
}

def is_multi_turn(min_position_limit, max_position_limit):
    """Tell whether the position limits select multi-turn position control.

    On the STS and HLS series, both angle limits at 0 do not mean an empty
    range: they switch position mode to multi-turn absolute position control,
    where the goal is not bound to one turn.

    Parameters
    ----------
    min_position_limit : int or None
        ``min_position_limit`` register value.
    max_position_limit : int or None
        ``max_position_limit`` register value.

    Returns
    -------
    bool
        ``True`` when both limits are 0.

    Sources
    -------
    - https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/
    - https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-hls/
    """
    return min_position_limit == 0 and max_position_limit == 0


#: Register value 0-7 written to ``baud_rate`` and the bus speed it selects.
BAUDRATE_TABLE = {
    0: 1000000,
    1: 500000,
    2: 250000,
    3: 128000,
    4: 115200,
    5: 76800,
    6: 57600,
    7: 38400,
}

#: Inverse of :data:`BAUDRATE_TABLE`.
BAUDRATE_INDEX = {baud: index for index, baud in BAUDRATE_TABLE.items()}

#: Bus speeds tried when auto detecting, fastest and most common first.
SCAN_BAUDRATES = [1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400]

#: Value written to the ``lock`` register to allow EEPROM writes.
EEPROM_UNLOCKED = 0

#: Value written to the ``lock`` register to write protect the EEPROM.
EEPROM_LOCKED = 1

#: ``operating_mode`` values.
OPERATING_MODES = {
    0: "position",
    1: "wheel",
    2: "pwm",
    3: "step",
}

#: ``(milliamps per count, what is measured)`` of ``present_current``, by
#: ``model_number``. Only models whose scale is backed by a document are
#: listed; for any other model the count is shown without a conversion rather
#: than with a guessed one.
#:
#: Every model listed reports motor *phase* current, not supply current. At a
#: low PWM duty the phase current is far larger than what the power supply
#: delivers; see "Reading present_current" in the README.
#:
#: - 777 (STS3215): 6.5 mA of phase current. FEETECH's STS memory table says
#:   "Motor phase current feedback" at 69,
#:   https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-sts/
#:   The 2020 evaluation sheet only says "the servo working current,
#:   1 = 6.5mA", which reads as either,
#:   https://www.mantech.co.za/datasheets/products/sts3215-200620a-1.pdf
#:   Not yet checked against a supply's ammeter.
#: - 4618 (HLS series, seen on an HLS3950M and an HLS3960M): 6.5 mA of phase
#:   current, "Motor phase current feedback" at 69 in FEETECH's HLS memory
#:   table, https://ftservo.github.io/ftservo-wiki/en/reference/parameter/memory-hls/
#:   A third party transcript of the same table agrees,
#:   https://wiki.aifitlab.com/feetech-servo-motor-docs/feetech-hls-servo-memory-table-analysis
#: - 5130 (HLS3915): same HLS table and scale; ORCA hand's driver uses 6.5 mA
#:   per count for it (``HLS.CURRENT_SCALE_MA``),
#:   https://github.com/orcahand/orca_core/blob/6114f2ad/orca_core/hardware/feetech_client.py
CURRENT_MA_PER_COUNT = {
    777: (6.5, "phase"),
    4618: (6.5, "phase"),
    5130: (6.5, "phase"),
}

#: ``present_load`` count that means 100 % PWM duty (the unit is 0.1 %).
LOAD_FULL_SCALE = 1000

#: Encoder counts per full turn for the STS/SMS series.
RESOLUTION = 4096

#: Encoder count that corresponds to the middle of the travel range.
CENTER_POSITION = RESOLUTION // 2

#: Largest magnitude the sign-magnitude ``homing_offset`` register can hold.
#: The sign lives in bit 11, so 11 bits are left for the value.
MAX_HOMING_OFFSET = (1 << 11) - 1

#: Highest servo id scanned by default. FEETECH servos accept ids up to 253,
#: but a typical arm or hand uses only the first handful.
DEFAULT_MAX_ID = 16

#: Lowest servo id scanned by default. Id 0 is valid but unusual, and 254 is
#: the broadcast address.
DEFAULT_MIN_ID = 1

#: Registers shown by the ``info`` command, in display order.
INFO_REGISTERS = [
    "id",
    "model_number",
    "firmware_major",
    "firmware_minor",
    "baud_rate",
    "operating_mode",
    "response_status_level",
    "min_position_limit",
    "max_position_limit",
    "homing_offset",
    "max_torque_limit",
    "max_temperature_limit",
    "min_voltage_limit",
    "max_voltage_limit",
    "p_coefficient",
    "i_coefficient",
    "d_coefficient",
    "torque_enable",
    "acceleration",
    "goal_position",
    "goal_velocity",
    "torque_limit",
    "lock",
    "present_position",
    "present_velocity",
    "present_load",
    "present_voltage",
    "present_temperature",
    "present_current",
    "moving",
    "status",
]


def position_to_degree(position):
    """Convert an encoder count into degrees around the centre position.

    Parameters
    ----------
    position : int
        Encoder count.

    Returns
    -------
    float
        Angle in degrees, 0.0 at :data:`CENTER_POSITION`.
    """
    return (position - CENTER_POSITION) * 360.0 / RESOLUTION


def degree_to_position(degree):
    """Convert an angle in degrees into an encoder count.

    Parameters
    ----------
    degree : float
        Angle in degrees, 0.0 meaning :data:`CENTER_POSITION`.

    Returns
    -------
    int
        Encoder count.
    """
    return int(round(degree * RESOLUTION / 360.0)) + CENTER_POSITION


def format_baud(baud):
    """Render a bus speed in a compact human readable form.

    Parameters
    ----------
    baud : int
        Bus speed in bits per second.

    Returns
    -------
    str
        For example ``"1.00M"`` or ``"115k"``.
    """
    if baud >= 1000000:
        return f"{baud / 1000000:.2f}M"
    if baud >= 1000:
        return f"{baud / 1000:.0f}k"
    return str(baud)


def format_current(current, model, load=None):
    """Render a ``present_current`` reading, in mA when the scale is known.

    For a model that reports motor phase current, the current drawn from the
    power supply is also estimated as ``|phase current| * |PWM duty|``, the
    duty being ``present_load`` in 0.1 % steps. The estimate ignores driver
    losses and the servo's own idle draw, so it is a rough figure only.

    Parameters
    ----------
    current : int
        Signed ``present_current`` count.
    model : int or None
        ``model_number`` of the servo, ``None`` if it could not be read.
    load : int or None, optional
        Signed ``present_load`` count, needed for the supply estimate.

    Returns
    -------
    str
        For example ``"-147 (-956 mA)"``, ``"-506 (-3289 mA phase, ~987 mA
        supply est.)"`` for a model that reports motor phase current, or
        ``"-147 (mA scale unknown for model 1234)"`` when
        :data:`CURRENT_MA_PER_COUNT` has no entry.
    """
    entry = CURRENT_MA_PER_COUNT.get(model)
    if entry is None:
        return f"{current} (mA scale unknown for model {model})"
    scale, kind = entry
    milliamps = current * scale
    if kind != "phase":
        return f"{current} ({milliamps:.0f} mA)"
    if load is None:
        return f"{current} ({milliamps:.0f} mA phase)"
    supply = abs(milliamps) * abs(load) / LOAD_FULL_SCALE
    return f"{current} ({milliamps:.0f} mA phase, ~{supply:.0f} mA supply est.)"
