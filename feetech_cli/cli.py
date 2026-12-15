"""Command line interface for configuring FEETECH serial bus servos."""

import argparse
import sys
import time

import colorama
import serial
from colorama import Fore
from colorama import Style

from feetech_cli.controller import FeetechServoController
from feetech_cli.controller import list_candidate_ports
from feetech_cli.devices import HLS_SERVO
from feetech_cli.devices import SERVO
from feetech_cli.devices import DeviceFileError
from feetech_cli.devices import default_device_dir
from feetech_cli.devices import format_value
from feetech_cli.devices import load_profiles
from feetech_cli.devices import operating_modes
from feetech_cli.protocol import FeetechError
from feetech_cli.protocol import describe_error
from feetech_cli.registers import BAUDRATE_INDEX
from feetech_cli.registers import BAUDRATE_TABLE
from feetech_cli.registers import CENTER_POSITION
from feetech_cli.registers import DEFAULT_MAX_ID
from feetech_cli.registers import DEFAULT_MIN_ID
from feetech_cli.registers import HLS_OPERATING_MODES
from feetech_cli.registers import INFO_REGISTERS
from feetech_cli.registers import OPERATING_MODES
from feetech_cli.registers import SCAN_BAUDRATES
from feetech_cli.registers import VERIFIED_MODELS
from feetech_cli.registers import degree_to_position
from feetech_cli.registers import format_baud
from feetech_cli.registers import format_current
from feetech_cli.registers import position_to_degree
from feetech_cli.separate import RawBus
from feetech_cli.separate import detect_baudrate
from feetech_cli.separate import separate_ids
from feetech_cli.tui import ServoTui

#: Where the README explains which servos are supported and how to add one.
SUPPORTED_SERVOS_URL = "https://github.com/iory/feetech-cli#supported-servos"


def build_parser():
    """Build the argument parser.

    Returns
    -------
    argparse.ArgumentParser
        The configured parser.
    """
    parser = argparse.ArgumentParser(
        prog="feetech",
        description=(
            "Inspect and configure FEETECH STS/SMS/SCS serial bus servos. "
            "With no sub command an interactive status screen is shown."
        ),
    )
    parser.add_argument(
        "-p", "--port", default=None,
        help="serial device, e.g. /dev/ttyUSB0. Auto detected when omitted.",
    )
    parser.add_argument(
        "-b", "--baudrate", type=int, default=None,
        help=(
            "bus speed. Auto detected when omitted by probing {}.".format(
                ", ".join(str(rate) for rate in sorted(BAUDRATE_INDEX, reverse=True))
            )
        ),
    )
    parser.add_argument(
        "--min-id", type=int, default=DEFAULT_MIN_ID,
        help="lowest servo id probed when scanning the bus (default: %(default)s)",
    )
    parser.add_argument(
        "--max-id", type=int, default=DEFAULT_MAX_ID,
        help="highest servo id probed when scanning the bus (default: %(default)s)",
    )
    parser.add_argument(
        "--timeout", type=float, default=0.05,
        help="serial read timeout in seconds (default: %(default)s)",
    )
    parser.add_argument(
        "--scs", action="store_true",
        help="talk to the older big endian SCS series instead of STS/SMS",
    )
    parser.add_argument(
        "--device-file", action="append", default=[], metavar="PATH",
        help=(
            "JSON file (or directory of them) describing a non-servo device that "
            "may share the bus; repeatable. Also read from $FEETECH_CLI_DEVICES "
            "and ~/.config/feetech-cli/devices/*.json."
        ),
    )
    parser.add_argument(
        "--simulate", action="store_true",
        help=(
            "run against a simulated bus instead of hardware, to try the "
            "interface out. Nothing is sent to a real servo."
        ),
    )

    sub = parser.add_subparsers(dest="command")

    sub.add_parser("ports", help="list serial ports that could carry a servo bus")

    scan = sub.add_parser("scan", help="find the servos on the bus")
    scan.add_argument(
        "--all-baudrates", action="store_true",
        help="probe every supported bus speed, not just the connected one",
    )

    info = sub.add_parser("info", help="dump the control table of one servo")
    info.add_argument("id", type=int, nargs="?", help="servo id (default: the only one found)")
    info.add_argument("--all", action="store_true", help="show every register")

    set_id = sub.add_parser("set-id", help="change the id of a servo")
    set_id.add_argument("old_id", type=int, help="current servo id")
    set_id.add_argument("new_id", type=int, help="new servo id, 0-253")
    set_id.add_argument("-y", "--yes", action="store_true", help="do not ask for confirmation")

    separate = sub.add_parser(
        "separate-ids",
        help="give servos that share one id different ids without unplugging any",
    )
    separate.add_argument(
        "shared_id", type=int, nargs="?", default=DEFAULT_MIN_ID,
        help="id the servos share (default: %(default)s)",
    )
    separate.add_argument(
        "--count", type=int,
        help="how many servos share the id. Work goes on until that many ids hold one "
        "servo; without it up to 31 are told apart and the count is a best effort.",
    )
    separate.add_argument(
        "--ids", type=int, nargs="+", metavar="ID",
        help="ids to hand out, in order of preference (default: the lowest free ones)",
    )
    separate.add_argument(
        "--max-rounds", type=int,
        help="marginal id changes tried before giving up (default: 20 per id, at least 200)",
    )
    separate.add_argument("-y", "--yes", action="store_true", help="do not ask for confirmation")

    set_baud = sub.add_parser("set-baud", help="change the bus speed a servo uses")
    set_baud.add_argument("id", type=int, help="servo id")
    # Stored under a distinct name: a positional called "baudrate" would land
    # on the same namespace attribute as the global --baudrate option and
    # silently make the CLI open the port at the speed it is about to set.
    set_baud.add_argument(
        "new_baudrate", metavar="baudrate", type=int,
        help="new bus speed, one of {}".format(
            ", ".join(str(rate) for rate in sorted(BAUDRATE_INDEX))
        ),
    )
    set_baud.add_argument("-y", "--yes", action="store_true", help="do not ask for confirmation")

    watch = sub.add_parser(
        "watch", help="show registers of one device live (IMU, pressure, position, ...)"
    )
    watch.add_argument("id", type=int, help="device id")
    watch.add_argument(
        "registers", nargs="*",
        help="register names (default: what 'feetech info' shows for that device)",
    )
    watch.add_argument(
        "-i", "--interval", type=float, default=0.1,
        help="seconds between refreshes (default: %(default)s)",
    )
    watch.add_argument(
        "-n", "--count", type=int, default=None,
        help="stop after this many refreshes (default: until Ctrl-C)",
    )

    read = sub.add_parser("read", help="read one register")
    read.add_argument("id", type=int, help="servo id")
    read.add_argument("register", help="register name, see 'feetech registers'")

    write = sub.add_parser("write", help="write one register")
    write.add_argument("id", type=int, help="servo id")
    write.add_argument("register", help="register name, see 'feetech registers'")
    write.add_argument("value", type=int, help="value to write")

    registers = sub.add_parser("registers", help="list the register names of the control table")
    registers.add_argument(
        "--device", default="servo",
        help="whose control table to list: 'servo' (default) or a loaded device file's name",
    )

    move = sub.add_parser("move", help="command a servo to a position")
    move.add_argument("id", type=int, help="servo id")
    target = move.add_mutually_exclusive_group(required=True)
    target.add_argument("--position", type=int, help="target encoder count, 0-4095")
    target.add_argument("--degree", type=float, help="target angle in degrees, 0 is centre")
    move.add_argument("--speed", type=int, default=None, help="travel speed")
    move.add_argument("--acceleration", type=int, default=None, help="acceleration ramp")

    torque = sub.add_parser("torque", help="enable or disable the output stage")
    torque.add_argument("id", type=int, help="servo id")
    torque.add_argument("state", choices=["on", "off"], help="desired state")

    mode = sub.add_parser("mode", help="change the operating mode")
    mode.add_argument("id", type=int, help="servo id")
    mode.add_argument(
        "mode",
        choices=sorted(set(OPERATING_MODES.values()) | set(HLS_OPERATING_MODES.values())),
        help="operating mode (step exists on STS only, current on HLS only)",
    )

    reset = sub.add_parser(
        "factory-reset", help="restore a servo to its factory defaults",
    )
    reset.add_argument("id", type=int, help="servo id")
    reset.add_argument("-y", "--yes", action="store_true", help="do not ask for confirmation")

    set_zero = sub.add_parser(
        "set-zero",
        help="call the pose the servo is in right now zero degrees",
    )
    set_zero.add_argument(
        "id", type=int, nargs="?", help="servo id (default: the only one found)"
    )
    target = set_zero.add_mutually_exclusive_group()
    target.add_argument(
        "--degree", type=float, default=None,
        help="call the current pose this angle instead of 0",
    )
    target.add_argument(
        "--position", type=int, default=None,
        help="call the current pose this encoder count instead of 2048",
    )
    set_zero.add_argument(
        "-y", "--yes", action="store_true", help="do not ask for confirmation"
    )

    selftest = sub.add_parser(
        "selftest",
        help="command a series of moves and check the servo really made them",
    )
    selftest.add_argument(
        "id", type=int, nargs="?", help="servo id (default: the only one found)"
    )
    selftest.add_argument(
        "--span", type=int, default=100,
        help="how far to move either side of the start, in encoder counts "
             "(default: %(default)s, about 9 degrees)",
    )
    selftest.add_argument(
        "--moves", type=int, default=4,
        help="how many moves to command (default: %(default)s)",
    )

    sub.add_parser("monitor", help="interactive status screen (the default)")

    return parser


def confirm(question, assume_yes):
    """Ask the user to confirm a destructive action.

    Parameters
    ----------
    question : str
        Question to show.
    assume_yes : bool
        When ``True`` the question is skipped and the action is approved.

    Returns
    -------
    bool
        ``True`` when the action should go ahead.
    """
    if assume_yes:
        return True
    if not sys.stdin.isatty():
        print(
            f"{Fore.RED}Refusing to continue without confirmation. Pass -y when running "
            f"non-interactively.{Style.RESET_ALL}"
        )
        return False
    answer = input(f"{question} [y/N] ").strip().lower()
    return answer in ("y", "yes")


def make_controller(args):
    """Build a controller from the parsed global options.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.

    Returns
    -------
    FeetechServoController
        A controller that has not been opened yet.
    """
    return FeetechServoController(
        port=args.port,
        baudrate=args.baudrate,
        timeout=args.timeout,
        little_endian=not args.scs,
        min_id=args.min_id,
        max_id=args.max_id,
        device_profiles=args.device_profiles,
        probe_ids=named_ids(args),
    )


def named_ids(args):
    """Ids a command names on its command line.

    They are probed while the bus speed is detected, so ``info 19`` finds
    the speed even though the default id range stops at 16.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.

    Returns
    -------
    list of int
        The ids, possibly empty.
    """
    ids = []
    for name in ("id", "old_id"):
        value = getattr(args, name, None)
        if value is not None:
            ids.append(value)
    return ids


def attach_simulator(controller, args):
    """Point a controller at a simulated bus instead of a serial port.

    Only ``--simulate`` reaches this. A missing adapter or an unresponsive
    servo never falls back to the simulator: a bus that is not there has to
    report itself as not there.

    Parameters
    ----------
    controller : FeetechServoController
        A controller that has not been opened yet.
    args : argparse.Namespace
        Parsed arguments.
    """
    from feetech_cli.protocol import PacketHandler
    from feetech_cli.simulator import SimulatedBoard
    from feetech_cli.simulator import build_demo_bus

    baudrate = args.baudrate or 1000000
    bus = build_demo_bus(servo_ids=(1, 2, 3), baudrate=baudrate)
    # One simulated device per loaded device file, so a new file can be tried
    # before the hardware exists.
    boards = []
    for offset, profile in enumerate(args.device_profiles):
        if "id" in profile.control_table and "baud_rate" in profile.control_table:
            boards.append(SimulatedBoard(profile, board_id=10 + offset))
    bus.servos.extend(boards)
    controller.requested_port = bus.port
    controller.requested_baudrate = baudrate

    def open_port(device, rate):
        """Hand the controller the simulated bus."""
        bus.port = device
        bus.baudrate = rate
        bus.is_open = True
        bus.rx = bytearray()
        controller.serial = bus
        controller.baudrate = rate
        controller.packet_handler = PacketHandler(
            bus, little_endian=controller.little_endian
        )
        controller.silent_servos = set()

    controller._open_port = open_port
    controller.is_simulated = True
    extra = "".join(f", {b.profile.name} at id {b.servo_id}" for b in boards)
    print(
        f"{Fore.YELLOW}Simulated bus: three servos at ids 1, 2 and 3{extra}. "
        f"No hardware is involved.{Style.RESET_ALL}"
    )


def command_ports(args):
    """Print the serial ports that could carry a servo bus.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.

    Returns
    -------
    int
        Process exit status.
    """
    ports = list_candidate_ports()
    if not ports:
        print("No USB serial adapter found.")
        return 1
    for port in ports:
        print(
            f"{port.device}  {port.description}  vid=0x{port.vid:04X} pid=0x{port.pid:04X}"
        )
    return 0


def command_scan(args, controller):
    """Print the servos found on the bus.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    if args.all_baudrates:
        results = controller.scan_all_baudrates(
            progress=lambda baud, found: print(
                "  {:>9}bps: {}".format(
                    format_baud(baud),
                    " ".join(str(sid) for sid in found) if found else "-",
                )
            )
        )
        if not results:
            print(f"{Fore.RED}No servo answered at any speed.{Style.RESET_ALL}")
            return 1
        return 0

    found = controller.scan()
    if not found:
        _print_empty_bus(controller)
        return 1
    profiles = {servo_id: controller.device_profile(servo_id) for servo_id in found}
    unverified = set()
    noun = "servo(s)" if all(p.is_servo for p in profiles.values()) else "device(s)"
    print(
        f"Found {len(found)} {noun} on {controller.serial.port} "
        f"at {format_baud(controller.baudrate)}bps:"
    )
    for servo_id in found:
        if not profiles[servo_id].is_servo:
            print(_device_summary(controller, servo_id, profiles[servo_id]))
            continue
        values = {}
        error = 0
        for name in (
            "model_number",
            "present_position",
            "present_voltage",
            "present_temperature",
        ):
            values[name], flags = controller.read_register_with_error(servo_id, name)
            error |= flags
        position = values["present_position"]
        degree = position_to_degree(position)
        line = (
            f"  id {servo_id:>3}  model {values['model_number']:>5} "
            f"{VERIFIED_MODELS.get(values['model_number'], '(unverified)')}  "
            f"position {position:>5} ({degree:+.1f} deg)  "
            f"{values['present_voltage'] / 10.0:.1f}V  "
            f"{values['present_temperature']}C"
        )
        if error:
            line += (
                f"  {Fore.RED}ALARM: {', '.join(describe_error(error))}"
                f"{Style.RESET_ALL}"
            )
        print(line)
        if values["model_number"] not in VERIFIED_MODELS:
            unverified.add(values["model_number"])
    for model in sorted(unverified):
        print(_unverified_model_warning(model))
    return 0


def _unverified_model_warning(model):
    """Explain that a servo model has not been checked with this tool.

    Parameters
    ----------
    model : int
        ``model_number`` of the servo, one not in :data:`VERIFIED_MODELS`.

    Returns
    -------
    str
        The warning to print.
    """
    return (
        f"{Fore.YELLOW}Model {model} has not been checked with feetech-cli. Its registers "
        "are read through the STS table, which may not be what this servo uses. See "
        "\"Supported servos\" in the README to add it: "
        f"{SUPPORTED_SERVOS_URL}{Style.RESET_ALL}"
    )


def _device_summary(controller, servo_id, profile):
    """One scan line for a device that is not a servo.

    Parameters
    ----------
    controller : FeetechServoController
        An open controller.
    servo_id : int
        Device id.
    profile : DeviceProfile
        What the device was identified as.

    Returns
    -------
    str
        The line to print: the device's name, its model and firmware when its
        device file names them, then its ``summary`` registers.
    """
    table = profile.control_table
    header = [name for name in ("model_number", "firmware_version") if name in table]
    shown = list(profile.summary_registers)
    values = controller.dump(servo_id, _with_references(profile, header + shown))
    details = []
    if "model_number" in table:
        model = values["model_number"]
        details.append("model " + ("?" if model is None else f"0x{model:04X}"))
    if "firmware_version" in table:
        details.append(f"fw {_plain_value(values['firmware_version'])}")
    line = f"  id {servo_id:>3}  {profile.name}"
    if details:
        line += f" ({', '.join(details)})"
    for name in shown:
        line += f"  {name} {_annotate(name, values[name], values, profile)}"
    return line


def _with_references(profile, names):
    """Add the registers that ``scale_by`` rules of ``names`` need.

    Parameters
    ----------
    profile : DeviceProfile
        The device's profile.
    names : list of str
        Registers about to be shown.

    Returns
    -------
    list of str
        ``names`` followed by any missing reference registers.
    """
    out = list(names)
    for name in names:
        rule = profile.formats.get(name, {})
        if "scale_by" in rule and rule["scale_by"][0] not in out:
            out.append(rule["scale_by"][0])
    return out


def _plain_value(value):
    """Render an optional register value."""
    return "?" if value is None else str(value)


def resolve_servo_id(controller, servo_id):
    """Pick the servo to act on when the user did not name one.

    Parameters
    ----------
    controller : FeetechServoController
        An open controller.
    servo_id : int or None
        Id given on the command line, or ``None``.

    Returns
    -------
    int
        The servo id to use.

    Raises
    ------
    FeetechError
        If no id was given and the bus does not hold exactly one servo.
    """
    if servo_id is not None:
        return servo_id
    found = controller.scan()
    if len(found) == 1:
        return found[0]
    if not found:
        raise FeetechError("no servo answered on the bus")
    raise FeetechError(
        "several servos answered ({}), name the one to use".format(
            ", ".join(str(sid) for sid in found)
        )
    )


def command_info(args, controller):
    """Print the control table of one servo.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    servo_id = resolve_servo_id(controller, args.id)
    profile = controller.device_profile(servo_id)
    table = profile.control_table
    if args.all:
        names = list(table)
    else:
        names = list(profile.info_registers or INFO_REGISTERS)
    values = controller.dump(servo_id, _with_references(profile, names))
    width = max(len(name) for name in names)
    kind = "Servo" if profile.is_servo else profile.name[:1].upper() + profile.name[1:]
    print(f"{kind} {servo_id} on {controller.serial.port} at {format_baud(controller.baudrate)}bps")
    if profile.is_servo:
        model = controller.read_register(servo_id, "model_number")
        if model not in VERIFIED_MODELS:
            print(_unverified_model_warning(model))
    for name in names:
        register = table[name]
        value = values[name]
        print(
            "  {:<{width}}  addr {:>3}  {}".format(
                name,
                register.address,
                _annotate(name, value, values, profile),
                width=width,
            )
        )
    return 0


def _annotate(name, value, context=None, profile=SERVO):
    """Render a register value with a unit or label where one applies.

    Parameters
    ----------
    name : str
        Register name.
    value : int or None
        Register value.
    context : dict or None, optional
        Other register values of the same servo. ``present_current`` uses
        ``model_number`` and ``present_load`` from it.
    profile : DeviceProfile, optional
        The device's kind. For a device file, its own display rules apply and
        the servo ones never do.

    Returns
    -------
    str
        The rendered value.
    """
    if value is None:
        return "no data"
    if not profile.is_servo:
        if name == "baud_rate" and value in profile.baudrate_table:
            return f"{value} ({format_baud(profile.baudrate_table[value])}bps)"
        rendered = format_value(profile, name, value, context)
        return str(value) if rendered is None else rendered
    if name == "baud_rate":
        baud = BAUDRATE_TABLE.get(value)
        if baud is None:
            return f"{value} (unknown index)"
        return f"{value} ({format_baud(baud)}bps)"
    if name == "operating_mode":
        return "{} ({})".format(value, operating_modes(profile).get(value, "unknown"))
    if name in ("present_position", "goal_position"):
        return f"{value} ({position_to_degree(value):+.1f} deg)"
    if name == "present_voltage":
        return f"{value} ({value / 10.0:.1f} V)"
    if name == "present_temperature":
        return f"{value} (C)"
    if name == "present_load":
        return f"{value} ({value / 10.0:+.1f} %)"
    if name == "present_current":
        context = context or {}
        return format_current(
            value, context.get("model_number"), context.get("present_load")
        )
    if name == "torque_enable":
        return "{} ({})".format(value, "on" if value else "off")
    if name == "lock":
        return "{} ({})".format(value, "locked" if value else "unlocked")
    return str(value)


def command_set_id(args, controller):
    """Change the id of a servo.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    kind, memory = _kind_and_memory(controller, args.old_id)
    if not confirm(
        f"Change {kind.lower()} {args.old_id} to id {args.new_id}? This writes the {memory}.",
        args.yes,
    ):
        print("Cancelled.")
        return 1
    confirmed = controller.set_id(args.old_id, args.new_id)
    print(
        f"{Fore.GREEN}{kind} {args.old_id} is now id {confirmed}.{Style.RESET_ALL}"
    )
    return 0


def command_separate_ids(args):
    """Give servos that share one id different ids.

    Unlike the other bus commands this one opens the port itself. The usual
    scan for the bus speed waits for intact answers, and servos that share an
    id answer with collisions.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.

    Returns
    -------
    int
        Process exit status.
    """
    if args.simulate:
        print(
            f"{Fore.RED}separate-ids depends on the timing of a real bus and cannot run "
            f"on the simulated one.{Style.RESET_ALL}"
        )
        return 1
    if args.scs:
        print(
            f"{Fore.RED}separate-ids has only been tried on the STS/HLS register "
            f"layout, not on the SCS series.{Style.RESET_ALL}"
        )
        return 1
    if args.count is not None and args.count < 2:
        print(f"{Fore.RED}--count must be at least 2, got {args.count}.{Style.RESET_ALL}")
        return 1
    if not confirm(
        f"Separate the servos that share id {args.shared_id}? This switches their torque "
        "off, moves them to another bus speed and back, and writes their EEPROM.",
        args.yes,
    ):
        print("Cancelled.")
        return 1

    device = args.port
    if device is None:
        candidates = list_candidate_ports()
        if not candidates:
            print(
                f"{Fore.RED}no USB serial adapter found. Pass --port to name the device "
                f"explicitly.{Style.RESET_ALL}"
            )
            return 1
        device = candidates[0].device
    try:
        bus = RawBus(device, args.baudrate or SCAN_BAUDRATES[0])
    except (OSError, serial.SerialException) as error:
        print(f"{Fore.RED}could not open {device}: {error}{Style.RESET_ALL}")
        return 1
    try:
        if args.baudrate is None:
            detect_baudrate(bus, args.shared_id)
        print(f"Servos at id {args.shared_id} answer at {format_baud(bus.baudrate)}bps.")
        ids = separate_ids(
            bus,
            args.shared_id,
            count=args.count,
            candidates=args.ids,
            max_attempts=args.max_rounds,
            report=print,
        )
    finally:
        bus.close()
    print(
        "{}{} servos now have their own ids: {}.{}".format(
            Fore.GREEN, len(ids), ", ".join(str(servo_id) for servo_id in ids), Style.RESET_ALL
        )
    )
    print("Which servo got which id was left to chance; `feetech scan` lists them.")
    return 0


def run_separate_ids(args):
    """Run :func:`command_separate_ids` and report its errors.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.

    Returns
    -------
    int
        Process exit status.
    """
    try:
        return command_separate_ids(args)
    except FeetechError as error:
        print(f"{Fore.RED}{error}{Style.RESET_ALL}")
        return 1


def _kind_and_memory(controller, servo_id):
    """Name a device and the memory a setting change writes, for messages.

    Parameters
    ----------
    controller : FeetechServoController
        An open controller.
    servo_id : int
        Device id.

    Returns
    -------
    tuple of (str, str)
        ``("Servo", "servo EEPROM")`` or, for another kind of device, its
        capitalised name and ``"board's flash"``.
    """
    try:
        profile = controller.device_profile(servo_id)
    except FeetechError:
        # Absent ids are reported by set_id / set_baudrate themselves.
        return "Servo", "servo EEPROM"
    if profile.is_servo:
        return "Servo", "servo EEPROM"
    return profile.name[:1].upper() + profile.name[1:], "board's flash"


def command_set_baud(args, controller):
    """Change the bus speed a servo uses.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    kind, memory = _kind_and_memory(controller, args.id)
    if not confirm(
        f"Set {kind.lower()} {args.id} to {format_baud(args.new_baudrate)}bps? "
        f"This writes the {memory}.",
        args.yes,
    ):
        print("Cancelled.")
        return 1
    confirmed = controller.set_baudrate(args.id, args.new_baudrate)
    print(
        f"{Fore.GREEN}{kind} {args.id} now runs at {format_baud(confirmed)}bps.{Style.RESET_ALL}"
    )
    print(f"Pass --baudrate {confirmed} on later calls, or let it be auto detected.")
    return 0


def command_read(args, controller):
    """Read one register and print it.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    value = controller.read_register(args.id, args.register)
    profile = controller.device_profile(args.id)
    context = None
    if not profile.is_servo:
        references = _with_references(profile, [args.register])[1:]
        context = controller.dump(args.id, references) if references else None
    elif args.register == "present_current":
        context = controller.dump(args.id, ["model_number", "present_load"])
    print(f"{args.register} = {_annotate(args.register, value, context, profile)}")
    return 0


def command_write(args, controller):
    """Write one register and print the value read back.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    if args.register in ("id", "baud_rate"):
        print(
            "{}Use 'feetech set-{}' instead, it reconnects and verifies the "
            "change.{}".format(
                Fore.YELLOW, "id" if args.register == "id" else "baud", Style.RESET_ALL
            )
        )
        return 1
    value = controller.write_register(args.id, args.register, args.value)
    profile = controller.device_profile(args.id)
    print(f"{args.register} = {_annotate(args.register, value, None, profile)}")
    if value != args.value:
        print(
            f"{Fore.RED}Read back {value} but {args.value} was written; "
            f"the servo rejected or clamped the value.{Style.RESET_ALL}"
        )
        return 1
    return 0


def command_watch(args, controller):
    """Show registers of one device, refreshed in place.

    Each refresh reads every shown register (plus any a ``scale_by`` rule
    needs) in as few READs as possible. On a terminal the block is redrawn in
    place; otherwise one line per refresh is printed, which suits logging.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    profile = controller.device_profile(args.id)
    names = list(args.registers) or list(profile.info_registers or INFO_REGISTERS)
    unknown = [name for name in names if name not in profile.control_table]
    if unknown:
        print(
            f"{Fore.RED}Unknown register(s) {', '.join(unknown)} for a {profile.name}; "
            f"see 'feetech registers --device {profile.key}'.{Style.RESET_ALL}"
        )
        return 1
    to_read = _with_references(profile, names)
    interactive = sys.stdout.isatty()
    width = max(len(name) for name in names)
    drawn = 0
    refreshes = 0
    started = time.monotonic()
    try:
        while args.count is None or refreshes < args.count:
            tick = time.monotonic()
            values = controller.read_registers(args.id, to_read)
            refreshes += 1
            rate = refreshes / max(time.monotonic() - started, 1e-6)
            if interactive:
                lines = [
                    f"{profile.name} {args.id}  {rate:5.1f} Hz  (Ctrl-C to stop)"
                ] + [
                    "  {:<{width}}  {}".format(
                        name, _annotate(name, values[name], values, profile), width=width
                    )
                    for name in names
                ]
                if drawn:
                    sys.stdout.write(f"\x1b[{drawn}F")
                sys.stdout.write("".join(f"\x1b[2K{line}\n" for line in lines))
                sys.stdout.flush()
                drawn = len(lines)
            else:
                print("  ".join(
                    f"{name}={_annotate(name, values[name], values, profile)}" for name in names
                ))
            remaining = args.interval - (time.monotonic() - tick)
            if remaining > 0 and (args.count is None or refreshes < args.count):
                time.sleep(remaining)
    except KeyboardInterrupt:
        print()
    return 0


def command_registers(args):
    """List the control table.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.

    Returns
    -------
    int
        Process exit status.
    """
    known = {SERVO.key: SERVO, HLS_SERVO.key: HLS_SERVO}
    known.update({profile.key: profile for profile in args.device_profiles})
    if args.device not in known:
        print(
            f"{Fore.RED}No device '{args.device}'. Known: {', '.join(sorted(known))}. "
            f"Load its file with --device-file or put it in {default_device_dir()}."
            f"{Style.RESET_ALL}"
        )
        return 1
    table = known[args.device].control_table
    width = max(len(name) for name in table)
    for name, register in sorted(table.items(), key=lambda kv: kv[1].address):
        print(
            "  {:<{width}}  addr {:>3}  {} byte  {:<6}  {}".format(
                name, register.address, register.size, register.area,
                "rw" if register.writable else "r",
                width=width,
            )
        )
    return 0


def command_move(args, controller):
    """Command a servo to a position.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    if args.degree is not None:
        position = degree_to_position(args.degree)
    else:
        position = args.position
    if args.acceleration is not None:
        controller.set_acceleration(args.id, args.acceleration)
    if args.speed is not None:
        controller.set_goal_velocity(args.id, args.speed)
    if (
        controller.device_profile(args.id).key == HLS_SERVO.key
        and controller.read_register(args.id, "goal_velocity") == 0
    ):
        # On an HLS a goal speed of 0 means stop: the command would be taken
        # and the servo would not move.
        print(
            f"{Fore.RED}Servo {args.id} is an HLS with goal_velocity 0, which makes it stop "
            "instead of moving. Give a speed, e.g. 'feetech move "
            f"{args.id} --position {position} --speed 300', or set it with "
            f"'feetech write {args.id} goal_velocity 300'.{Style.RESET_ALL}"
        )
        return 1
    controller.set_torque(args.id, True)
    controller.set_goal_position(args.id, position)
    print(
        f"Servo {args.id} commanded to {position} ({position_to_degree(position):+.1f} deg)."
    )
    return 0


def command_torque(args, controller):
    """Enable or disable the output stage of a servo.

    Switching on first sets the goal register to the measured position, so
    the servo holds where it is instead of jumping to whatever was last
    commanded (0 after power up) the instant the output stage comes on.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    if args.state == "on":
        position = controller.read_register(args.id, "present_position")
        controller.set_goal_position(args.id, position)
        value = controller.set_torque(args.id, True)
        print(
            f"Servo {args.id} torque is {'on' if value else 'off'}, holding "
            f"{position} ({position_to_degree(position):+.1f} deg)."
        )
        return 0
    value = controller.set_torque(args.id, False)
    print("Servo {} torque is {}.".format(args.id, "on" if value else "off"))
    return 0


def command_mode(args, controller):
    """Change the operating mode of a servo.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    modes = controller.operating_modes(args.id)
    numbers = {name: number for number, name in modes.items()}
    if args.mode not in numbers:
        print(
            f"{Fore.RED}Servo {args.id} has no {args.mode} mode. Its modes: "
            f"{', '.join(modes.values())}.{Style.RESET_ALL}"
        )
        return 1
    value = controller.set_operating_mode(args.id, numbers[args.mode])
    print(
        "Servo {} operating mode is {} ({}).".format(
            args.id, modes.get(value, "unknown"), value
        )
    )
    return 0


def command_factory_reset(args, controller):
    """Restore a servo to its factory defaults.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    if not confirm(
        f"Factory reset servo {args.id}? Its id, calibration and limits are lost and "
        "it returns to id 1 at 1000000bps.",
        args.yes,
    ):
        print("Cancelled.")
        return 1
    controller.factory_reset(args.id)
    print("Reset sent. Power cycle the servo, then run 'feetech scan'.")
    return 0


def command_monitor(args, controller):
    """Run the interactive status screen.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    found = controller.scan()
    others = [sid for sid in found if not controller.is_servo(sid)]
    found = [sid for sid in found if sid not in others]
    for sid in others:
        print(
            f"{Fore.YELLOW}id {sid} is a {controller.device_profile(sid).name}, not a "
            f"servo; 'feetech info {sid}' shows it.{Style.RESET_ALL}"
        )
    if not found:
        # Start anyway and wait. A servo plugged in later
        # is picked up without restarting the tool.
        print(
            f"{Fore.YELLOW}No servo answered yet. Waiting for one to appear."
            f"{Style.RESET_ALL}"
        )
    tui = ServoTui(
        controller, found or [args.min_id],
        id_candidates=list(range(args.min_id, args.max_id + 1)),
    )
    tui.connected = bool(found)
    tui.run()
    return 0


def command_set_zero(args, controller):
    """Re-label the servo's current pose.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    servo_id = resolve_servo_id(controller, args.id)
    if args.position is not None:
        wanted = args.position
    elif args.degree is not None:
        wanted = degree_to_position(args.degree)
    else:
        wanted = CENTER_POSITION

    before = controller.read_register(servo_id, "present_position")
    print(
        f"Servo {servo_id} currently reports {before} "
        f"({position_to_degree(before):+.1f} deg)."
    )
    if not confirm(
        f"Call this pose {wanted} ({position_to_degree(wanted):+.1f} deg)? "
        f"This writes homing_offset to the servo EEPROM. The servo will not "
        f"move.",
        args.yes,
    ):
        print("Cancelled.")
        return 1

    reported = controller.set_zero(servo_id, wanted)
    offset = controller.read_register(servo_id, "homing_offset")
    print(
        f"{Fore.GREEN}Servo {servo_id} now reports {reported} "
        f"({position_to_degree(reported):+.1f} deg) in the same pose."
        f"{Style.RESET_ALL}"
    )
    print(f"homing_offset = {offset}")
    if reported != wanted:
        print(
            f"{Fore.RED}Expected {wanted} but the servo reports {reported}."
            f"{Style.RESET_ALL}"
        )
        return 1
    return 0


def command_selftest(args, controller):
    """Check that the servo acts on the positions it is sent.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        An open controller.

    Returns
    -------
    int
        Process exit status.
    """
    servo_id = resolve_servo_id(controller, args.id)
    print(f"Self test on servo {servo_id}. The servo will move.\n")

    print("Settings that would stop it moving:")
    report = controller.selftest(
        servo_id, span=args.span, moves=args.moves,
        progress=lambda result: None,
    )
    for name, ok, detail in report["checks"]:
        mark = f"{Fore.GREEN}ok  {Style.RESET_ALL}" if ok else f"{Fore.RED}FAIL{Style.RESET_ALL}"
        print(f"  [{mark}] {name}: {detail}")

    print(f"\nMoves, starting from {report['start']}:")
    print(f"  {'target':>7}  {'before':>7}  {'reached':>7}  {'error':>6}  "
          f"{'secs':>5}  result")
    for result in report["moves"]:
        if not result["commanded_move"]:
            verdict = "skipped, already there"
        elif result["reached_target"]:
            verdict = f"{Fore.GREEN}moved and reached the target{Style.RESET_ALL}"
        else:
            verdict = f"{Fore.RED}DID NOT REACH{Style.RESET_ALL}"
        print(
            f"  {result['target']:>7}  {result['before']:>7}  "
            f"{result['reached']:>7}  {result['error']:>6}  "
            f"{result['seconds']:>5.2f}  {verdict}"
        )

    print()
    if report["passed"]:
        print(
            f"{Fore.GREEN}PASS{Style.RESET_ALL}: "
            f"{report['moved_count']} of {report['asked_count']} commanded "
            f"moves reached their target. The servo acts on what it is sent."
        )
        return 0
    print(
        f"{Fore.RED}FAIL{Style.RESET_ALL}: the servo did not follow the "
        f"commands above."
    )
    _print_stuck_hints()
    return 1


def _print_stuck_hints():
    """Print what to look at when a servo will not move."""
    print()
    print("Things that keep a servo still even with torque on:")
    print("  - operating mode is 'wheel': goal_position is ignored, it takes")
    print("    a velocity instead. Fix with 'feetech mode <id> position'.")
    print("  - torque_limit or max_torque_limit is 0.")
    print("  - min/max position limit exclude the target.")
    print("  - the supply cannot deliver the stall current, so the servo")
    print("    browns out and resets. Check present_voltage under load.")
    print("  - a hardware error latched in the status register; power cycle.")


#: Sub commands that need an open serial bus, and the function implementing them.
BUS_COMMANDS = {
    "scan": command_scan,
    "info": command_info,
    "set-id": command_set_id,
    "set-baud": command_set_baud,
    "read": command_read,
    "write": command_write,
    "watch": command_watch,
    "move": command_move,
    "torque": command_torque,
    "mode": command_mode,
    "factory-reset": command_factory_reset,
    "set-zero": command_set_zero,
    "selftest": command_selftest,
    "monitor": command_monitor,
}


def main(argv=None):
    """Run the command line interface.

    Parameters
    ----------
    argv : list of str or None, optional
        Command line arguments, defaults to ``sys.argv[1:]``.

    Returns
    -------
    int
        Process exit status.
    """
    colorama.init()
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        args.device_profiles = load_profiles(args.device_file)
    except DeviceFileError as error:
        print(f"{Fore.RED}Device file: {error}{Style.RESET_ALL}")
        return 2

    if args.command == "ports":
        return command_ports(args)
    if args.command == "registers":
        return command_registers(args)
    if args.command == "separate-ids":
        return run_separate_ids(args)

    command = args.command or "monitor"
    if command not in BUS_COMMANDS:
        parser.error(f"unknown command: {command}")

    controller = make_controller(args)
    if args.simulate:
        attach_simulator(controller, args)
    try:
        # The interactive screen can start with a quiet bus and wait; the one
        # shot commands have nothing to wait for.
        controller.open(require_servo=command != "monitor")
    except FeetechError as error:
        print(f"{Fore.RED}{error}{Style.RESET_ALL}")
        _print_connection_hints()
        return 1

    try:
        return BUS_COMMANDS[command](args, controller)
    except FeetechError as error:
        print(f"{Fore.RED}{error}{Style.RESET_ALL}")
        return 1
    finally:
        controller.close()


def _print_empty_bus(controller):
    """Report that the bus is open but nothing answered on it.

    Parameters
    ----------
    controller : FeetechServoController
        An open controller.
    """
    speed = format_baud(controller.baudrate)
    print(
        f"{Fore.RED}No servo answered at {speed}bps "
        f"on {controller.serial.port}.{Style.RESET_ALL}"
    )
    print("Try 'feetech scan --all-baudrates' or widen --max-id.")


def _print_connection_hints():
    """Print troubleshooting advice after a failed connection."""
    print()
    print("Check that:")
    print("  1. the USB servo adapter is plugged in ('feetech ports' lists it)")
    print("  2. the servo has its own power supply, USB alone is not enough")
    print("  3. the data line is wired to the bus, not swapped with ground")
    print(f"  4. --max-id covers the servo id (default {DEFAULT_MAX_ID})")
    print()
    print("'feetech scan --all-baudrates' probes every supported bus speed.")


if __name__ == "__main__":
    sys.exit(main())
