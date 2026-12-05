"""Drive one joint with two FEETECH servos (a shoulder held from both sides).

Two strategies:

``sync``
    Both servos in position mode, commanded in the same SYNC_WRITE packet.
    Simple; any mismatch between the two zero points turns into the servos
    pushing against each other, so a current cap (HLS only) is applied.

``follow`` (HLS series only)
    The leader is in position mode and decides the joint angle. The follower
    is in constant current mode and adds ``ratio`` times the leader's current,
    so the two never fight over the angle. If the follower's angle drifts
    from the leader's by more than ``--max-error`` (the coupling slipped, or
    nothing is coupled at all) both servos are switched off.

Measured on two HLS3950M: within each servo the current sign is consistent:
a positive goal current in mode 2 drives the position *down*, and in position
mode a push towards a *larger* position reads a negative ``present_current``.
So the follower's command is ``direction * ratio * leader_current``, where
``direction`` is -1 for mirror mounted servos and +1 for servos facing the
same way.

Zero both servos in the assembled pose first (``feetech set-zero``), or pass
``--zero-here`` to take the poses they are in right now as the joint's zero.

Examples
--------
::

    uv run python examples/dual_servo_joint.py --mirror sync --angles 30 -30 0
    uv run python examples/dual_servo_joint.py --mirror follow --angles 30 -30 0
"""

import argparse
import time

from feetech_cli import FeetechServoController
from feetech_cli.protocol import from_sign_magnitude
from feetech_cli.registers import CENTER_POSITION
from feetech_cli.registers import HLS_CONTROL_TABLE
from feetech_cli.registers import RESOLUTION

#: Span read by one SYNC_READ: present_position (56) to present_current (69-70).
FEEDBACK_START = HLS_CONTROL_TABLE["present_position"].address
FEEDBACK_SIZE = (
    HLS_CONTROL_TABLE["present_current"].address + 2 - FEEDBACK_START
)
POSITION_MODE = 0
CURRENT_MODE = 2


def degree_to_counts(degree):
    """Return encoder counts for an angle in degrees."""
    return int(round(degree * RESOLUTION / 360.0))


def counts_to_degree(counts):
    """Return degrees for an encoder count difference."""
    return counts * 360.0 / RESOLUTION


def read_feedback(controller, servo_ids):
    """Read position and current of several servos in one SYNC_READ.

    Parameters
    ----------
    controller : FeetechServoController
        Open controller.
    servo_ids : sequence of int
        Servos to read.

    Returns
    -------
    dict
        Id to ``(present_position, present_current)``.
    """
    decode = controller.packet_handler.decode
    current_at = HLS_CONTROL_TABLE["present_current"].address - FEEDBACK_START
    feedback = {}
    answers = controller.sync_read(list(servo_ids), FEEDBACK_START, FEEDBACK_SIZE)
    for servo_id, (_, data) in answers.items():
        position = from_sign_magnitude(decode(2, data[0:2]), 15)
        current = from_sign_magnitude(decode(2, data[current_at:current_at + 2]), 15)
        feedback[servo_id] = (position, current)
    return feedback


def joint_targets(joint, degree):
    """Return the leader and follower goal positions for a joint angle.

    Parameters
    ----------
    joint : dict
        Joint description built by :func:`make_joint`.
    degree : float
        Joint angle.

    Returns
    -------
    tuple of int
        Leader and follower encoder counts.
    """
    counts = degree_to_counts(degree)
    return (
        joint["leader_zero"] + counts,
        joint["follower_zero"] + joint["direction"] * counts,
    )


def angle_error(joint, feedback):
    """Return how far apart the two servos think the joint is, in degrees.

    The difference is wrapped into +-180 degrees. An HLS in position mode
    counts whole turns (4585 rather than 489), and a change of operating mode
    drops that count: seen on an HLS3950M, whose reading went from 4585 to 490
    across a mode switch without the shaft moving.
    """
    leader = feedback[joint["leader"]][0] - joint["leader_zero"]
    follower = joint["direction"] * (feedback[joint["follower"]][0] - joint["follower_zero"])
    half = RESOLUTION // 2
    return counts_to_degree((leader - follower + half) % RESOLUTION - half)


def make_joint(args, controller):
    """Build the joint description from the command line.

    Parameters
    ----------
    args : argparse.Namespace
        Parsed arguments.
    controller : FeetechServoController
        Open controller.

    Returns
    -------
    dict
        Leader and follower ids, their zero counts and the follower direction.
    """
    joint = {
        "leader": args.leader,
        "follower": args.follower,
        "direction": -1 if args.mirror else 1,
        "leader_zero": CENTER_POSITION,
        "follower_zero": CENTER_POSITION,
    }
    if args.zero_here:
        feedback = read_feedback(controller, [args.leader, args.follower])
        joint["leader_zero"] = feedback[args.leader][0]
        joint["follower_zero"] = feedback[args.follower][0]
    return joint


def hold_where_they_are(controller, servo_ids):
    """Point each goal at the present position, then energise."""
    for servo_id in servo_ids:
        controller.set_goal_position(
            servo_id, controller.read_register(servo_id, "present_position")
        )
        controller.set_torque(servo_id, True)


def align(args, controller, joint):
    """Bring both servos to the joint's 0 before anything is compared.

    They may start from poses that disagree (nothing couples them yet, or they
    were moved by hand), and that first move says nothing about how well they
    track each other, so it is kept out of the statistics.
    """
    ids = [joint["leader"], joint["follower"]]
    before = read_feedback(controller, ids)
    print(f"start: disagree {angle_error(joint, before):+.2f} deg, aligning to 0")
    controller.sync_write_positions(
        ids, joint_targets(joint, 0.0), velocity=args.velocity,
        acceleration=args.acceleration, goal_current=args.max_current,
    )
    time.sleep(args.dwell)


def run_sync(args, controller, joint):
    """Move the joint with both servos in position mode.

    Returns
    -------
    float
        Worst disagreement between the two servos seen, in degrees.
    """
    ids = [joint["leader"], joint["follower"]]
    for servo_id in ids:
        if controller.read_register(servo_id, "operating_mode") != POSITION_MODE:
            controller.set_operating_mode(servo_id, POSITION_MODE)
    hold_where_they_are(controller, ids)
    align(args, controller, joint)
    worst = 0.0
    for degree in args.angles:
        controller.sync_write_positions(
            ids, joint_targets(joint, degree), velocity=args.velocity,
            acceleration=args.acceleration, goal_current=args.max_current,
        )
        started = time.perf_counter()
        while time.perf_counter() - started < args.dwell:
            feedback = read_feedback(controller, ids)
            worst = max(worst, abs(angle_error(joint, feedback)))
        leader, follower = (feedback[i] for i in ids)
        print(
            f"{degree:+7.1f} deg  leader pos {leader[0]:5d} cur {leader[1]:+5d}  "
            f"follower pos {follower[0]:5d} cur {follower[1]:+5d}  "
            f"disagree {angle_error(joint, feedback):+.2f} deg"
        )
    return worst


def run_follow(args, controller, joint):
    """Move the joint with a position leader and a current follower.

    Returns
    -------
    float
        Worst disagreement between the two servos seen, in degrees.

    Raises
    ------
    RuntimeError
        If the servos disagree by more than ``args.max_error`` degrees. Both
        servos are switched off before it is raised.
    """
    leader_id, follower_id = joint["leader"], joint["follower"]
    ids = [leader_id, follower_id]
    if controller.read_register(leader_id, "operating_mode") != POSITION_MODE:
        controller.set_operating_mode(leader_id, POSITION_MODE)
    controller.set_operating_mode(follower_id, CURRENT_MODE)
    controller.sync_write_goal_currents([follower_id], [0])
    hold_where_they_are(controller, [leader_id])
    controller.set_torque(follower_id, True)
    worst = 0.0
    cycles = 0
    started_all = time.perf_counter()
    for degree in args.angles:
        controller.sync_write_positions(
            [leader_id], [joint_targets(joint, degree)[0]], velocity=args.velocity,
            acceleration=args.acceleration, goal_current=args.max_current,
        )
        started = time.perf_counter()
        while time.perf_counter() - started < args.dwell:
            feedback = read_feedback(controller, ids)
            error = angle_error(joint, feedback)
            worst = max(worst, abs(error))
            if abs(error) > args.max_error:
                controller.sync_write_goal_currents([follower_id], [0])
                for servo_id in ids:
                    controller.set_torque(servo_id, False)
                raise RuntimeError(
                    f"leader and follower disagree by {error:+.1f} deg "
                    f"(limit {args.max_error} deg); both servos switched off"
                )
            share = joint["direction"] * args.ratio * feedback[leader_id][1]
            bounded = max(-args.max_current, min(args.max_current, int(share)))
            controller.sync_write_goal_currents([follower_id], [bounded])
            cycles += 1
        leader, follower = feedback[leader_id], feedback[follower_id]
        print(
            f"{degree:+7.1f} deg  leader pos {leader[0]:5d} cur {leader[1]:+5d}  "
            f"follower pos {follower[0]:5d} cur {follower[1]:+5d}  "
            f"disagree {error:+.2f} deg"
        )
    rate = cycles / (time.perf_counter() - started_all)
    print(f"follower loop ran at {rate:.0f} Hz")
    return worst


def parse_args(argv=None):
    """Parse the command line."""
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--port")
    parser.add_argument("--leader", type=int, default=1)
    parser.add_argument("--follower", type=int, default=2)
    parser.add_argument(
        "--mirror", action="store_true",
        help="the servos face each other, so the follower turns the other way",
    )
    parser.add_argument(
        "--zero-here", action="store_true",
        help="take the present poses as the joint's 0 instead of 2048",
    )
    parser.add_argument("--angles", type=float, nargs="+", default=[20.0, -20.0, 0.0])
    parser.add_argument("--dwell", type=float, default=1.5, help="seconds per angle")
    parser.add_argument("--velocity", type=int, default=800)
    parser.add_argument("--acceleration", type=int, default=30)
    parser.add_argument(
        "--max-current", type=int, default=500,
        help="current cap of both servos, 6.5 mA counts (HLS only)",
    )
    parser.add_argument("--ratio", type=float, default=1.0,
                        help="follow: follower current per unit of leader current")
    parser.add_argument("--max-error", type=float, default=10.0,
                        help="follow: switch off beyond this disagreement, degrees")
    parser.add_argument("strategy", choices=["sync", "follow"])
    return parser.parse_args(argv)


def main(argv=None):
    """Run the chosen strategy, then leave both servos limp in position mode."""
    args = parse_args(argv)
    with FeetechServoController(port=args.port) as controller:
        joint = make_joint(args, controller)
        ids = (joint["leader"], joint["follower"])
        caps = {servo_id: controller.read_register(servo_id, "goal_current") for servo_id in ids}
        try:
            if args.strategy == "sync":
                worst = run_sync(args, controller, joint)
            else:
                worst = run_follow(args, controller, joint)
            print(f"worst disagreement {worst:.2f} deg")
        finally:
            for servo_id in ids:
                controller.set_torque(servo_id, False)
            if args.strategy == "follow":
                controller.set_operating_mode(joint["follower"], POSITION_MODE)
            for servo_id, cap in caps.items():
                controller.write_register(servo_id, "goal_current", cap)


if __name__ == "__main__":
    main()
