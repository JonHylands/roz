"""How far the body can move with the feet planted: each body axis of the IK (roll, pitch, yaw,
forward, right, up: BodyPose's terms) swept out from standing to where the first thing goes wrong:
a joint reaches its measured stop (less the margin), a joint would hit another limb (an
interference table, less the margin), a foot goes out of reach (within REACH_MARGIN_MM of the
leg straight or folded), a hip (coxa pivot) comes within HIP_CLEARANCE_MM of the floor (the IK
itself would happily put the body through it), or the tail's Tail End pivot or tip comes within
TAIL_CLEARANCE_MM of it (pitching the nose up drops the tail tip, 322 mm behind the centre, by
far more than the hips: curled up as in the lying pose, the part nearest the floor is much
closer to the middle; Jon). Alone, and in pairs (one axis's range at each value of another: pitch with
height, roll with sideways, pitch with forward).

Pure maths on the IK: what it can't see (a foot slipping, the body tipping) is for the Limit Sweep
on the robot. `python3 tools/bodylimits.py` prints the tables. Not in the Smalltalk.
"""

import math
from contextlib import contextmanager

from .navigators import BodyPose
from .support import st_round

# field: (step, furthest to look, unit)
AXES = {
    'roll': (0.5, 60, 'deg'),
    'pitch': (0.5, 60, 'deg'),
    'yaw': (0.5, 60, 'deg'),
    'forward': (1, 200, 'mm'),
    'right': (1, 200, 'mm'),
    'up': (1, 200, 'mm'),
}
PAIRS = (('pitch', 'up'), ('roll', 'right'), ('pitch', 'forward'), ('yaw', 'forward'))
REACH_MARGIN_MM = 5
# The coxa pivots stand STANDING_HIP_MM above the floor (the neutral feet are 90 mm below them).
# The bottoms of the coxa servos are the lowest part of Roz but the feet (Jon), so HIP_CLEARANCE_MM
# is just a margin. The head isn't checked against the floor.
STANDING_HIP_MM = 90
HIP_CLEARANCE_MM = 10


# The tail in the body frame (x forward, y right, mm), from world.SimParameters (Jon): the Tail
# Base pivot 123 mm behind the centre, the Tail End pivot 65 mm further, the tip 134 past that.
# Both tail servos are at the coxa servos' height (Jon): TAIL_HEIGHT_MM above the coxa pivots.
TAIL_BASE_X = -123
TAIL_FIRST_MM = 65
TAIL_SECOND_MM = 134
TAIL_HEIGHT_MM = 0
TAIL_CLEARANCE_MM = 10


def height_at(pose, x, y, z=0):
    """Height above the floor (mm) of a body-frame point (x forward, y right, z up from the coxa
    pivots' plane) in a BodyPose: + pitch raises the nose, + roll lowers the right side, + up
    raises the body (as BodyPose)."""
    sin_p, cos_p = math.sin(math.radians(pose.pitch)), math.cos(math.radians(pose.pitch))
    sin_r, cos_r = math.sin(math.radians(pose.roll)), math.cos(math.radians(pose.roll))
    return STANDING_HIP_MM + pose.up + x * sin_p - y * sin_r * cos_p + z * cos_r * cos_p


def tail_points(pose):
    """The Tail End pivot and the tip, body frame (x, y), with the tail's two joints at the pose's
    tail_base and tail_end (degrees, + = right)."""
    a = math.radians(pose.tail_base)
    joint = (TAIL_BASE_X - TAIL_FIRST_MM * math.cos(a), TAIL_FIRST_MM * math.sin(a))
    b = a + math.radians(pose.tail_end)
    tip = (joint[0] - TAIL_SECOND_MM * math.cos(b), joint[1] + TAIL_SECOND_MM * math.sin(b))
    return joint, tip


def hip_heights(robot, pose):
    """Each leg's coxa pivot height above the floor (mm) in a BodyPose: + pitch raises the nose,
    + roll lowers the right side, + up raises the body (as BodyPose)."""
    return {leg.name: height_at(pose, leg.x_sign * robot.BODY_HALF_LENGTH, leg.y_sign * robot.BODY_HALF_WIDTH)
            for leg in robot.legs}


# The tail curled up out of the way for pitching the nose up, in servo units from 511 (Tail Base,
# Tail End): like the lying pose's curl (-190, +480; Jon), but that one, with the rear coxas
# standing, would put the tail end into the RR leg (the tables). Of the curls that leave pitch
# limited by the legs alone, with 20 and 30 units to spare each way, the one nearest the lying
# pose's (a search, 2026-12-22). Tests check it still does with the measured limits.
CURLED_TAIL_UNITS = (-80, 350)


def curled_tail():
    """CURLED_TAIL_UNITS as a BodyPose."""
    units = BodyPose.DEGREES_PER_UNIT
    return BodyPose(tail_base=CURLED_TAIL_UNITS[0] * units, tail_end=CURLED_TAIL_UNITS[1] * units)


def estimated_limits(robot):
    """A JointLimits from the robot's joint ranges as they are (the estimates when there are no
    measured limits), no margin and no interference tables."""
    from .limits import JointLimits
    return JointLimits({'margin': 0, 'joints': {name: {'stops': [j.min, j.max]}
                                                for name, j in robot.joints.items()}})


@contextmanager
def opened(robot):
    """The robot with every joint opened to 0..1023 (so the IK says where it wants each joint,
    unclamped), the body, head and tail as they were, and every servo's goal put back after."""
    joints = list(robot.joints.values())
    saved_ranges = [(j.min, j.max) for j in joints]
    saved_goals = [s.desired_position for s in robot.servos]
    o, head, tail = robot.orientation, robot.head, robot.tail
    saved_body = (o.roll, o.pitch, o.yaw, o.forward_offset, o.side_offset, o.height_offset,
                  head.yaw_position, head.pitch_position, tail.base_offset, tail.end_offset)
    saved_speeds = (robot.forward_speed, robot.motion.side_speed, robot.rotation_speed)
    for j in joints:
        j.min, j.max = 0, 1023
    robot.forward_speed, robot.motion.side_speed, robot.rotation_speed = 0, 0, 0
    try:
        yield robot
    finally:
        for j, (lo, hi) in zip(joints, saved_ranges):
            j.min, j.max = lo, hi
        for s, goal in zip(robot.servos, saved_goals):
            s.desired_position = goal
        (o.roll, o.pitch, o.yaw, o.forward_offset, o.side_offset, o.height_offset,
         head.yaw_position, head.pitch_position, tail.base_offset, tail.end_offset) = saved_body
        robot.forward_speed, robot.motion.side_speed, robot.rotation_speed = saved_speeds


def problems(robot, limits, pose):
    """What's wrong with a BodyPose (standing, feet planted), on an opened() robot: a list of short
    reasons, empty if nothing. limits: a JointLimits."""
    pose.apply(robot)
    for leg in robot.legs:
        leg.do_ik()
    robot.head.do_ik()
    robot.tail.do_ik()
    found = []
    longest = robot.FEMUR_LENGTH + robot.TIBIA_LENGTH - REACH_MARGIN_MM
    shortest = abs(robot.FEMUR_LENGTH - robot.TIBIA_LENGTH) + REACH_MARGIN_MM
    for leg in robot.legs:
        if leg.out_of_reach or not shortest <= leg.reach <= longest:
            found.append('{} reach {} mm'.format(leg.name, leg.reach))
    found += ['{} hip {} mm up'.format(name, st_round(h)) for name, h in hip_heights(robot, pose).items()
              if h < HIP_CLEARANCE_MM]
    for name, (x, y) in zip(('tail joint', 'tail tip'), tail_points(pose)):
        h = height_at(pose, x, y, TAIL_HEIGHT_MM)
        if h < TAIL_CLEARANCE_MM:
            found.append('{} {} mm up'.format(name, st_round(h)))
    positions = {name: j.servo.desired_position for name, j in robot.joints.items()}
    for name, (lo, hi) in limits.stops.items():
        if not lo + limits.margin <= positions[name] <= hi - limits.margin:
            found.append('{} {} (stops {}-{})'.format(name, positions[name], lo, hi))
    found += ['{} {} hits {}'.format(joint, at, blockers)
              for joint, blockers, at, _ in limits.collisions(positions)]
    return found


def axis_limit(robot, limits, field, sign, base=None):
    """The furthest a body axis goes (sign +1 or -1) from base (a BodyPose, standing if None)
    with nothing wrong, stepping out by AXES' step: (value, the reasons at the next step).
    (None, reasons) if base itself has something wrong."""
    step, furthest, _ = AXES[field]
    base = base or BodyPose()
    reasons = problems(robot, limits, base)
    if reasons:
        return None, reasons
    start = getattr(base, field)
    good, n = start, 1
    while n * step <= furthest:
        value = start + sign * n * step
        reasons = problems(robot, limits, base + BodyPose(**{field: value - start}))
        if reasons:
            return good, reasons
        good, n = value, n + 1
    return good, []


def single_limits(robot, limits):
    """{field: (low, high, low reasons, high reasons)} for each axis alone, from standing."""
    answer = {}
    with opened(robot):
        for field in AXES:
            high, high_reasons = axis_limit(robot, limits, field, 1)
            low, low_reasons = axis_limit(robot, limits, field, -1)
            answer[field] = (low, high, low_reasons, high_reasons)
    return answer


def pair_limits(robot, limits, field, other, other_step=None):
    """One axis's range at each value of another (from that one's own limits, in other_step
    steps, default 10 times its sweep step): [(other value, low, high, low reasons, high reasons)].
    low and high are None where the pose at that other value has a problem already."""
    step = other_step or AXES[other][0] * 10
    rows = []
    with opened(robot):
        lo, _ = axis_limit(robot, limits, other, -1)
        hi, _ = axis_limit(robot, limits, other, 1)
        value = -int(-lo // step) * step   # the first multiple of step at or past lo
        while value <= hi:
            base = BodyPose(**{other: value})
            high, high_reasons = axis_limit(robot, limits, field, 1, base)
            low, low_reasons = axis_limit(robot, limits, field, -1, base)
            rows.append((value, low, high, low_reasons, high_reasons))
            value += step
    return rows


def describe_reasons(reasons, most=2):
    if not reasons:
        return 'none within the search'
    more = len(reasons) - most
    return '; '.join(reasons[:most]) + (' (+{} more)'.format(more) if more > 0 else '')


def report(robot, limits):
    """The tables as text."""
    lines = ['Body IK limits (feet planted, standing; measured stops and tables, margin {} units;'
             ' reach margin {} mm; hips {} and tail {} mm off the floor)'.format(
                 limits.margin, REACH_MARGIN_MM, HIP_CLEARANCE_MM, TAIL_CLEARANCE_MM), '']
    singles = single_limits(robot, limits)
    for field, (low, high, low_reasons, high_reasons) in singles.items():
        unit = AXES[field][2]
        lines.append('{:8} {:+7g} .. {:+g} {}'.format(field, low, high, unit))
        lines.append('{:8}   -: {}'.format('', describe_reasons(low_reasons)))
        lines.append('{:8}   +: {}'.format('', describe_reasons(high_reasons)))
    for field, other in PAIRS:
        lines += ['', '{} range at each {} ({} / {}):'.format(field, other, AXES[field][2], AXES[other][2])]
        for value, low, high, low_reasons, high_reasons in pair_limits(robot, limits, field, other):
            if low is None:
                lines.append('  {} {:+5g}: none ({})'.format(other, value, describe_reasons(low_reasons)))
                continue
            lines.append('  {} {:+5g}: {:+6g} .. {:+6g}   - {}   + {}'.format(
                other, value, low, high, describe_reasons(low_reasons, 1), describe_reasons(high_reasons, 1)))
    return '\n'.join(lines)

