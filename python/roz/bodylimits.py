"""How far the body can move with the feet planted: each body axis of the IK (roll, pitch, yaw,
forward, right, up: BodyPose's terms) swept out from standing to where the first thing goes wrong:
a joint reaches its measured stop (less the margin), a joint would hit another limb (an
interference table, less the margin), a foot goes out of reach (within REACH_MARGIN_MM of the
leg straight or folded), a hip (the bottom of a coxa servo) comes within HIP_CLEARANCE_MM of the floor (the IK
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

# With a foot lifted (BodyPose.foot_up), the body's centre of mass must stay inside the triangle
# of the other three feet, BALANCE_MARGIN_MM in from its edges. The centre of mass is taken to be
# COM_FORWARD_MM ahead of the body's centre (the head is heavier than the tail: a guess), moved
# with the body; its height and the body's tilt are left out.
BALANCE_MARGIN_MM = 35
COM_FORWARD_MM = 10
# The IK's leg pivots stand STANDING_HIP_MM above the floor (the neutral feet are 90 mm below them):
# heights here are measured from that plane. The robot's bottom plane, the bottoms of the coxa and
# tail servos, is the lowest part of Roz but the feet (Jon), BOTTOM_MM below it: standing, the nose
# is about 95 mm off the floor and 40 mm above the bottom plane (Jon, 2026-12-22), so the bottom
# stands about 55 mm up. HIP_CLEARANCE_MM is just a margin.
STANDING_HIP_MM = 90
BOTTOM_MM = STANDING_HIP_MM - (95 - 40)
HIP_CLEARANCE_MM = 10


# The tail in the body frame (x forward, y right, mm), from world.SimParameters (Jon): the Tail
# Base pivot 123 mm behind the centre, the Tail End pivot 65 mm further, the tip 134 past that.
# Both tail servos are at the coxa servos' height (Jon): their bottoms on the bottom plane.
TAIL_BASE_X = -123
TAIL_FIRST_MM = 65
TAIL_SECOND_MM = 134
TAIL_HEIGHT_MM = -BOTTOM_MM
TAIL_CLEARANCE_MM = 10

# The head (Jon, 2026-12-22): the Head Pitch axis 110 mm ahead of the centre (16 mm above the
# body's top); with the head level (Head Pitch 511) the nose tip, its lowest point, 175 mm ahead of
# the axis and 16 mm below it, standing NOSE_STANDING_MM off the floor (Jon), which places the
# axis. Nose down, the nose meets the floor long before the legs run out, so the Limit Sweep
# raises the head (lift_head) to keep it NOSE_LIFT_MM up. Crouching, the bottom plane meets the
# floor first (the nose is 40 mm above it). Head Yaw is taken to turn about the same point.
NOSE_STANDING_MM = 95
NOSE = (175, -16)                      # from the axis, head level
HEAD_PIVOT = (110, NOSE_STANDING_MM - STANDING_HIP_MM - NOSE[1])   # x forward, z up from the coxa pivots' plane
NOSE_CLEARANCE_MM = 10
NOSE_LIFT_MM = 25
HEAD_LIFT_MOST = 60                    # degrees of head up lift_head will use


def nose_height(pose):
    """The nose tip's height above the floor (mm) in a BodyPose (head_pitch + up, head_yaw + right)."""
    a = math.radians(pose.head_pitch)
    reach = NOSE[0] * math.cos(a) - NOSE[1] * math.sin(a)
    z = HEAD_PIVOT[1] + NOSE[0] * math.sin(a) + NOSE[1] * math.cos(a)
    yaw = math.radians(pose.head_yaw)
    return height_at(pose, HEAD_PIVOT[0] + reach * math.cos(yaw), reach * math.sin(yaw), z)


def lift_head(pose):
    """pose with the head raised, a degree at a time, until the nose is NOSE_LIFT_MM up (never
    lowered; at most HEAD_LIFT_MOST degrees)."""
    head = pose.head_pitch
    while nose_height(pose + BodyPose(head_pitch=head - pose.head_pitch)) < NOSE_LIFT_MM and head < HEAD_LIFT_MOST:
        head += 1
    return pose + BodyPose(head_pitch=head - pose.head_pitch)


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
    """The bottom of each leg's coxa servo: its height above the floor (mm) in a BodyPose: + pitch raises the nose,
    + roll lowers the right side, + up raises the body (as BodyPose)."""
    return {leg.name: height_at(pose, leg.x_sign * robot.BODY_HALF_LENGTH, leg.y_sign * robot.BODY_HALF_WIDTH, -BOTTOM_MM)
            for leg in robot.legs}


# The tail curled up out of the way for pitching the nose up, in servo units from 511 (Tail Base,
# Tail End): like the lying pose's curl (-190, +480; Jon), but that one, with the rear coxas
# standing, would put the tail end into the RR leg (the tables). Nose up, the tail still meets the
# floor first (its servos' bottoms stand only about 55 mm up): curled, at about +12.5 degrees
# against +8 straight. Only swinging the whole tail out to the right, its tip past the RR foot,
# does better (+18), and that isn't worth it. (A search over the curls, 2026-12-22.)
CURLED_TAIL_UNITS = (-80, 350)
TAIL_CURLED_FOR = ('pitch', 'up')   # the sweeps the Limit Sweep curls the tail for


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
    unclamped), the body, head, tail and feet as they were, and every servo's goal put back after."""
    joints = list(robot.joints.values())
    saved_ranges = [(j.min, j.max) for j in joints]
    saved_goals = [s.desired_position for s in robot.servos]
    o, head, tail = robot.orientation, robot.head, robot.tail
    saved_body = (o.roll, o.pitch, o.yaw, o.forward_offset, o.side_offset, o.height_offset,
                  head.yaw_position, head.pitch_position, tail.base_offset, tail.end_offset)
    saved_speeds = (robot.forward_speed, robot.motion.side_speed, robot.rotation_speed)
    saved_feet = [(leg.foot_offset.x, leg.foot_offset.y, leg.foot_offset.z, leg.raise_amount, leg.raise_wave)
                  for leg in robot.legs]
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
        for leg, (x, y, z, amount, wave) in zip(robot.legs, saved_feet):
            leg.foot_offset.x, leg.foot_offset.y, leg.foot_offset.z = x, y, z
            leg.raise_amount, leg.raise_wave = amount, wave


def standing_feet(robot):
    """Each leg's foot where it stands, in the standing body frame (x forward, y right, mm)."""
    return {leg.name: (leg.end_position.x + robot.BODY_HALF_LENGTH * leg.x_sign,
                       leg.end_position.y + robot.BODY_HALF_WIDTH * leg.y_sign) for leg in robot.legs}


def balance_margin(robot, pose):
    """How far (mm) the centre of mass is inside the triangle of the three feet on the floor, with
    pose's foot lifted (negative: outside). None with every foot down."""
    if pose.foot_up <= 0:
        return None
    feet = standing_feet(robot)
    support = [p for name, p in feet.items() if name != pose.foot_leg]
    cx, cy = pose.forward + COM_FORWARD_MM, pose.right
    centroid = (sum(p[0] for p in support) / 3, sum(p[1] for p in support) / 3)
    margin = None
    for i in range(3):
        (ax, ay), (bx, by) = support[i], support[(i + 1) % 3]
        length = math.hypot(bx - ax, by - ay)
        side = lambda px, py: ((bx - ax) * (py - ay) - (by - ay) * (px - ax)) / length
        inside = side(cx, cy) if side(*centroid) > 0 else -side(cx, cy)
        margin = inside if margin is None else min(margin, inside)
    return margin


# A table measured with joints held at standing (calibrate_limits.py --hold: the Head Yaw tables,
# the front femurs held, 2026-12-25) doesn't know where those joints go. The body IK moves them: I'm
# Roz's "Look around" (leaned 70 mm forward and 20 down) raised the front femurs ~80 units, the leg
# came up into the head's path, and the head, turned 60 degrees, hit it, the tables clear (Jon,
# 2026-12-26). So past HELD_TOLERANCE units of raise, a table's joint turned more than
# HELD_TOWARD_DEG toward that table's tight side is outside what was measured: a problem. A femur
# lowered (the leg down, away from the head) is not.
HELD_TOLERANCE = 35        # servo units (~10 degrees): the head bob's knees-bent dip raises ~30
HELD_TOWARD_DEG = 25
_held_cache = {}           # id(robot): {joint: (standing position, raise sign)}


def held_standing(robot):
    """{joint name: (standing position, +1 or -1 the way a raise moves it)}: where --hold held each
    joint, and which way a lower body (the femur raised) moves it. Worked out once per robot."""
    key = id(robot)
    if key not in _held_cache:
        found = {}
        for pose in (BodyPose(), BodyPose(up=-20)):
            pose.apply(robot)
            for leg in robot.legs:
                leg.do_ik()
            found[pose.up] = {n: j.servo.desired_position for n, j in robot.joints.items()}
        _held_cache[key] = {n: (p, 1 if found[-20][n] > p else -1) for n, p in found[0].items()
                            if p is not None and found[-20][n] is not None}
    return _held_cache[key]


def held_problems(robot, limits, positions):
    """Reasons a pose is outside where a held-joint table was measured (HELD_TOLERANCE above).
    limits.data's 'held_slack' (units, degrees), if any, tightens both: a search that checks a move
    at a few points along it (the dance's fit) keeps clear between them too."""
    found = []
    slack_units, slack_deg = limits.data.get('held_slack', (0, 0))
    standing = None
    for table in limits.tables:
        held = sorted({h for p in table['points'] for h in p.get('held', [])})
        if not held or table['joint'] not in positions or table['joint'] not in limits.stops:
            continue
        standing = standing or held_standing(robot)
        lo, hi = limits.stops[table['joint']]
        # The table's tight side: the stop its blockers pull in the most.
        tight_hi = sum(hi - p['stops'][1] for p in table['points']) > sum(p['stops'][0] - lo for p in table['points'])
        centre = (lo + hi) / 2 if table['joint'] != 'Head Yaw' else robot.head.YAW_CENTRE
        toward = (positions[table['joint']] - centre) * (1 if tight_hi else -1) * robot.head.YAW_DEGREES_PER_UNIT
        if toward <= HELD_TOWARD_DEG - slack_deg:
            continue
        for name in held:
            if name not in standing or name not in positions:
                continue
            at, sign = standing[name]
            raised = (positions[name] - at) * sign
            if raised > HELD_TOLERANCE - slack_units:
                found.append('{} {} with {} raised {} (measured at {})'.format(
                    table['joint'], positions[table['joint']], name, st_round(raised), at))
    return found


def problems(robot, limits, pose):
    """What's wrong with a BodyPose (standing, feet planted), on an opened() robot: a list of short
    reasons, empty if nothing. limits: a JointLimits."""
    held_standing(robot)   # (worked out on the robot before the pose goes on it)
    pose.apply(robot)
    for leg in robot.legs:
        leg.do_ik()
    robot.head.do_ik()
    robot.tail.do_ik()
    found = []
    margin = balance_margin(robot, pose)
    if margin is not None and margin < BALANCE_MARGIN_MM:
        found.append('balance {} mm in'.format(st_round(margin)))
    longest = robot.FEMUR_LENGTH + robot.TIBIA_LENGTH - REACH_MARGIN_MM
    shortest = abs(robot.FEMUR_LENGTH - robot.TIBIA_LENGTH) + REACH_MARGIN_MM
    for leg in robot.legs:
        reach = st_round(leg.reach)   # the margin is in whole mm
        if leg.out_of_reach or not shortest <= reach <= longest:
            found.append('{} reach {} mm'.format(leg.name, reach))
    found += ['{} hip {} mm up'.format(name, st_round(h)) for name, h in hip_heights(robot, pose).items()
              if h < HIP_CLEARANCE_MM]
    for name, (x, y) in zip(('tail joint', 'tail tip'), tail_points(pose)):
        h = height_at(pose, x, y, TAIL_HEIGHT_MM)
        if h < TAIL_CLEARANCE_MM:
            found.append('{} {} mm up'.format(name, st_round(h)))
    h = nose_height(pose)
    if h < NOSE_CLEARANCE_MM:
        found.append('nose {} mm up'.format(st_round(h)))
    positions = {name: j.servo.desired_position for name, j in robot.joints.items()}
    for name, (lo, hi) in limits.stops.items():
        if not lo + limits.margin <= positions[name] <= hi - limits.margin:
            found.append('{} {} (stops {}-{})'.format(name, positions[name], lo, hi))
    found += ['{} {} hits {}'.format(joint, at, blockers)
              for joint, blockers, at, _ in limits.collisions(positions)]
    found += held_problems(robot, limits, positions)
    return found


def axis_limit(robot, limits, field, sign, base=None, head=False):
    """The furthest a body axis goes (sign +1 or -1) from base (a BodyPose, standing if None)
    with nothing wrong, stepping out by AXES' step: (value, the reasons at the next step).
    (None, reasons) if base itself has something wrong. head: raise the head as each pose needs
    (lift_head), as the Limit Sweep does."""
    step, furthest, _ = AXES[field]
    base = base or BodyPose()
    fix = lift_head if head else (lambda pose: pose)
    reasons = problems(robot, limits, fix(base))
    if reasons:
        return None, reasons
    start = getattr(base, field)
    good, n = start, 1
    while n * step <= furthest:
        value = start + sign * n * step
        reasons = problems(robot, limits, fix(base + BodyPose(**{field: value - start})))
        if reasons:
            return good, reasons
        good, n = value, n + 1
    return good, []


def single_limits(robot, limits, base=None, head=False):
    """{field: (low, high, low reasons, high reasons)} for each axis alone, from base (standing)."""
    answer = {}
    with opened(robot):
        for field in AXES:
            high, high_reasons = axis_limit(robot, limits, field, 1, base, head)
            low, low_reasons = axis_limit(robot, limits, field, -1, base, head)
            answer[field] = (low, high, low_reasons, high_reasons)
    return answer


def pair_limits(robot, limits, field, other, other_step=None, extra=None, head=False):
    """One axis's range at each value of another (from that one's own limits, in other_step
    steps, default 10 times its sweep step): [(other value, low, high, low reasons, high reasons)].
    low and high are None where the pose at that other value has a problem already. extra: a
    BodyPose added to every pose (the tail curled, say); head: raise the head as needed."""
    step = other_step or AXES[other][0] * 10
    extra = extra or BodyPose()
    rows = []
    with opened(robot):
        lo, _ = axis_limit(robot, limits, other, -1, extra, head)
        hi, _ = axis_limit(robot, limits, other, 1, extra, head)
        value = -int(-lo // step) * step   # the first multiple of step at or past lo
        while value <= hi:
            base = extra + BodyPose(**{other: value})
            high, high_reasons = axis_limit(robot, limits, field, 1, base, head)
            low, low_reasons = axis_limit(robot, limits, field, -1, base, head)
            rows.append((value, low, high, low_reasons, high_reasons))
            value += step
    return rows


# Looking sideways with the feet planted: the head's yaw and the body's yaw add (both + = right),
# so the camera looks yaw + head_yaw to the side and the side range sensor on that side (90 degrees
# from the front one) points 90 further round: at 90 of twist it points straight back. Alone, the
# head stops at the front coxa on that side (the interference tables) long before its own stops,
# and twisting the body swings that coxa into the head, so the body is shifted forward too (the
# feet go back, the front coxas swing back out of the head's way; the Lidar Scan does the same).
# The search: each shift in LOOK_SHIFTS (forward mm, right mm toward the look), the body yaw in
# LOOK_BODY_STEP steps, the head as far as it goes (LOOK_HEAD_STEP) at each. (2026-12-25)
LOOK_SHIFTS = [(forward, right) for forward in range(0, 91, 15) for right in (0, 10)]
LOOK_BODY_STEP = 2
LOOK_HEAD_STEP = 1
LOOK_MOST = 90
# The head lifted a little rides over the front coxa servo on that side, with that leg's femur about
# level (Jon, 2026-12-25: 10-15 degrees more): each look also tries the head pitched up by these
# (degrees). The tables say so only once measured between level and 56 up (calibrate_limits.py
# --values "Head Pitch=511,545,580,620"): until then level wins.
LOOK_PITCHES = (0, 10, 20, 30)
LOOK_LIFT_GAIN = 3   # degrees more a lifted look must reach than a level one (the coarse tables
                     # give a degree or two for nothing)
FOOT_LOOK_SHIFTS = [(0, 0)]   # with the new tables (2026-12-25) a shift never helps the foot-back look


def head_turn_limit(robot, limits, base, sign, start=0):
    """The furthest the head turns (sign +1 right, -1 left) from base with nothing wrong, in
    LOOK_HEAD_STEP steps, searching from start (degrees, a guess: up while good, else down):
    (degrees, the reasons at the next step). (None, reasons) if base itself has something wrong."""
    reasons = problems(robot, limits, base)
    if reasons:
        return None, reasons
    turned = lambda h: base + BodyPose(head_yaw=sign * h)
    h = max(0, min(start, LOOK_MOST))
    while h > 0 and problems(robot, limits, turned(h)):
        h -= LOOK_HEAD_STEP
    while h < LOOK_MOST:
        reasons = problems(robot, limits, turned(h + LOOK_HEAD_STEP))
        if reasons:
            return h, reasons
        h += LOOK_HEAD_STEP
    return h, []


def look_limit(robot, limits, sign, shift=(0, 0), foot=None, pitch=0):
    """The furthest Roz can look to one side (sign +1 right, -1 left) with the body shifted by
    shift (forward mm, right mm toward the look) and the feet planted (foot: a BodyPose with one
    foot moved, planted there first): (the pose, the reasons the head can't go further), the pose's
    yaw + head_yaw the furthest over every body yaw (the least body yaw of equals). (None, reasons)
    if the shift itself has something wrong. pitch: the head lifted (degrees). On an opened() robot."""
    forward, right = shift
    base = BodyPose(forward=forward, right=sign * right, head_pitch=pitch) + (foot or BodyPose())
    best, best_reasons, head = None, None, 0
    body = 0
    while body <= LOOK_MOST:
        pose = base + BodyPose(yaw=sign * body)
        head, reasons = head_turn_limit(robot, limits, pose, sign, head)
        if head is None:
            if best is None:
                return None, reasons
            break
        if best is None or body + head > abs(best.yaw) + abs(best.head_yaw):
            best, best_reasons = pose + BodyPose(head_yaw=sign * head), reasons
        body += LOOK_BODY_STEP
    return best, best_reasons


def best_look(robot, limits, sign, foot=None, shifts=None, pitches=(0,)):
    """look_limit over shifts (LOOK_SHIFTS) and head pitches: the furthest look to one side, the
    smallest shift (then the least lift) of equals. foot: as look_limit's."""
    best = None
    for shift, pitch in [(shift, pitch) for shift in shifts or LOOK_SHIFTS for pitch in pitches]:
        pose, reasons = look_limit(robot, limits, sign, shift, foot, pitch)
        if pose is not None and (best is None or look_score(pose) > look_score(best[0])):
            best = pose, reasons
    return best


# Stepping the front foot on the look side back first (Jon, 2026-12-25): its coxa swings back, out
# of the head's way (in the tables the head's stop on that side moves with that coxa), so the head
# turns further, and the body twists further before the coxa comes back round into it. The step:
# the body shifted over the other three feet (back and away from the foot, the balance checked as
# with the dance's lifted leg), the foot lifted STEP_LIFT_MM, moved back, put down, the body back
# to the middle. The furthest back of FOOT_BACKS that the step allows and gives the furthest look.
LOOK_LEGS = {1: 'RF', -1: 'LF'}
FOOT_BACKS = (100, 80)
STEP_LIFT_MM = 30
STEP_SHIFTS = sorted(((forward, away, up) for forward in range(0, 81, 10) for away in range(0, 81, 10)
                      for up in (0, -10)), key=lambda s: (math.hypot(s[0], s[1]), -s[2]))


def step_poses(leg, back, shift):
    """The poses of stepping leg's foot back mm back with the body shifted by shift (a BodyPose):
    [(name, pose)], from standing to the foot planted back with the body in the middle."""
    lift = BodyPose(foot_leg=leg, foot_up=STEP_LIFT_MM)
    moved = BodyPose(foot_leg=leg, foot_forward=-back)
    return [('Shift the weight', shift), ('Lift ' + leg, shift + lift),
            (leg + ' back', shift + lift + moved), ('Put {} down'.format(leg), shift + moved),
            ('Weight back', moved)]


def step_shift(robot, limits, leg, back):
    """The smallest body shift (STEP_SHIFTS, back and away from leg) that lets leg's foot step back
    mm back with nothing wrong at any point of the step (each move checked halfway too), or None.
    On an opened() robot."""
    x_sign = 1 if leg[1] == 'F' else -1
    y_sign = 1 if leg[0] == 'R' else -1
    for forward, away, up in STEP_SHIFTS:
        shift = BodyPose(forward=-x_sign * forward, right=-y_sign * away, up=up)
        poses = [BodyPose()] + [pose for _, pose in step_poses(leg, back, shift)]
        checks = poses + [a.blend(b, 0.5) for a, b in zip(poses, poses[1:])]
        if not any(problems(robot, limits, pose) for pose in checks):
            return shift
    return None


def foot_look(robot, limits, sign, shifts=None, pitches=LOOK_PITCHES):
    """The furthest look to one side with that side's front foot stepped back first: (the pose
    (the foot planted back in it), the reasons, the step's body shift), over FOOT_BACKS; None if no
    step works. On an opened() robot."""
    leg = LOOK_LEGS[sign]
    best = None
    for back in FOOT_BACKS:
        shift = step_shift(robot, limits, leg, back)
        if shift is None:
            continue
        found = best_look(robot, limits, sign, BodyPose(foot_leg=leg, foot_forward=-back),
                          shifts or FOOT_LOOK_SHIFTS, pitches)
        if found and (best is None or look_score(found[0]) > look_score(best[0])):
            best = found + (shift,)
    return best


def head_look(robot, limits, sign, pitches=LOOK_PITCHES):
    """The head alone, over head pitches: (the pose, the reasons), the furthest (the least lift of equals)."""
    best = None
    for pitch in pitches:
        head, reasons = head_turn_limit(robot, limits, BodyPose(head_pitch=pitch), sign)
        pose = BodyPose(head_pitch=pitch, head_yaw=sign * head) if head is not None else None
        if pose is not None and (best is None or look_score(pose) > look_score(best[0])):
            best = pose, reasons
    return best


def twist_look(robot, limits, sign, pitches=LOOK_PITCHES):
    """look_limit with the feet where they stand, over head pitches."""
    return best_look(robot, limits, sign, shifts=[(0, 0)], pitches=pitches)


def look_score(pose):
    """look_degrees, less LOOK_LIFT_GAIN with the head lifted: what the searches pick by."""
    return look_degrees(pose) - (LOOK_LIFT_GAIN if pose.head_pitch else 0)


def look_degrees(pose):
    """How far to the side a pose looks: body yaw + head yaw, degrees (+ right, - left: its size)."""
    return abs(pose.yaw + pose.head_yaw)


def sweep_base(field):
    """What the Limit Sweep adds to a sweep of field: the tail curled for pitch and height."""
    return curled_tail() if field in TAIL_CURLED_FOR else BodyPose()


def describe_reasons(reasons, most=2):
    if not reasons:
        return 'none within the search'
    more = len(reasons) - most
    return '; '.join(reasons[:most]) + (' (+{} more)'.format(more) if more > 0 else '')


def report(robot, limits):
    """The tables as text."""
    lines = ['Body IK limits (feet planted, standing; measured stops and tables, margin {} units;'
             ' reach margin {} mm; hips {}, tail {} and nose {} mm off the floor)'.format(
                 limits.margin, REACH_MARGIN_MM, HIP_CLEARANCE_MM, TAIL_CLEARANCE_MM, NOSE_CLEARANCE_MM)]

    def singles(title, sweep):
        lines.extend(['', title])
        for field in AXES:
            base = sweep_base(field) if sweep else BodyPose()
            with opened(robot):
                high, high_reasons = axis_limit(robot, limits, field, 1, base, sweep)
                low, low_reasons = axis_limit(robot, limits, field, -1, base, sweep)
            unit = AXES[field][2]
            heads = ''
            if sweep:
                ups = [lift_head(base + BodyPose(**{field: v})).head_pitch for v in (low, high)]
                if any(ups):
                    heads = '   (head up {:g} / {:g} deg)'.format(*ups)
            lines.append('{:8} {:+7g} .. {:+g} {}{}'.format(field, low, high, unit, heads))
            lines.append('{:8}   -: {}'.format('', describe_reasons(low_reasons)))
            lines.append('{:8}   +: {}'.format('', describe_reasons(high_reasons)))

    singles('Alone, head level and tail straight:', False)
    singles('Alone, as the Limit Sweep does it (tail curled for pitch and height, head raised as needed):', True)
    for field, other in PAIRS:
        lines += ['', '{} range at each {} ({} / {}), as the Limit Sweep:'.format(
            field, other, AXES[field][2], AXES[other][2])]
        extra = sweep_base(field) + sweep_base(other) if field in TAIL_CURLED_FOR or other in TAIL_CURLED_FOR else BodyPose()
        if field in TAIL_CURLED_FOR and other in TAIL_CURLED_FOR:
            extra = curled_tail()
        for value, low, high, low_reasons, high_reasons in pair_limits(robot, limits, field, other, extra=extra, head=True):
            if low is None:
                lines.append('  {} {:+5g}: none ({})'.format(other, value, describe_reasons(low_reasons)))
                continue
            lines.append('  {} {:+5g}: {:+6g} .. {:+6g}   - {}   + {}'.format(
                other, value, low, high, describe_reasons(low_reasons, 1), describe_reasons(high_reasons, 1)))
    lines += ['', 'Looking sideways (body yaw + head yaw, feet planted; the side sensor points 90 further round):']
    with opened(robot):
        for sign, side in ((1, 'right'), (-1, 'left')):
            head, head_reasons = head_look(robot, limits, sign)
            lines.append('  {:5} head alone {:g} deg, head pitch {:+g}   ({})'.format(
                side, abs(head.head_yaw), head.head_pitch, describe_reasons(head_reasons, 1)))
            for title, (pose, reasons) in (('twisted', twist_look(robot, limits, sign)),
                                           ('shifted', best_look(robot, limits, sign))):
                lines.append('  {:5} {} {:g} deg: forward {:g}, right {:+g} mm, body yaw {:+g}, head {:+g}, head pitch {:+g}   ({})'.format(
                    side, title, look_degrees(pose), pose.forward, pose.right, pose.yaw, pose.head_yaw,
                    pose.head_pitch, describe_reasons(reasons, 1)))
            found = foot_look(robot, limits, sign)
            if found:
                pose, reasons, shift = found
                lines.append('  {:5} {} back {:g} deg: foot {:g} mm back (stepped with the body at {}), forward {:g}, '
                             'right {:+g} mm, body yaw {:+g}, head {:+g}   ({})'.format(
                                 side, pose.foot_leg, look_degrees(pose), -pose.foot_forward, shift.describe(),
                                 pose.forward, pose.right, pose.yaw, pose.head_yaw, describe_reasons(reasons, 1))
                             + ('' if not pose.head_pitch else ', head pitch {:+g}'.format(pose.head_pitch)))
    return '\n'.join(lines) + '\n'
