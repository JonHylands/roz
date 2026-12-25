"""Navigators decide what the robot does each cycle, using a state machine."""

import hashlib
import json
import math
import os
import random

from . import fsm
from .fsm import FiniteStateMachine, State
from .log import log
from .stuck import StuckWatch
from .support import Point, clamp, heading_difference, st_round


class Navigator:
    name = 'Navigator'
    uses_ik = True
    escape_detour_mm = None   # set (mm, 0 for none) to watch for getting stuck (task 8; not in the Smalltalk)

    def __init__(self, robot):
        self.robot = robot
        self.finished = False
        robot.run_ik = self.uses_ik
        self.state_machine = None
        self.stuck_watch = None
        if self.escape_detour_mm is not None and getattr(robot, 'stuck_detection', True):
            self.stuck_watch = StuckWatch(robot, self.escape_detour_mm)

    @property
    def target_location(self):
        return Point(0, 0)

    @property
    def target_name(self):
        return 'None'

    @property
    def escaping(self):
        return self.stuck_watch is not None and self.stuck_watch.escaping

    @property
    def telemetry_description(self):
        if self.escaping:
            return self.stuck_watch.escape.state.telemetry_description
        return self.state_machine.current_state.telemetry_description

    @property
    def state_name(self):
        """The current state's name, for the cycle log."""
        if self.escaping:
            return self.stuck_watch.escape.state.name
        if self.state_machine is None:
            return None
        return self.state_machine.current_state.name

    @property
    def decision(self):
        """The avoidance decision in force, for the cycle log: 'front', 'side-left', 'side-right' or None."""
        return None

    def update(self):
        watch = self.stuck_watch
        if watch is not None and watch.escaping:
            if watch.step_escape():
                return
            self.resume_after_escape()
        self.state_machine.update()
        if watch is not None:
            watch.check(self.wants_stuck_detection(), self.decision)

    def wants_stuck_detection(self):
        """True in the states where Roz walks somewhere and the stuck watch should judge it."""
        return False

    def resume_after_escape(self):
        """The escape has handed back, facing somewhere clear: carry on."""


def steer_towards(robot, target):
    """Proportional heading correction towards target. Returns distance to target."""
    desired_heading = (robot.location.bearing_to(target) - 90) % 360
    # Wrapped (task 6a): the Smalltalk's plain difference made heading 359 vs desired 1 a 358 degree
    # error, and a full-speed turn the long way round.
    delta_heading = heading_difference(robot.heading, desired_heading)
    if abs(delta_heading) < 2:
        robot.rotation_speed = 0
    else:
        robot.rotation_speed = clamp(delta_heading / 180.0 * 0.75, -0.75, 0.75)
    return robot.location.dist(target), delta_heading


# =============================================================================

class OpeningWatch:
    """Watches one side sensor while walking, for an opening in a wall Roz is following (new
    behaviour, Jon). Following: the side reading has been under WALL_NEAR for WALL_MM of walking.
    An opening: the reading then goes past OPEN_FAR (or out of range).

    The cones are 27 degrees either side, so they meet an opening's edges (and its own side walls)
    early: a 900 mm opening 300 mm away reads open for only about 430 mm of walking. So the opening
    counts if it reads open for OPEN_MIN_MM, and Roz turns when the far edge comes into view: the
    cone sees it about 150 mm early and the head is 270 mm ahead of the centre, which puts the body
    about 420 mm short of the far edge, near the middle of a usual doorway. A very wide opening
    turns after OPEN_MAX_MM. Closing before OPEN_MIN_MM: too narrow, still the same wall.
    update() returns True once per opening; the wall has to come back before the next."""
    WALL_NEAR = 600
    WALL_MM = 500
    OPEN_FAR = 1000
    OPEN_MIN_MM = 300
    OPEN_MAX_MM = 700

    def __init__(self, side):
        self.side = side
        self.reset()

    def reset(self):
        self.state = 'idle'        # idle, along (a wall, not yet long enough), following, opening
        self.since = None          # where (dead reckoning) the current state started

    def update(self, reading, location):
        near, far = reading < self.WALL_NEAR, reading >= self.OPEN_FAR
        if self.state == 'idle':
            if near:
                self.state, self.since = 'along', location
        elif self.state == 'along':
            if not near:
                self.reset()
            elif location.dist(self.since) >= self.WALL_MM:
                self.state = 'following'
        elif self.state == 'following':
            if far:
                self.state, self.since = 'opening', location
        elif self.state == 'opening':
            open_mm = location.dist(self.since)
            if (not far and open_mm >= self.OPEN_MIN_MM) or open_mm >= self.OPEN_MAX_MM:
                self.reset()
                return True
            if not far:
                self.state = 'following'               # too narrow: still the same wall
        return False


class RandomWalkNavigator(Navigator):
    """Wander forwards, veering away from side obstacles and turning in place at front ones.

    A watchdog round-robins servos 1-12 every 2 seconds checking bus voltage and temperature.
    """
    name = 'Random Walk Navigator'
    WATCHDOG_INTERVAL_MS = 2000
    escape_detour_mm = 0

    def __init__(self, robot):
        super().__init__(robot)
        self.handling_side_obstacle = False
        self.side_obstacle = None  # 'side-left' or 'side-right' while veering (cycle log only)
        self.turn = None           # 'left' or 'right': the front-obstacle turn under way
        self.openings = {'left': OpeningWatch('left'), 'right': OpeningWatch('right')}
        self.explore_target = None # heading the turn into an opening is going for
        self.last_turn = None      # (direction, ms) of the last front-obstacle turn
        self.chain_turned = 0      # degrees turned by front-obstacle turns in a row the same way
        self.chain_heading = None  # the heading at the last front-obstacle turn's start
        self.waiting_for_button_state = State('Waiting for button', 'WaitButton',
                                              enter=robot.stop, update=self.handle_waiting_for_button)
        self.waiting_for_no_button_state = State('Waiting for no button', 'WaitNoButton',
                                                 update=self.handle_waiting_for_no_button)
        self.walking_state = State('Walking', 'Walking', enter=self.enter_walking, update=self.handle_walking)
        self.obstacle_avoidance_state = State('Obstacle Avoidance', 'Obstacle',
                                              enter=self.enter_obstacle_avoidance,
                                              update=self.handle_obstacle_avoidance,
                                              exit=self.exit_obstacle_avoidance)
        self.explore_state = State('Explore Opening', 'Explore', enter=self.enter_explore, update=self.handle_explore)
        self.shutdown_state = State('Shutdown', 'Shutdown', enter=self.enter_shutdown)
        self.state_machine = FiniteStateMachine(self.walking_state, 'navigation')

        self.watchdog_servo_id = 1
        robot.low_voltage_run = 0   # each mission's watchdog starts afresh
        self.watchdog_state = State('Watchdog', 'Watchdog', update=self.handle_watchdog)
        self.watchdog_wait_state = State('Watchdog Wait', 'WatchdogWait', update=self.handle_watchdog_wait)
        self.watchdog_state_machine = FiniteStateMachine(self.watchdog_state, 'watchdog', log_changes=False)

    def update(self):
        self.watchdog_state_machine.update()
        if self.escaping and self.robot.button_pressed():
            self.stuck_watch.escape = None
            self.state_machine.transition_to(self.shutdown_state)
        super().update()

    def wants_stuck_detection(self):
        # Walking (walking in place), or turning in place at a front obstacle (a leg or the tail on a post).
        current = self.state_machine.current_state
        return current in (self.walking_state, self.obstacle_avoidance_state, self.explore_state) and \
            self.state_machine.next_state in (None, current)

    def resume_after_escape(self):
        self.enter_walking()
        if self.state_machine.current_state is not self.walking_state:
            self.state_machine.transition_to(self.walking_state)

    def handle_waiting_for_button(self):
        if self.robot.button_pressed():
            self.state_machine.transition_to(self.waiting_for_no_button_state)

    def handle_waiting_for_no_button(self):
        if not self.robot.button_pressed():
            self.state_machine.transition_to(self.walking_state)

    @property
    def decision(self):
        if self.escaping:
            return 'stuck'
        if self.state_machine.current_state is self.obstacle_avoidance_state:
            return 'front'
        if self.state_machine.current_state is self.explore_state:
            return 'explore'
        return self.side_obstacle

    def enter_walking(self):
        self.robot.forward_speed = self.robot.START_FORWARD_SPEED
        self.robot.rotation_speed = self.robot.FORWARD_ROT_Z
        self.handling_side_obstacle = False
        self.side_obstacle = None
        self.reset_openings()      # after a turn or an escape: the wall has to be found again

    def handle_walking(self):
        robot = self.robot
        if not robot.is_full_speed_forward():
            robot.increment_forward_speed(2)
        if robot.button_pressed():
            self.state_machine.transition_to(self.shutdown_state)

        if robot.front_range < robot.FRONT_SENSOR_OBSTACLE:
            log('Avoiding front obstacle', 'Navigator')
            self.state_machine.transition_to(self.obstacle_avoidance_state)
            self.handling_side_obstacle = False
            self.side_obstacle = None
            return

        if self.check_openings():
            return

        if robot.right_range < robot.SIDE_SENSOR_OBSTACLE or robot.front_right_range < robot.SIDE_SENSOR_OBSTACLE:
            robot.rotation_speed = robot.SIDE_OBSTACLE_TURN_LEFT_SPEED
            self.side_obstacle = 'side-right'
            if not self.handling_side_obstacle:
                log('Avoiding right side obstacle', 'Navigator')
                self.handling_side_obstacle = True
            return

        if robot.left_range < robot.SIDE_SENSOR_OBSTACLE or robot.front_left_range < robot.SIDE_SENSOR_OBSTACLE:
            robot.rotation_speed = robot.SIDE_OBSTACLE_TURN_RIGHT_SPEED
            self.side_obstacle = 'side-left'
            if not self.handling_side_obstacle:
                log('Avoiding left side obstacle', 'Navigator')
                self.handling_side_obstacle = True
            return

        robot.rotation_speed = robot.FORWARD_ROT_Z
        self.side_obstacle = None
        if self.handling_side_obstacle:
            log('Done avoiding side obstacle', 'Navigator')
            self.handling_side_obstacle = False

    # The front-obstacle turn's direction. The Smalltalk turned away from a side under the side
    # threshold, else at random; in a corner with the side wall just over the threshold that could
    # turn left, re-trigger, and then turn right into the corner (sim run 2026-12-15 14:12:24).
    # Now: the same way again if the front re-triggers within SAME_TURN_MS of the last turn's end;
    # else away from a side under the threshold; else toward the side with clearly more room
    # (side plus 45-degree sensor, capped); random only if the room is about even.
    SAME_TURN_MS = 3000
    # ...but only for SAME_TURN_MAX degrees of turning in a row; then it looks again (room, sides).
    # Without the limit, in a pocket the turns came every 1-2 s and Roz went round left four times;
    # each lap, facing the way out, the right read open (2026-12-20 20:31, the laundry room: Jon,
    # "if it turned right instead of left, it could have escaped").
    SAME_TURN_MAX = 180
    ROOM_MARGIN = 150        # mm more room one side needs, over its two sensors, to be chosen
    ROOM_CAP = 1300          # readings past this (or none) count as this

    # An opening in a wall Roz is following: a coin flip says whether to turn into it (Jon).
    EXPLORE_CHANCE = 0.5
    EXPLORE_TURN = 90         # degrees toward the opening
    EXPLORE_SPEED = 0.5       # rotation speed, as the front-obstacle turn
    EXPLORE_MS = 8000         # give up turning after this

    def check_openings(self):
        robot = self.robot
        readings = {'left': robot.left_range, 'right': robot.right_range}
        for side, watch in self.openings.items():
            if watch.update(readings[side], robot.location):
                if random.random() < self.EXPLORE_CHANCE:
                    log('Opening on the {}: exploring it'.format(side), 'Navigator')
                    self.explore_side = side
                    self.state_machine.transition_to(self.explore_state)
                    return True
                log('Opening on the {}: walking on'.format(side), 'Navigator')
        return False

    def reset_openings(self):
        for watch in self.openings.values():
            watch.reset()

    def enter_explore(self):
        robot = self.robot
        robot.stop()
        turn = self.EXPLORE_TURN if self.explore_side == 'right' else -self.EXPLORE_TURN   # right: yaw increases
        self.explore_target = (robot.direct_heading + turn) % 360
        self.handling_side_obstacle = False
        self.side_obstacle = None
        self.reset_openings()

    def handle_explore(self):
        robot = self.robot
        if robot.button_pressed():
            self.state_machine.transition_to(self.shutdown_state)
            return
        diff = heading_difference(self.explore_target, robot.direct_heading)
        if abs(diff) < 5 or self.explore_state.elapsed_time() > self.EXPLORE_MS:
            robot.rotation_speed = 0
            self.state_machine.transition_to(self.walking_state)
            return
        speed = self.EXPLORE_SPEED if abs(diff) > 20 else 0.2
        robot.rotation_speed = -math.copysign(speed, diff)      # positive rotation decreases yaw

    def enter_obstacle_avoidance(self):
        robot = self.robot
        robot.stop()
        now = fsm.millis()
        cap = lambda r: min(r, self.ROOM_CAP)
        left = cap(robot.left_range) + cap(robot.front_left_range)
        right = cap(robot.right_range) + cap(robot.front_right_range)
        heading = robot.direct_heading
        chained = self.last_turn is not None and now - self.last_turn[1] <= self.SAME_TURN_MS
        if chained and self.chain_heading is not None and heading is not None:
            self.chain_turned += abs(heading_difference(heading, self.chain_heading))
        else:
            self.chain_turned = 0
        self.chain_heading = heading
        if chained and self.chain_turned < self.SAME_TURN_MAX:
            turn, why = self.last_turn[0], 'same way as the last turn, {:.1f} s ago'.format((now - self.last_turn[1]) / 1000)
        elif robot.obstacle_left() and not robot.obstacle_right():
            turn, why = 'right', 'obstacle left'
        elif robot.obstacle_right() and not robot.obstacle_left():
            turn, why = 'left', 'obstacle right'
        elif abs(left - right) >= self.ROOM_MARGIN:
            turn, why = ('left' if left > right else 'right'), 'more room (left {:.0f}, right {:.0f})'.format(left, right)
        else:
            turn = 'left' if random.random() < 0.5 else 'right'
            why = 'random (left {:.0f}, right {:.0f})'.format(left, right)
        if chained and self.chain_turned >= self.SAME_TURN_MAX:
            why += '; turned {:.0f} degrees the same way, so looked again'.format(self.chain_turned)
            self.chain_turned = 0
        self.reset_openings()      # a turn: whatever wall it was following is gone
        log('Front obstacle: turning {}, {}'.format(turn, why), 'Navigator')
        if turn == 'left':
            robot.rotate_avoid_obstacle_left()
        else:
            robot.rotate_avoid_obstacle_right()
        self.turn = turn
        self.last_turn = (turn, now)

    def exit_obstacle_avoidance(self):
        self.last_turn = (self.turn, fsm.millis())     # counted from when the turn ended

    def handle_obstacle_avoidance(self):
        robot = self.robot
        # Turn until the front reads FRONT_SENSOR_CLEAR_OBSTACLE, not just past FRONT_SENSOR_OBSTACLE
        # (hysteresis, task 3; the Smalltalk ended at the trigger, so a front reading hovering near
        # it flipped between walking and a new turn). The 45-degree sensors keep their threshold:
        # walking veers away from them rather than turning again.
        if not (robot.front_range < robot.FRONT_SENSOR_CLEAR_OBSTACLE or robot.obstacle_left_front()
                or robot.obstacle_right_front()):
            self.state_machine.transition_to(self.walking_state)
        if robot.button_pressed():
            self.state_machine.transition_to(self.shutdown_state)

    def enter_shutdown(self):
        self.robot.stop()
        self.finished = True

    def handle_watchdog(self):
        result = self.robot.check_voltage_and_temperature(self.watchdog_servo_id)
        if result is not None:
            log('Shutting down due to {}'.format(result), 'Watchdog')
            self.state_machine.transition_to(self.shutdown_state)
            return
        self.watchdog_servo_id = self.watchdog_servo_id % 12 + 1
        self.watchdog_state_machine.transition_to(self.watchdog_wait_state)

    def handle_watchdog_wait(self):
        if self.watchdog_wait_state.elapsed_time() > self.WATCHDOG_INTERVAL_MS:
            self.watchdog_state_machine.transition_to(self.watchdog_state)


# =============================================================================

class QuickTripNavigator(Navigator):
    """Walk 4.63 m along the starting heading, turn around, and walk back to the start."""
    name = 'Quick Trip Navigator'
    TRIP_LENGTH = 4630   # mm
    ARRIVED_DISTANCE = 100  # mm
    escape_detour_mm = 300  # after an escape, walk this far before steering back to the target

    def __init__(self, robot):
        super().__init__(robot)
        self.start_heading = None
        self.start_zone_location = Point(0, 0)
        self.end_zone_location = None
        self._target_location = Point(0, 0)
        self._target_name = 'None'
        self.start_state = State('Start', 'Start', enter=robot.stop, update=self.handle_start)
        self.walk_to_end_zone_state = State('Walk To End Zone', 'W2EndZone',
                                            enter=self.enter_walk_to_end_zone, update=self.handle_walk_to_end_zone)
        self.reached_end_zone_state = State('Reached End Zone', '@EndZone',
                                            enter=self.enter_reached_end_zone, update=self.handle_reached_end_zone)
        self.turn_around_state = State('Turn Around', 'TurnAround',
                                       enter=self.enter_turn_around, update=self.handle_turn_around)
        self.walk_to_start_zone_state = State('Walk To Start Zone', 'W2StartZone',
                                              enter=self.enter_walk_to_start_zone,
                                              update=self.handle_walk_to_start_zone)
        self.finished_state = State('Finished', 'Finished', enter=self.enter_finished)
        self.state_machine = FiniteStateMachine(self.start_state, 'quick trip')

    @property
    def target_location(self):
        return self._target_location

    @property
    def target_name(self):
        return self._target_name

    @property
    def decision(self):
        return 'stuck' if self.escaping else None

    def wants_stuck_detection(self):
        return self.state_machine.current_state in (self.walk_to_end_zone_state, self.walk_to_start_zone_state,
                                                    self.turn_around_state)

    def resume_after_escape(self):
        self.robot.forward_speed = self.robot.START_FORWARD_SPEED

    def handle_start(self):
        if self.start_state.elapsed_time() > 600:
            self.state_machine.transition_to(self.walk_to_end_zone_state)

    def enter_walk_to_end_zone(self):
        self.robot.forward_speed = self.robot.START_FORWARD_SPEED
        self.start_heading = self.robot.heading
        self.start_zone_location = Point(0, 0)
        length = getattr(self.robot, 'trip_length_mm', None) or self.TRIP_LENGTH
        self.end_zone_location = Point.polar(length, self.start_heading)
        self._target_location = self.end_zone_location
        self._target_name = 'End Zone'
        log('Start Heading: {}'.format(self.start_heading), 'QuickTrip')
        log('End Zone Location: {:.2f} @ {:.2f}'.format(self.end_zone_location.x, self.end_zone_location.y),
            'QuickTrip')

    def handle_walk_to_end_zone(self):
        self._walk_towards(self.end_zone_location, self.reached_end_zone_state, self.walk_to_end_zone_state)

    def enter_reached_end_zone(self):
        self.robot.forward_speed = self.robot.START_FORWARD_SPEED

    def handle_reached_end_zone(self):
        if self.reached_end_zone_state.elapsed_time() > 1000:
            self.state_machine.transition_to(self.turn_around_state)

    def enter_turn_around(self):
        self.robot.forward_speed = 0
        self.robot.rotation_speed = 0.75

    def handle_turn_around(self):
        robot = self.robot
        # (The Smalltalk logged these three values every cycle; the cycle log has yaw and pos.)
        desired_heading = (robot.location.bearing_to(self.start_zone_location) - 90) % 360
        delta_heading = abs(heading_difference(robot.direct_heading, desired_heading))   # wrapped (task 6a)
        # Slow the turn as we come round to face the start zone.
        if delta_heading < 90:
            robot.rotation_speed = 0.5
            if delta_heading < 45:
                robot.rotation_speed = 0.25
            if delta_heading < 10:
                robot.rotation_speed = 0.1
            if delta_heading < 5:
                robot.rotation_speed = 0
                self.state_machine.transition_to(self.walk_to_start_zone_state)

    def enter_walk_to_start_zone(self):
        self.robot.forward_speed = self.robot.START_FORWARD_SPEED
        self._target_location = self.start_zone_location
        self._target_name = 'Start Zone'

    def handle_walk_to_start_zone(self):
        self._walk_towards(self.start_zone_location, self.finished_state, self.walk_to_start_zone_state)

    def enter_finished(self):
        # The navigator keeps running (standing still) until the URC ends the mission.
        self.robot.stop()
        self._target_name = 'None'

    def _walk_towards(self, target, arrived_state, current_state):
        robot = self.robot
        if not robot.is_full_speed_forward():
            robot.increment_forward_speed(2)
        distance, delta_heading = steer_towards(robot, target)
        if distance < self.ARRIVED_DISTANCE:
            self.state_machine.transition_to(arrived_state)
        # The Smalltalk logged heading, delta heading and distance to zone here every cycle.
        # They are in the cycle log now (heading, pos, tgt_pos), so the text log keeps events only.


# =============================================================================

class SimpleNavigator(Navigator):
    """Turn in place (handy for checking the gait and IMU)."""
    name = 'Simple Navigator'

    def __init__(self, robot):
        super().__init__(robot)
        self.walking_state = State('Walking', 'Walking', enter=self.enter_walking, update=self.handle_walking)
        self.state_machine = FiniteStateMachine(self.walking_state, 'navigation')

    def enter_walking(self):
        self.robot.forward_speed = 0
        self.robot.rotation_speed = 0.75

    def handle_walking(self):
        if self.robot.forward_speed > 0 and not self.robot.is_full_speed_forward():
            self.robot.increment_forward_speed(2)


class StraightNavigator(SimpleNavigator):
    """Walk straight ahead, ramping up to full speed. A bench test; not in the Smalltalk."""
    name = 'Straight Navigator'

    def enter_walking(self):
        self.robot.forward_speed = self.robot.START_FORWARD_SPEED
        self.robot.rotation_speed = 0


class SidestepNavigator(SimpleNavigator):
    """Step sideways at the escape's speed (side_speed 60, positive assumed right). A bench test,
    for checking which way positive side_speed moves the body; not in the Smalltalk."""
    name = 'Sidestep Navigator'
    SIDE_SPEED = 60

    def enter_walking(self):
        self.robot.forward_speed = 0
        self.robot.rotation_speed = 0
        self.robot.motion.side_speed = self.SIDE_SPEED


# =============================================================================

class LidarScanNavigator(Navigator):
    """Stand, then shift the body 75 mm forward while turning the head to one side.

    The shift puts the head out ahead of the front legs, so the side sensors don't see them while
    the head sweeps. (forward_offset -75 moves the feet back under the body: the body goes forward.)
    Unfinished in the Smalltalk version too: the scan and recover states were never
    written, so it finishes once the body is shifted. The scan it was heading for is the old rPi
    Python's TestNavigator (rPiZeroCode/roz.py): sweep the head yaw 511 +- 153 (+-45 degrees),
    recording the front, left and right sensors, for a 270 degree scan.
    """
    name = 'Lidar Scan Navigator'
    uses_ik = False
    HALF_HEAD_YAW_OFFSET = 153  # 45 degrees in servo units (1024 units over 300 degrees)

    def __init__(self, robot):
        super().__init__(robot)
        self.poser = None
        self.transition_to_stand_state = State('Transition to Stand', 'Transition',
                                               enter=self.enter_transition_to_stand,
                                               update=self.handle_transition_to_stand)
        self.prepare_for_scan_state = State('Prepare for Scan', 'ScanPrep',
                                            enter=self.enter_prepare_for_scan, update=self.handle_prepare_for_scan)
        self.state_machine = FiniteStateMachine(self.transition_to_stand_state, 'lidarScan')

    def enter_transition_to_stand(self):
        from .robot import PoseTransition
        self.robot.stop()
        self.poser = PoseTransition(self.robot, self.robot.standing_pose(), 25)

    def handle_transition_to_stand(self):
        if self.poser.finished:
            self.state_machine.transition_to(self.prepare_for_scan_state)
        self.poser.execute()

    def enter_prepare_for_scan(self):
        self.forward_offset = 0
        self.goal_offset = -75
        self.head_current = 511
        self.head_finish = self.head_current - self.HALF_HEAD_YAW_OFFSET
        self.robot.run_ik = True

    def handle_prepare_for_scan(self):
        robot = self.robot
        self.forward_offset -= 3
        self.head_current = max(self.head_current - 7, self.head_finish)
        robot.orientation.forward_offset = self.forward_offset
        robot.head.joint_named('Head Yaw').servo.desired_position = self.head_current
        robot.sync_servos(robot.servos)
        if self.forward_offset <= self.goal_offset:
            robot.run_ik = False
            self.finished = True


# =============================================================================

class RozIMUCalibrationNavigator(Navigator):
    """Start the head board's IMU calibration. In progress in the Smalltalk version."""
    name = 'Roz IMU Calibration Navigator'

    def __init__(self, robot):
        super().__init__(robot)
        self.start_state = State('Start', 'Start', enter=robot.stop, update=self.handle_start)
        self.calibrating_state = State('Calibrating', 'Calibrating', enter=self.enter_calibrating)
        self.finished_state = State('Finished', 'Finished')
        self.state_machine = FiniteStateMachine(self.start_state, 'calibrate')

    def handle_start(self):
        if self.start_state.elapsed_time() > 1000:
            self.state_machine.transition_to(self.calibrating_state)

    def enter_calibrating(self):
        self.robot.sensor_manager.imu.start_calibration()


# =============================================================================
#   IK tests (not in the Smalltalk): standing poses with the feet planted
# =============================================================================

def ease(t):
    """Slow-in/slow-out from 0 to 1 as t goes from 0 to 1."""
    return (1 - math.cos(math.pi * clamp(t, 0.0, 1.0))) / 2


class BodyPose:
    """A standing pose for the IK tests, in body terms: forward, right and up move the body (mm);
    roll (+ lowers the right side), pitch (+ raises the nose) and yaw (+ twists right) are degrees.
    Head yaw (+ = right), head pitch (+ = up), tail base (+ = right) and tail end (+ = curl right)
    are degrees. All of these were checked on the robot with the Range Sweep (2026-12-22, on video:
    the tail base from the video, with the phone moving, so the least certain).

    The body IK's offsets move the feet, so forward and right go in with their signs flipped.

    foot_forward, foot_right and foot_up (mm) move one foot, FOOT_LEG's, from where it stands: a
    dance lifts and waves it, the body first shifted over the other three (bodylimits checks the
    balance). leg_raise (0..1) then swings that leg up to point almost straight up, and leg_wave
    (degrees) waves it at the coxa (RozLeg.raised). foot_leg names that leg (FOOT_LEG unless
    given); adding or blending two poses keeps the leg of whichever moves a foot (both moving
    different feet is an error). Not in the Smalltalk."""
    FIELDS = ('forward', 'right', 'up', 'roll', 'pitch', 'yaw', 'head_yaw', 'head_pitch', 'tail_base', 'tail_end',
              'foot_forward', 'foot_right', 'foot_up', 'leg_raise', 'leg_wave')
    FOOT_LEG = 'LF'
    FOOT_FIELDS = ('foot_forward', 'foot_right', 'foot_up', 'leg_raise', 'leg_wave')
    DEGREES_PER_UNIT = 300 / 1024   # AX-12 servo units

    def __init__(self, foot_leg=None, **values):
        self.foot_leg = foot_leg or self.FOOT_LEG
        for name in self.FIELDS:
            setattr(self, name, values.pop(name, 0))
        if values:
            raise TypeError('BodyPose has no {}'.format(', '.join(values)))

    @property
    def moves_foot(self):
        return any(getattr(self, n) for n in self.FOOT_FIELDS)

    def shared_leg(self, other):
        """The foot leg of a pose made from this one and other."""
        if self.moves_foot and other.moves_foot and self.foot_leg != other.foot_leg:
            raise ValueError('poses move different feet: {} and {}'.format(self.foot_leg, other.foot_leg))
        return self.foot_leg if self.moves_foot or not other.moves_foot else other.foot_leg

    def blend(self, other, t):
        """The pose a fraction t of the way from this one to other."""
        return BodyPose(foot_leg=self.shared_leg(other),
                        **{n: getattr(self, n) + (getattr(other, n) - getattr(self, n)) * t for n in self.FIELDS})

    def __add__(self, other):
        return BodyPose(foot_leg=self.shared_leg(other), **{n: getattr(self, n) + getattr(other, n) for n in self.FIELDS})

    def scaled(self, k):
        return BodyPose(foot_leg=self.foot_leg, **{n: getattr(self, n) * k for n in self.FIELDS})

    def apply(self, robot):
        o = robot.orientation
        o.forward_offset = -st_round(self.forward)
        o.side_offset = -st_round(self.right)
        o.height_offset = st_round(self.up)
        o.roll, o.pitch, o.yaw = (math.radians(a) for a in (self.roll, self.pitch, self.yaw))
        units = self.DEGREES_PER_UNIT
        head = robot.head
        head.yaw_position = st_round(head.YAW_CENTRE + head.YAW_SIGN * self.head_yaw / units)
        head.pitch_position = st_round(head.PITCH_CENTRE + self.head_pitch / units)
        robot.tail.base_offset = st_round(self.tail_base / units)
        robot.tail.end_offset = st_round(self.tail_end / units)
        for leg in robot.legs:
            foot = leg.foot_offset
            if leg.name == self.foot_leg:
                foot.x, foot.y, foot.z = self.foot_forward, self.foot_right, -self.foot_up
                leg.raise_amount, leg.raise_wave = self.leg_raise, self.leg_wave
            else:
                foot.x = foot.y = foot.z = 0
                leg.raise_amount = leg.raise_wave = 0.0

    def describe(self):
        parts = ['{} {:g}'.format(n.replace('_', ' '), round(getattr(self, n), 1))
                 for n in self.FIELDS if round(getattr(self, n), 1)]
        if self.moves_foot:
            parts.insert(0, self.foot_leg)
        return ', '.join(parts) or 'standing'


class PoseNavigator(Navigator):
    """Base for the IK tests: Roz stands with its feet planted and the subclass says the pose for
    each cycle (`pose_at`: a BodyPose, a label, a short label and the pose being moved to, which
    the log names when the label changes; or None when done). The body IK runs as usual
    with the speeds at zero, so the gait adds nothing. A joint at its limit, or a foot out of
    reach, or (with measured interference tables, roz/limits.py) a joint where it would hit another
    limb, is logged once per label. Ends back at the standing pose."""
    uses_ik = True
    escape_detour_mm = None

    def __init__(self, robot):
        super().__init__(robot)
        robot.stop()
        robot.motion.side_speed = 0
        self.cycle = 0
        self.label = 'Start'
        self.short_label = 'Start'
        self.warned = set()

    @property
    def telemetry_description(self):
        return self.short_label

    @property
    def state_name(self):
        return self.label

    def seconds(self, s):
        """Seconds as navigator cycles."""
        return max(1, st_round(s * 1000 / self.robot.CYCLE_TIME_MS))

    def pose_at(self, cycle):
        raise NotImplementedError

    def update(self):
        robot = self.robot
        self.check_limits()
        answer = self.pose_at(self.cycle)
        if answer is None:
            BodyPose().apply(robot)
            log('{}: finished'.format(self.name))
            self.finished = True
            return
        pose, label, short_label, target = answer
        if label != self.label:
            self.label, self.short_label = label, short_label
            log(label if target is None else '{}: {}'.format(label, target.describe()))
        pose.apply(robot)
        self.cycle += 1

    def check_limits(self):
        """What this cycle's IK (the last pose) couldn't do, logged once per label."""
        robot = self.robot
        problems = [leg.name + ' out of reach' for leg in robot.legs if leg.out_of_reach]
        problems += [j.name + ' at its limit' for leg in robot.legs for j in leg.joints if j.clamped]
        if robot.joint_limits is not None:
            positions = {name: j.servo.desired_position for name, j in robot.joints.items()}
            problems += ['{} at {} would hit something (with {} where they are, {}-{})'.format(joint, at, blocker, lo, hi)
                         for joint, blocker, at, (lo, hi) in robot.joint_limits.collisions(positions)]
        for problem in problems:
            if (self.label, problem) not in self.warned:
                self.warned.add((self.label, problem))
                log('WARNING {}: {}'.format(self.label, problem))


class KeyframeNavigator(PoseNavigator):
    """Moves through KEYFRAMES: (label, short label, pose, seconds to get there, seconds to hold),
    easing from each pose to the next, then back to standing."""
    KEYFRAMES = ()
    RETURN_SECONDS = 1.5

    def __init__(self, robot):
        super().__init__(robot)
        self.schedule = []   # (start cycle, move cycles, hold cycles, from pose, label, short, pose)
        start, previous = self.seconds(1.0), BodyPose()   # a second standing still first
        for label, short_label, pose, move, hold in self.keyframes() + [
                ('Back to standing', 'Stand', BodyPose(), self.RETURN_SECONDS, 0.5)]:
            move_cycles, hold_cycles = self.seconds(move), self.seconds(hold)
            self.schedule.append((start, move_cycles, hold_cycles, previous, label, short_label, pose))
            start += move_cycles + hold_cycles
            previous = pose

    def keyframes(self):
        return list(self.KEYFRAMES)

    def pose_at(self, cycle):
        if cycle < self.schedule[0][0]:
            return BodyPose(), 'Start', 'Start', None
        for start, move_cycles, hold_cycles, previous, label, short_label, pose in self.schedule:
            if cycle < start + move_cycles + hold_cycles:
                return previous.blend(pose, ease((cycle - start + 1) / move_cycles)), label, short_label, pose
        return None


class StretchingNavigator(KeyframeNavigator):
    """A slow stretch, like a dog getting up: bow, back stretch, twists, leans, crouch and rise,
    a nod, and a shake of the tail."""
    name = 'Stretching Navigator'
    KEYFRAMES = (
        ('Play bow', 'Bow', BodyPose(pitch=-12, forward=-25, up=-10, head_pitch=15), 2.0, 2.5),
        ('Back stretch', 'Back', BodyPose(pitch=10, forward=25, up=-5), 2.5, 2.5),
        ('Stand', 'Stand', BodyPose(), 1.5, 0.5),
        ('Twist right', 'TwistR', BodyPose(yaw=14, head_yaw=30, tail_end=-20), 2.0, 2.0),
        ('Twist left', 'TwistL', BodyPose(yaw=-14, head_yaw=-30, tail_end=20), 3.0, 2.0),
        ('Stand', 'Stand', BodyPose(), 1.5, 0.5),
        ('Lean right', 'LeanR', BodyPose(roll=10, right=20, tail_end=-25), 2.0, 2.0),
        ('Lean left', 'LeanL', BodyPose(roll=-10, right=-20, tail_end=25), 3.0, 2.0),
        ('Stand', 'Stand', BodyPose(), 1.5, 0.5),
        ('Crouch', 'Crouch', BodyPose(up=-35), 2.0, 1.5),
        ('Rise', 'Rise', BodyPose(up=25), 2.5, 1.5),
        ('Stand', 'Stand', BodyPose(), 1.5, 0.5),
        ('Nod up', 'Nod', BodyPose(head_pitch=20), 1.0, 0.5),
        ('Nod down', 'Nod', BodyPose(head_pitch=-20), 1.5, 0.5),
        ('Stand', 'Stand', BodyPose(), 1.0, 0.3),
    ) + tuple(('Tail shake', 'Shake', BodyPose(tail_base=20 * side), 0.3, 0.0)
              for side in (1, -1, 1, -1, 1, -1))


class RangeSweepNavigator(KeyframeNavigator):
    """One axis at a time, to its sweep limit, back, to the other limit, and back, holding at each
    end: to check each axis's direction and range on the robot. The limits are about 60% of what
    the body IK allows from the standing pose with the measured limits (tools/bodylimits.py,
    2026-12-22: roll 18, pitch 19.5, yaw 25 degrees; forward and back 93, sideways 61, up 44 and
    down 55 mm); the Limit Sweep goes all the way."""
    name = 'Range Sweep Navigator'
    MOVE_SECONDS = 1.5
    HOLD_SECONDS = 1.5
    AXES = (
        # field, + limit, - limit, what + does
        ('roll', 12, -12, 'right side down'),
        ('pitch', 12, -12, 'nose up'),
        ('yaw', 15, -15, 'twist right'),
        ('forward', 50, -50, 'body forward'),
        ('right', 40, -40, 'body right'),
        ('up', 30, -40, 'body up'),
        ('head_yaw', 45, -45, 'head right'),
        ('head_pitch', 30, -20, 'head up'),   # the head tilts only ~24 degrees down (measured 2026-12-22)
        ('tail_base', 45, -45, 'tail right'),
        ('tail_end', 45, -45, 'tail end right'),
    )

    def keyframes(self):
        frames = []
        for field, high, low, meaning in self.AXES:
            name = field.replace('_', ' ').capitalize()
            for value in (high, 0, low, 0):
                label = ('{} {:+g} ({})'.format(name, value, meaning) if value > 0 else
                         '{} {:+g}'.format(name, value) if value else '{} back'.format(name))
                frames.append((label, '{} {:+g}'.format(field[:6], value),
                               BodyPose(**{field: value}), self.MOVE_SECONDS, self.HOLD_SECONDS if value else 0.5))
        return frames


class LimitSweepNavigator(KeyframeNavigator):
    """Each body axis to the end of its range in the body IK (roz/bodylimits.py, worked out at the
    start from Roz's joint limits: the first joint at its stop less the margin, a limb about to hit
    another, a leg nearly straight, or a hip, the tail or the nose near the floor), holding at each
    end; then the useful pairs at their corners (a crouch with pitch, a shift with roll), the first
    axis set first. To see on the robot what the maths can't: a foot slipping, the body tipping, a
    part touching. Slower than the Range Sweep, and each end is logged with what limits it.

    Pitching the nose up drops the tail tip toward the floor, so the pitch and height sweeps curl
    the tail up first (Jon; bodylimits.CURLED_TAIL_UNITS, bringing its furthest-back part from 322
    mm behind the centre to about 205: nose up to about +12.5 degrees rather than +8). Nose down, or crouched, the nose drops toward the floor, so
    every pose raises the head as far as it needs (bodylimits.lift_head; Jon)."""
    name = 'Limit Sweep Navigator'
    MOVE_SECONDS = 2.5
    HOLD_SECONDS = 2.0
    # (the axis set first, its value, the axis then swept): the corners worth a look
    CORNERS = (('up', -20, 'pitch'), ('right', -30, 'roll'), ('right', 30, 'roll'), ('forward', 50, 'pitch'))

    def keyframes(self):
        from . import bodylimits
        robot = self.robot
        limits = robot.joint_limits or bodylimits.estimated_limits(robot)
        frames = []
        with bodylimits.opened(robot):
            for field in bodylimits.AXES:
                base = bodylimits.sweep_base(field)
                frames += self.curl_frames(base, 'Curl the tail')
                for sign in (1, -1):
                    value, reasons = bodylimits.axis_limit(robot, limits, field, sign, base, head=True)
                    frames += self.out_and_back(base, field, value, reasons)
                frames += self.curl_frames(base, 'Straighten the tail', BodyPose())
            for first, first_value, field in self.CORNERS:
                curled = bodylimits.sweep_base(first) + bodylimits.sweep_base(field)
                base = BodyPose(**{first: first_value}) + (bodylimits.curled_tail() if curled.tail_end else BodyPose())
                base = bodylimits.lift_head(base)
                if bodylimits.problems(robot, limits, base):
                    continue
                name = '{} {:+g}'.format(first.capitalize(), first_value)
                frames.append((name, '{} {:+g}'.format(first[:6], first_value), base, self.MOVE_SECONDS, 0.5))
                for sign in (1, -1):
                    value, reasons = bodylimits.axis_limit(robot, limits, field, sign, base, head=True)
                    frames += self.out_and_back(base, field, value, reasons, name + ', ')
                frames.append(('{} back'.format(first.capitalize()), 'Stand', BodyPose(), self.MOVE_SECONDS, 0.5))
        return frames

    def curl_frames(self, pose, label, to=None):
        """A move to curl (or straighten) the tail, if pose curls it."""
        if not (pose.tail_base or pose.tail_end):
            return []
        return [(label, 'Tail', pose if to is None else to, 2.0, 0.3)]

    def out_and_back(self, base, field, value, reasons, prefix=''):
        from .bodylimits import describe_reasons, lift_head
        name = field.replace('_', ' ')
        target = lift_head(base + BodyPose(**{field: value - getattr(base, field)}))
        head = ', head up {:g}'.format(target.head_pitch) if target.head_pitch != base.head_pitch else ''
        label = '{}{} {:+g}{} (limit: {})'.format(prefix, name, value, head, describe_reasons(reasons, 1))
        return [(label[0].upper() + label[1:], '{} {:+g}'.format(field[:6], value), target,
                 self.MOVE_SECONDS, self.HOLD_SECONDS),
                ('{}{} back'.format(prefix, name).capitalize(), 'Back', base, self.MOVE_SECONDS, 0.5)]


class LookLimitsNavigator(KeyframeNavigator):
    """How far Roz can look to the side with the feet planted, each way (right, then left): for
    the future front camera, and for pointing a side range sensor (90 degrees round from the front
    one) back over the shoulder, which takes 90 degrees of twist. Three looks a side, each held:
    the head alone, the head with the body twisted, and both with the front foot on that side
    stepped back first (its coxa swings back out of the head's way: Jon, 2026-12-25), then the
    foot stepped back to where it stands. Each is the furthest the measured limits allow, worked
    out before Roz stands (prepare; bodylimits.head_turn_limit, look_limit, foot_look), and logged
    with how far the camera looks, how far short of straight back the side sensor points, and what
    stops it going further. The head stays level. Slow, like the Limit Sweep: watch for the head
    touching a front leg, for slipping feet, and for the body tipping while a foot is up. (2026-12-25)"""
    name = 'Look Limits Navigator'
    # Quicker than at first (Jon, 2026-12-25: 90 s was too long): moves 1.5 s, the foot's step
    # moves 1.0 s (each a short way), the looks held 2 s, a short pause after the rest.
    MOVE_SECONDS = 1.5
    HOLD_SECONDS = 2.0
    STEP_SECONDS = 1.0
    PAUSE_SECONDS = 0.2
    _plans = {}

    # The plan takes ~10 s on the Pi (it took 20 before the tables were sped up: Jon waited that
    # long after un-pausing), so it's kept on disk too, under a key from the limits and the code
    # it comes from: worked out again only when one of them changes.
    PLAN_CACHE = os.path.expanduser('~/.cache/roz/look_limits_plan.json')
    PLAN_SOURCES = ('bodylimits.py', 'navigators.py', 'robot.py', 'limits.py')

    @classmethod
    def prepare(cls, robot):
        """Work the looks out before Roz stands (Robot.run), unless they're on disk already."""
        cls.plan(robot)

    @classmethod
    def plan(cls, robot):
        key = cls.plan_key(robot)
        if key not in cls._plans:
            frames = cls.load_plan(key)
            if frames is None:
                frames = cls.make_plan(robot)
                cls.save_plan(key, frames)
            cls._plans[key] = frames
        return cls._plans[key]

    @classmethod
    def plan_key(cls, robot):
        digest = hashlib.sha256()
        limits = robot.joint_limits
        digest.update(json.dumps(limits.data if limits else None, sort_keys=True).encode())
        here = os.path.dirname(os.path.abspath(__file__))
        for name in cls.PLAN_SOURCES:
            with open(os.path.join(here, name), 'rb') as f:
                digest.update(f.read())
        return digest.hexdigest()

    @classmethod
    def load_plan(cls, key):
        try:
            with open(cls.PLAN_CACHE) as f:
                saved = json.load(f)
            if saved.get('key') != key:
                return None
            return [(label, short, BodyPose(foot_leg=leg, **values), move, hold)
                    for label, short, leg, values, move, hold in saved['frames']]
        except (OSError, ValueError, KeyError, TypeError):
            return None

    @classmethod
    def save_plan(cls, key, frames):
        rows = [(label, short, pose.foot_leg, {n: getattr(pose, n) for n in BodyPose.FIELDS}, move, hold)
                for label, short, pose, move, hold in frames]
        try:
            os.makedirs(os.path.dirname(cls.PLAN_CACHE), exist_ok=True)
            with open(cls.PLAN_CACHE + '.tmp', 'w') as f:
                json.dump({'key': key, 'frames': rows}, f)
            os.replace(cls.PLAN_CACHE + '.tmp', cls.PLAN_CACHE)
        except OSError as e:
            log('Look Limits: could not save the plan ({})'.format(e))

    @classmethod
    def make_plan(cls, robot):
        from . import bodylimits
        limits = robot.joint_limits or bodylimits.estimated_limits(robot)
        frames = []
        with bodylimits.opened(robot):
            for sign, side in ((1, 'right'), (-1, 'left')):
                pose, reasons = bodylimits.head_look(robot, limits, sign)
                frames += cls.look_frames('Head {}'.format(side), pose, reasons, sign)
                found = bodylimits.twist_look(robot, limits, sign)
                if found is not None:
                    frames += cls.look_frames('Twist {}'.format(side), found[0], found[1], sign)
                found = bodylimits.foot_look(robot, limits, sign)
                if found is None:
                    log('Look Limits: no way to step {} back found'.format(bodylimits.LOOK_LEGS[sign]))
                    continue
                pose, reasons, shift = found
                leg, back = pose.foot_leg, -pose.foot_forward
                steps = bodylimits.step_poses(leg, back, shift)
                frames += [(name, 'Step', p, cls.STEP_SECONDS, cls.PAUSE_SECONDS) for name, p in steps]
                frames += cls.look_frames('{} {:g} mm back, twist {}'.format(leg, back, side), pose, reasons,
                                          sign, steps[-1][1])
                frames += [(name, 'Step', p, cls.STEP_SECONDS, cls.PAUSE_SECONDS) for name, p in cls.step_back(steps)]
        return frames

    @staticmethod
    def step_back(steps):
        """step_poses reversed: the foot forward again to where it stands, ending standing."""
        (_, shift), (_, lifted), (_, moved_up), (_, moved_down), _ = steps
        leg = lifted.foot_leg
        return [('Shift the weight', moved_down), ('Lift ' + leg, moved_up), (leg + ' forward', lifted),
                ('Put {} down'.format(leg), shift), ('Weight back', BodyPose())]

    @classmethod
    def look_frames(cls, name, pose, reasons, sign, rest=None):
        """Move to the look from rest (standing, or with a foot planted back), hold, and back:
        a shift first if the look has one, and the head lifted before it turns (so it goes over
        the coxa servo, not into it) and lowered after it turns back."""
        from .bodylimits import look_degrees
        rest = rest or BodyPose()
        shift = rest + BodyPose(forward=pose.forward, right=pose.right)
        lifted = shift + BodyPose(head_pitch=pose.head_pitch)
        shifted = bool(pose.forward or pose.right)
        frames = []
        if shifted:
            frames.append(('Shift forward {:g}, right {:+g}'.format(pose.forward, pose.right), 'Shift', shift,
                           cls.MOVE_SECONDS, cls.PAUSE_SECONDS))
        if pose.head_pitch:
            frames.append(('Lift the head {:g}'.format(pose.head_pitch), 'Lift', lifted, cls.STEP_SECONDS, cls.PAUSE_SECONDS))
        frames.append((cls.look_label(name, pose, sign, reasons), 'look {:+g}'.format(sign * look_degrees(pose)),
                       pose, cls.MOVE_SECONDS, cls.HOLD_SECONDS))
        frames.append(('Back', 'Back', lifted, cls.MOVE_SECONDS, cls.PAUSE_SECONDS))
        if pose.head_pitch:
            frames.append(('Lower the head', 'Lower', shift, cls.STEP_SECONDS, cls.PAUSE_SECONDS))
        if shifted:
            frames.append(('Unshift', 'Back', rest, cls.MOVE_SECONDS, cls.PAUSE_SECONDS))
        return frames

    def keyframes(self):
        return list(self.plan(self.robot))

    @staticmethod
    def look_label(name, pose, sign, reasons):
        from .bodylimits import describe_reasons, look_degrees
        look = look_degrees(pose)
        parts = ['body yaw {:+g}'.format(pose.yaw)] if pose.yaw else []
        parts.append('head {:+g}'.format(pose.head_yaw))
        if pose.head_pitch:
            parts.append('head pitch {:+g}'.format(pose.head_pitch))
        side = 'right' if sign > 0 else 'left'
        sensor = ('{:g} short of straight back'.format(90 - look) if look < 90 else
                  '{:g} past straight back'.format(look - 90) if look > 90 else 'straight back')
        return '{}: {}: camera {:g} {}, {} sensor {} (limit: {})'.format(
            name, ', '.join(parts), look, side, side, sensor, describe_reasons(reasons, 1))


class DancingNavigator(PoseNavigator):
    """Dancing to a beat with the feet planted: a bar of standing still (to line up a video), then
    sections of body, head and tail moves at TEMPO beats a minute. Each move is a wave: (field,
    amplitude, beats per wave, phase as a fraction of a wave, shape). 'sin' swings both ways;
    'dip' goes to -amplitude and back once a wave (a bounce on the beat). Each section eases in over
    its first beat and out over its last, so the moves never jump."""
    name = 'Dancing Navigator'
    TEMPO = 100
    BEATS_PER_BAR = 4
    SECTIONS = (
        # label, short label, bars, moves
        ('Bounce', 'Bounce', 2, (('up', 10, 1, 0, 'dip'), ('head_pitch', 10, 1, 0, 'dip'),
                                  ('tail_end', 15, 2, 0, 'sin'))),
        ('Sway', 'Sway', 4, (('right', 15, 2, 0, 'sin'), ('roll', 6, 2, 0, 'sin'),
                              ('head_yaw', -15, 2, 0, 'sin'), ('tail_end', -30, 2, 0, 'sin'),
                              ('up', 5, 1, 0, 'dip'))),
        ('Twist', 'Twist', 4, (('yaw', 10, 2, 0, 'sin'), ('head_yaw', -25, 2, 0, 'sin'),
                                ('tail_base', 20, 1, 0, 'sin'))),
        ('Nod and wag', 'Wag', 2, (('head_pitch', 15, 1, 0, 'sin'), ('tail_base', 30, 1, 0, 'sin'),
                                    ('tail_end', -30, 1, 0.25, 'sin'), ('up', 6, 1, 0, 'dip'))),
        ('Circles', 'Circle', 4, (('forward', 15, 4, 0.25, 'sin'), ('right', 15, 4, 0, 'sin'),
                                   ('pitch', 4, 4, 0.25, 'sin'), ('roll', 4, 4, 0, 'sin'),
                                   ('head_yaw', 15, 4, 0, 'sin'), ('tail_end', -25, 4, 0, 'sin'))),
        ('Big finish', 'Finish', 4, (('up', 12, 1, 0, 'dip'), ('right', 15, 2, 0, 'sin'),
                                      ('roll', 6, 2, 0, 'sin'), ('head_pitch', 12, 1, 0, 'dip'),
                                      ('head_yaw', -20, 2, 0, 'sin'), ('tail_base', 30, 1, 0, 'sin'),
                                      ('tail_end', -30, 2, 0, 'sin'))),
    )

    def __init__(self, robot):
        super().__init__(robot)
        self.beat_cycles = 60.0 / self.TEMPO * 1000 / robot.CYCLE_TIME_MS
        self.count_in = st_round(self.beat_cycles * self.BEATS_PER_BAR)

    def pose_at(self, cycle):
        if cycle < self.count_in:
            return BodyPose(), 'Count in', 'Count', None
        beat = (cycle - self.count_in) / self.beat_cycles
        for label, short_label, bars, moves in self.SECTIONS:
            beats = bars * self.BEATS_PER_BAR
            if beat < beats:
                envelope = ease(beat) * ease(beats - beat)
                values = {}
                for field, amplitude, wave_beats, phase, shape in moves:
                    angle = 2 * math.pi * (beat / wave_beats + phase)
                    wave = math.sin(angle) if shape == 'sin' else -(1 - math.cos(angle)) / 2
                    values[field] = values.get(field, 0) + amplitude * wave * envelope
                return BodyPose(**values), label, short_label, None
            beat -= beats
        return None


# Mission names sent by the URC in MISSION-STARTED packets.
MISSIONS = {
    'Wander': RandomWalkNavigator,
    'Quick Trip': QuickTripNavigator,
    'Simple': SimpleNavigator,
    'Straight': StraightNavigator,
    'Sidestep': SidestepNavigator,
    'Lidar Scan': LidarScanNavigator,
    'Stretching': StretchingNavigator,
    'Range Sweep': RangeSweepNavigator,
    'Limit Sweep': LimitSweepNavigator,
    'Look Limits': LookLimitsNavigator,
    'Dancing': DancingNavigator,
}


# What the URC shows (it asks with MISSION-CATEGORIES, then MISSION-LIST for a
# category): categories in display order, each with an accent colour (RRGGBB)
# and a description, and their missions. A mission may name a run screen on
# the URC ("screen"); without one the URC uses Roz's radar / map / body.
MISSION_CATEGORIES = [
    {'name': 'Normal', 'accent': '2196F3',
     'desc': "Roz's walking missions. Each starts paused: tap the run screen to go.",
     'missions': ['Wander', 'Quick Trip']},
    {'name': 'Tests', 'accent': '26A69A',
     'desc': 'Bench tests, for checking the gait, the IMU and the sensors.',
     'missions': ['Straight', 'Simple', 'Sidestep', 'Lidar Scan']},
    {'name': 'IK Tests', 'accent': 'AB47BC',
     'desc': 'Standing poses with the feet planted, through the body IK: safe on the bench.',
     'missions': ['Stretching', 'Range Sweep', 'Limit Sweep', 'Look Limits', 'Dancing']},
    {'name': 'Dances', 'accent': 'FF7043',
     'desc': 'Dances to songs, which the phone plays (the web URC). Tap the run screen to start the song and the dance together.',
     'missions': ["I'm Roz"]},
]

MISSION_DESCRIPTIONS = {
    'Wander': 'Wanders forwards, veering away from obstacles at the sides and turning in place at '
              'ones in front, for as long as you let it.',
    'Quick Trip': 'Walks 4.63 m along its starting heading, turns around, and walks back to the start.',
    'Simple': 'Turns in place: handy for checking the gait and the IMU.',
    'Straight': 'Walks straight ahead, ramping up to full speed.',
    'Sidestep': 'Steps sideways at the escape speed, to check which way positive side speed moves '
                'the body.',
    'Lidar Scan': 'Stands, then shifts the body forward and turns the head to one side, ready to '
                  'scan. Unfinished: it stops once the body has shifted.',
    'Stretching': 'A slow stretch with the feet planted: bow, back stretch, twists, leans, crouch '
                  'and rise, a nod, and a tail shake.',
    'Range Sweep': 'Moves each body, head and tail axis to both ends of its range and back, one at '
                   'a time, holding at each end.',
    'Limit Sweep': 'Moves each body axis all the way to the end of its range in the IK, then a crouch '
                   'with pitch and a shift with roll, holding at each end: slowly, to watch for slips.',
    'Look Limits': 'How far Roz can look to each side: the head alone, then with the body twisted, then with '
                   'the front foot on that side stepped back out of the head\'s way and the body twisted, '
                   'holding at each, for the front camera and for pointing a side sensor back over the shoulder.',
    "I'm Roz": "Dances to Jon's song I'm Roz (about a minute), played by the phone: head bobs, tail wags, lizard "
               'push-ups, and in the breakdown a front leg lifted and waved.',
    'Dancing': 'Dances to 100 beats a minute with the feet planted: bounce, sway, twist, wag, '
               'circles and a big finish.',
}


def categories_packet():
    """The answer to MISSION-CATEGORIES."""
    return {'type': 'categories', 'list': [
        {'name': c['name'], 'accent': c['accent'], 'count': len(c['missions']), 'desc': c['desc']}
        for c in MISSION_CATEGORIES]}


def missions_packet(category):
    """The answer to MISSION-LIST for `category` (an empty list if there's no such category)."""
    names = next((c['missions'] for c in MISSION_CATEGORIES if c['name'] == category), [])
    return {'type': 'missions', 'cat': category,
            'list': [{'name': n, 'desc': MISSION_DESCRIPTIONS.get(n, '')} for n in names if n in MISSIONS]}


# The dances (roz/dances.py) build on the IK tests' classes above, and add themselves to MISSIONS.
from . import dances   # noqa: E402,F401
