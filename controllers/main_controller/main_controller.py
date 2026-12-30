"""PeraBots 2026 autonomous two-wheel robot controller."""

from controller import Robot, Camera
from collections import deque
from functools import lru_cache
import heapq
import math


# Robot configuration
TIME_STEP = 32
WHEEL_RADIUS = 0.020
WHEEL_HALF_TRACK = 0.032
MAX_SENSOR_RANGE = 0.350
MAX_WHEEL_SPEED = 24.0


# Section 1: obstacle navigation
GOAL_DX = -2.095
GOAL_DY = 1.150


S1_CRUISE_SPEED = 5.8
S1_CRUISE_MEDIUM = 6.6
S1_CRUISE_FAST = 8.0
S1_WALL_SPEED = 4.6
S1_TURN_SPEED = 3.8
S1_K_HEADING = 2.4
S1_K_SIDE = 18.0

S1_FRONT_BLOCK = 0.135
S1_DIAG_BLOCK = 0.105
S1_FRONT_HARD = 0.072
S1_SIDE_TARGET = 0.095
S1_LEAVE_FRONT_CLEAR = 0.200
S1_LEAVE_DIAG_CLEAR = 0.145


S1_ESCAPE_FRONT = 0.080
S1_ESCAPE_DIAG = 0.055
S1_ESCAPE_SIDE_HARD = 0.018
S1_ESCAPE_TURN_SPEED = 3.2
S1_ESCAPE_CLEAR_FRONT = 0.120
S1_ESCAPE_CLEAR_DIAG = 0.080
S1_ESCAPE_CLEAR_STEPS = 2
S1_ESCAPE_BACKOFF_SPEED = 2.6
S1_ESCAPE_BACKOFF_DISTANCE = 0.055
S1_ESCAPE_BACKOFF_MAX_TIME = 0.55
S1_ESCAPE_REAR_START = 0.090
S1_ESCAPE_REAR_HARD = 0.055
S1_ESCAPE_PIVOT_MIN_TIME = 0.12
S1_ESCAPE_PIVOT_MAX_TIME = 0.95
S1_ESCAPE_MAX_CYCLES = 3


SETTLE_TIME = 0.0
S1_MIN_WALL_TIME = 0.8
S1_MAX_WALL_TIME = 6.0
S1_PROGRESS_MARGIN = 0.045


S1_MLINE_BAND = 0.060
S1_MLINE_PROGRESS = 0.055
S1_STUCK_WINDOW = 1.4
S1_STUCK_DISTANCE = 0.012
S1_RECOVERY_TIME = 0.75


S1_FAST_DANGER_FRONT = 0.095
S1_FAST_DANGER_DIAG = 0.065
S1_FAST_DANGER_FRONT_HARD = 0.060
S1_FAST_DANGER_DIAG_HARD = 0.010


S1_SWEEP_GOAL_SIDE = 0.075
S1_SWEEP_SIDE_ASYMMETRY = 0.045
S1_SWEEP_WALL_SIDE = 0.095
S1_SWEEP_WALL_DIAG = 0.115
S1_SWEEP_WALL_FRONT = 0.165
S1_SWEEP_WALL_DIAG_HARD = 0.045
S1_FAST_WALL_ESCALATE_TIME = 4.2
S1_FAST_WALL_MIN_PROGRESS = 0.020
S1_ROBUST_RETURN_TIME = 1.20
S1_ROBUST_RETURN_DISTANCE = 0.120
S1_ROBUST_RETURN_FRONT = 0.220
S1_ROBUST_RETURN_DIAG = 0.155


S1_LOOP_SAMPLE_DISTANCE = 0.060
S1_LOOP_REVISIT_RADIUS = 0.100
S1_LOOP_MIN_PATH = 0.55
S1_LOOP_MIN_TIME = 5.0
S1_LOOP_MIN_GOAL_PROGRESS = 0.080
S1_LOOP_COOLDOWN = 4.0
S1_LOOP_BACKOFF_DISTANCE = 0.085
S1_LOOP_PIVOT_MIN_TIME = 0.28
S1_LOOP_CLEAR_STEPS = 3


S1_MAP_RES = 0.055
S1_MAP_XMIN, S1_MAP_XMAX = -2.85, 0.65
S1_MAP_YMIN, S1_MAP_YMAX = -0.65, 1.85
S1_MAP_WIDTH = int(math.ceil((S1_MAP_XMAX - S1_MAP_XMIN) / S1_MAP_RES))
S1_MAP_HEIGHT = int(math.ceil((S1_MAP_YMAX - S1_MAP_YMIN) / S1_MAP_RES))
S1_MAP_PLAN_INTERVAL = 0.65
S1_MAP_LOOKAHEAD = 0.25
S1_MAP_UNKNOWN_COST = 2.0
S1_MAP_REVISIT_COST = 0.16
S1_MAP_OBSTACLE_INFLATION = 0.074
S1_MAP_GOAL_DISABLE_DISTANCE = 0.28
S1_MAP_CORNER_LEAVE_HEADING = math.radians(37.0)


S1_MAP_REPLAN_ACTIVE = 5.0
S1_MAP_REPLAN_MIN_INTERVAL = 0.80
S1_MAP_REPLAN_IDLE = 0.90

S1_MAP_ACTIVATE_FRONT = 0.240
S1_MAP_ACTIVATE_DIAG = 0.180
S1_MAP_RELEASE_FRONT = 0.285
S1_MAP_RELEASE_DIAG = 0.220
S1_MAP_RELEASE_SIDE = 0.110
S1_MAP_RELEASE_TURN_SIDE = 0.160
S1_MAP_RELEASE_CHECK_DISTANCE = 0.32
S1_MAP_RELEASE_CHECK_HALF_WIDTH = 0.060
S1_MAP_ROUTE_CHECK_CELLS = 7
S1_MAP_ROUTE_LOOKAHEAD = 0.180
S1_MAP_ROUTE_MAX_ERROR = 0.235
S1_MAP_COMMIT_MIN_DISTANCE = 0.210
S1_MAP_RELEASE_CLEAR_TIME = 0.80
S1_MAP_RECOVERY_HOT_RADIUS = 0.140
S1_MAP_RECOVERY_HOT_AGE = 17.0
S1_REPEATED_CORNER_RADIUS = 0.145
S1_REPEATED_CORNER_AGE = 13.0
S1_REPEATED_CORNER_ESCALATE = 2
S1_RECOVERY_SOFT_HOLD = 0.85


S1_GOAL_RED_ACCEPT_RADIUS = 0.30
S1_SCAN_COOLDOWN = 11.0
S1_SCAN_SPEED = 4.3
S1_SCAN_MAX_TIME = 4.2
S1_SCAN_PENDING_MAX_AGE = 12.0
S1_SCAN_PENDING_MAX_TRAVEL = 0.40
S1_SCAN_PENDING_GOAL_GAIN = 0.13
S1_SCAN_ROUTE_PROGRESS_GRACE = 1.65
S1_SCAN_SAMPLE_ANGLE = math.radians(12.0)
S1_SCAN_STAGE_FRONT = 0.145
S1_SCAN_STAGE_DIAG = 0.105
S1_SCAN_STAGE_SIDE = 0.092
S1_SCAN_STAGE_REAR = 0.115
S1_SCAN_PATH_FRONT = 0.235
S1_SCAN_PATH_DIAG = 0.135
S1_SCAN_PATH_SIDE = 0.075
S1_SCAN_ADVANCE_DISTANCE = 0.145
S1_SCAN_ADVANCE_SPEED = 3.6
S1_SCAN_ALIGN_TOL = math.radians(9.0)
S1_SCAN_PIVOT_HARD = 0.038


# Section 2: maze exploration
MAZE_COLS = 9
MAZE_ROWS = 4
CELL_PITCH = 0.250


KNOWN_END_CELL = (MAZE_COLS - 1, MAZE_ROWS - 1)
ENDGAME_REMAINING_CELLS = 8
ENDGAME_START_VISITED = MAZE_COLS * MAZE_ROWS - ENDGAME_REMAINING_CELLS


MIDGAME_END_BIAS_START_VISITED = 20
MIDGAME_END_BIAS_STOP_VISITED = ENDGAME_START_VISITED


FRONTIER_TURN_90_COST = 0.20
FRONTIER_UTURN_COST = 0.35
FRONTIER_LOOKAHEAD_WEIGHT = 0.55
FRONTIER_END_WEIGHT_MAX = 0.85
FRONTIER_SWITCH_MARGIN = 6.00
FRONTIER_SHORTCUT_MIN_SAVING = 1


FRONTIER_DEBT_MIN_RETURN = 2
FRONTIER_DEBT_MIN_AGE = max(3, int(round(math.sqrt(MAZE_COLS * MAZE_ROWS) - 1)))


FRONTIER_DEBT_AGE_WEIGHT = 0.65
FRONTIER_DEBT_RETURN_WEIGHT = 2.0
FRONTIER_DEBT_SWEEP_WEIGHT = 0.10
FRONTIER_DEBT_SWITCH_COST = FRONTIER_UTURN_COST
FRONTIER_DEBT_PRESSURE_TRIGGER = 1.0
FRONTIER_DEBT_PROBE_BUDGET = max(2, int(round(math.sqrt(MAZE_COLS * MAZE_ROWS) / 2.0)))


COLUMN_CHECKPOINT_MIN_AGE = MAZE_ROWS
COLUMN_CHECKPOINT_MAX_RETURN = MAZE_ROWS
COLUMN_CHECKPOINT_SAME_COL_RETURN = max(1, MAZE_ROWS // 2)
COLUMN_ENDGAME_BIAS = 0.28
COLUMN_ENDGAME_NEXT_WEIGHT = 0.55
COLUMN_ENDGAME_TERMINAL_WEIGHT = 0.12


GRAPH_TOUR_MAX_PARENTS = 9
GRAPH_CHECKPOINT_MIN_GAIN = 1.60
GRAPH_CHECKPOINT_UNSEEN_PENALTY = 0.25
GRAPH_REGION_EXPOSURE_WEIGHT = 2.15
GRAPH_ENDGAME_SWITCH_MARGIN = 1.25


STARTUP_TRANSITION_NEAR = 0.145
STARTUP_TRANSITION_FAR = 0.280


DIR_E, DIR_N, DIR_W, DIR_S = 0, 1, 2, 3
DIR_NAMES = ("E", "N", "W", "S")
DIR_DC = (1, 0, -1, 0)
DIR_DR = (0, 1, 0, -1)
DIR_YAW = (0.0, math.pi / 2.0, math.pi, -math.pi / 2.0)

MAZE_TURN_MAX = 10.5
MAZE_TURN_MIN = 1.4
MAZE_K_TURN = 8.8
MAZE_TURN_TOL = math.radians(1.8)
MAZE_TURN_STABLE_STEPS = 1


MAZE_SPEED_DISCOVERY_TRANSIT = 21.0
MAZE_SPEED_DESCEND = 17.0
MAZE_SPEED_BACKTRACK = 24.0
MAZE_SPEED_ROUTE = 24.0
MAZE_SPEED_REVERSE_DISCOVERY = 17.0
MAZE_SPEED_REVERSE_KNOWN = 24.0
MAZE_SPEED_PASS_DISCOVERY = 21.0
MAZE_SPEED_PASS_KNOWN = 24.0
MAZE_DISCOVERY_BLEND_START = 0.110
MAZE_SLOW_SPEED = 4.2
MAZE_K_HEADING = 3.4
MAZE_K_CENTER = 12.0
MAZE_SIDE_TARGET = 0.099
MAZE_FINAL_SLOW_DIST = 0.050
MAZE_MOVE_TOL = 0.004


MAZE_FRONT_WALL_THRESHOLD = 0.165
MAZE_SIDE_WALL_THRESHOLD = 0.165
MAZE_REAR_WALL_THRESHOLD = 0.165


MAZE_ROLL_FRONT_WALL_THRESHOLD = 0.205
MAZE_FRONT_CONTRADICTION_HARD = 0.035
MAZE_REAR_CONTRADICTION_HARD = 0.035


MAZE_REAR_BRAKE_THRESHOLD = 0.210
MAZE_REAR_HARD_STOP = 0.050


ENTRY_TO_FIRST_CENTER = 0.118
ENTRY_LEAVE_RED_SPEED = 10.0
ENTRY_CENTER_CRUISE_SPEED = 12.0
ENTRY_CENTER_FINAL_SPEED = 4.2
ENTRY_CENTER_BLEND_START = 0.060
ENTRY_CENTER_FINAL_ZONE = 0.025
CELL_SETTLE_TIME = 0.032


MAZE_ROLL_SCAN_START = 0.080
MAZE_ROLL_SCAN_COMMIT = 0.048
MAZE_ROLL_SCAN_MIN_SAMPLES = 3
MAZE_ROLL_BRAKE_SPEED = 4.2
MAZE_UNKNOWN_SCAN_SPEED_CEILING = 18.0


MAZE_DEADEND_CENTER_SPEED = 0.8


MAZE_BOUNCE_MIN_START_REMAINING = 0.034
MAZE_BOUNCE_BRAKE_STEP = 2.40
MAZE_BOUNCE_RETURN_MAX = 21.0
MAZE_BOUNCE_RETURN_RAMP_TIME = 0.34
MAZE_BOUNCE_RETURN_SLOW_DIST = 0.050


MAZE_CORNER_MIN_RADIUS = 0.032
MAZE_CORNER_MAX_RADIUS = 0.050
MAZE_CORNER_OUTER_MAX = 19.0
MAZE_CORNER_OUTER_MAX_KNOWN = 21.5
MAZE_CORNER_OUTER_MIN = 6.2
MAZE_CORNER_SLOW_ANGLE = math.radians(12.0)


MAZE_CORNER_SLOW_ANGLE_FAST = math.radians(24.0)
MAZE_CORNER_TOL = math.radians(2.2)


MAZE_CORNER_CROSS_WINDOW = math.radians(30.0)
MAZE_CORNER_EXIT_SPEED = 19.0
MAZE_CORNER_EXIT_SPEED_KNOWN = 21.5


MAZE_REVERSAL_BRAKE_STEP = 1.60
MAZE_REVERSE_LAUNCH_SPEED = 4.0
MAZE_REVERSE_RAMP_TIME_DISCOVERY = 0.30
MAZE_REVERSE_RAMP_TIME_KNOWN = 0.42


MAZE_HANDOVER_HIGH_SPEED = 6.0
MAZE_HANDOVER_DIRECT_PITCH = math.radians(5.0)
MAZE_HANDOVER_QUICK_SPEED = 4.0
MAZE_HANDOVER_QUICK_RAMP = 0.16
MAZE_FORWARD_HIGH_RAMP = 0.30
MAZE_REVERSAL_PITCH_READY = math.radians(7.0)
MAZE_TIP_SOFT = math.radians(10.0)
MAZE_TIP_MED = math.radians(16.0)
MAZE_TIP_HARD = math.radians(25.0)


# Device initialization
robot = Robot()

left_motor = robot.getDevice("left_wheel_motor")
right_motor = robot.getDevice("right_wheel_motor")
left_motor.setPosition(float("inf"))
right_motor.setPosition(float("inf"))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)


last_cmd_left = 0.0
last_cmd_right = 0.0

left_encoder = robot.getDevice("left_wheel_sensor")
right_encoder = robot.getDevice("right_wheel_sensor")
left_encoder.enable(TIME_STEP)
right_encoder.enable(TIME_STEP)

imu = robot.getDevice("imu")
imu.enable(TIME_STEP)

sensor_names = [
    "ds_front_left", "ds_front", "ds_front_right",
    "ds_left", "ds_right", "ds_rear"
]
sensors = {}
for name in sensor_names:
    sensors[name] = robot.getDevice(name)
    sensors[name].enable(TIME_STEP)

floor_camera = robot.getDevice("floor_camera")
floor_camera.enable(TIME_STEP)

led_blue = robot.getDevice("led_blue")
led_green = robot.getDevice("led_green")
led_blue.set(0)
led_green.set(0)


# Shared helpers
def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def central_average_rgb(camera):
    image = camera.getImage()
    if image is None:
        return 0.0, 0.0, 0.0

    width = camera.getWidth()
    height = camera.getHeight()
    x0, x1 = width // 4, width - width // 4
    y0, y1 = height // 4, height - height // 4

    sr = sg = sb = n = 0
    for yy in range(y0, y1):
        for xx in range(x0, x1):
            sr += Camera.imageGetRed(image, width, xx, yy)
            sg += Camera.imageGetGreen(image, width, xx, yy)
            sb += Camera.imageGetBlue(image, width, xx, yy)
            n += 1
    if n == 0:
        return 0.0, 0.0, 0.0
    return sr / n, sg / n, sb / n


def classify_floor_colour(r, g, b):
    maximum = max(r, g, b)
    minimum = min(r, g, b)
    saturation = 0.0 if maximum < 1.0 else (maximum - minimum) / maximum


    if saturation > 0.55:
        if r == maximum and r > 32 and r > 1.7 * max(g, b):
            return "RED"
        if g == maximum and g > 30 and g > 1.7 * max(r, b):
            return "GREEN"
        if b == maximum and b > 30 and b > 1.7 * max(r, g):
            return "BLUE"

    if maximum > 85 and saturation < 0.25:
        return "WHITE"
    if maximum < 32 and saturation < 0.35:
        return "BLACK"
    return "OTHER"


def set_wheels(left, right):
    global last_cmd_left, last_cmd_right
    left_cmd = clamp(left, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
    right_cmd = clamp(right, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED)
    left_motor.setVelocity(left_cmd)
    right_motor.setVelocity(right_cmd)
    last_cmd_left = left_cmd
    last_cmd_right = right_cmd


def approach_zero(value, step):
    if value > step:
        return value - step
    if value < -step:
        return value + step
    return 0.0


def steering_preserving_base(requested_speed, correction):

    return max(0.0, min(requested_speed, MAX_WHEEL_SPEED - abs(correction)))


def discovery_speed_for_remaining(remaining):

    if remaining >= MAZE_DISCOVERY_BLEND_START:
        return MAZE_SPEED_DISCOVERY_TRANSIT
    if remaining <= MAZE_ROLL_SCAN_START:
        return MAZE_SPEED_DESCEND
    span = max(1e-6, MAZE_DISCOVERY_BLEND_START - MAZE_ROLL_SCAN_START)
    alpha = clamp((remaining - MAZE_ROLL_SCAN_START) / span, 0.0, 1.0)
    return MAZE_SPEED_DESCEND + alpha * (
        MAZE_SPEED_DISCOVERY_TRANSIT - MAZE_SPEED_DESCEND
    )


def rolling_scan_sample_budget_cap(remaining):

    if roll_scan_done or remaining > MAZE_ROLL_SCAN_START:
        return MAX_WHEEL_SPEED

    needed = max(0, MAZE_ROLL_SCAN_MIN_SAMPLES - len(roll_scan_samples))
    if needed == 0:
        return MAX_WHEEL_SPEED


    usable = max(0.0, remaining - 0.018)
    if usable <= 0.0:
        return MAZE_ROLL_BRAKE_SPEED

    dt = TIME_STEP / 1000.0
    max_step = usable / needed
    max_omega = max_step / max(1e-6, WHEEL_RADIUS * dt)
    return clamp(max_omega, MAZE_ROLL_BRAKE_SPEED, MAX_WHEEL_SPEED)


def adaptive_discovery_speed(remaining, heading_error, d_side_l, d_side_r, d_travel):

    base = discovery_speed_for_remaining(remaining)


    if remaining > MAZE_ROLL_SCAN_START:
        return base


    scan_ceiling = min(MAZE_UNKNOWN_SCAN_SPEED_CEILING, MAX_WHEEL_SPEED)
    if len(roll_scan_samples) >= MAZE_ROLL_SCAN_MIN_SAMPLES:
        requested = scan_ceiling
    else:
        stable_cap = maze_safe_speed_cap(
            scan_ceiling, heading_error, d_side_l, d_side_r, d_travel
        )
        requested = (
            scan_ceiling if stable_cap >= 17.8 else MAZE_SPEED_DESCEND
        )

    return min(requested, rolling_scan_sample_budget_cap(remaining))


def action_is_translation_reversal(action, travel_direction):

    return (
        action is not None and action[0] == "MOVE" and
        action[1] == ((travel_direction + 2) % 4)
    )


def anticipatory_reversal_speed(remaining):

    span = max(1e-6, MAZE_ROLL_SCAN_COMMIT - MAZE_MOVE_TOL)
    alpha = clamp((remaining - MAZE_MOVE_TOL) / span, 0.0, 1.0)
    return MAZE_DEADEND_CENTER_SPEED + alpha * (
        MAZE_SPEED_DESCEND - MAZE_DEADEND_CENTER_SPEED
    )


def maze_segment_ceiling(kind):

    return MAZE_SPEED_DISCOVERY_TRANSIT if kind == "DESCEND" else MAX_WHEEL_SPEED


def maze_safe_speed_cap(requested_speed, heading_error, d_side_l, d_side_r, d_ahead):


    cap = requested_speed
    side_min = min(d_side_l, d_side_r)


    if side_min < 0.055:
        cap = min(cap, 7.0)
    elif side_min < 0.070:
        cap = min(cap, 9.0)
    elif side_min < 0.082:
        cap = min(cap, 11.5)
    elif side_min < 0.090:
        cap = min(cap, 14.0)
    elif side_min < 0.094:
        cap = min(cap, 16.0)


    aerr = abs(heading_error)
    if aerr > math.radians(7.0):
        cap = min(cap, 9.0)
    elif aerr > math.radians(4.0):
        cap = min(cap, 12.0)
    elif aerr > math.radians(2.5):
        cap = min(cap, 15.0)
    elif aerr > math.radians(1.5):
        cap = min(cap, 17.0)


    if d_ahead < 0.090:
        cap = min(cap, 7.5)
    elif d_ahead < 0.125:
        cap = min(cap, 10.0)
    elif d_ahead < 0.160:
        cap = min(cap, 13.0)
    elif d_ahead < 0.200:
        cap = min(cap, 15.5)
    elif d_ahead < 0.240:
        cap = min(cap, 17.0)
    return cap


def maze_pitch_stability_cap(requested_speed, pitch, pitch_rate):


    cap = requested_speed
    ap = abs(pitch)
    apr = abs(pitch_rate)

    if ap >= math.radians(18.0):
        cap = min(cap, 1.0)
    elif ap >= math.radians(12.0):
        cap = min(cap, 4.0)
    elif ap >= math.radians(7.0):
        cap = min(cap, 8.0)

    if apr >= math.radians(100.0):
        cap = min(cap, 6.0)
    elif apr >= math.radians(65.0):
        cap = min(cap, 10.0)
    elif apr >= math.radians(40.0):
        cap = min(cap, 14.0)
    return cap


def turn_in_place(left_turn, speed=S1_TURN_SPEED):
    if left_turn:
        set_wheels(-speed, speed)
    else:
        set_wheels(speed, -speed)


def s1_clearance_danger(d_f, d_fl, d_fr, d_l, d_r):


    return (
        d_f < S1_ESCAPE_FRONT or
        d_fl < S1_ESCAPE_DIAG or
        d_fr < S1_ESCAPE_DIAG or
        d_l < S1_ESCAPE_SIDE_HARD or
        d_r < S1_ESCAPE_SIDE_HARD
    )


def s1_choose_escape_left(d_f, d_fl, d_fr, d_l, d_r):


    if d_fl < S1_ESCAPE_DIAG and d_fr >= S1_ESCAPE_DIAG:
        return False
    if d_fr < S1_ESCAPE_DIAG and d_fl >= S1_ESCAPE_DIAG:
        return True
    if d_l < S1_ESCAPE_SIDE_HARD and d_r >= S1_ESCAPE_SIDE_HARD:
        return False
    if d_r < S1_ESCAPE_SIDE_HARD and d_l >= S1_ESCAPE_SIDE_HARD:
        return True

    open_left = 0.65 * d_l + 0.35 * d_fl
    open_right = 0.65 * d_r + 0.35 * d_fr
    return open_left >= open_right


def s1_escape_front_clear(d_f, d_fl, d_fr):
    return (
        d_f > S1_ESCAPE_CLEAR_FRONT and
        d_fl > S1_ESCAPE_CLEAR_DIAG and
        d_fr > S1_ESCAPE_CLEAR_DIAG
    )


def s1_fast_needs_robust(d_f, d_fl, d_fr):


    corner = min(d_fl, d_fr)
    return (
        d_f < S1_FAST_DANGER_FRONT_HARD or
        (d_f < S1_FAST_DANGER_FRONT and corner < S1_FAST_DANGER_DIAG) or
        (d_fl < 0.050 and d_fr < 0.050) or
        corner < S1_FAST_DANGER_DIAG_HARD
    )


def s1_goal_side_sweep_risk(d_l, d_r, heading_error):


    return (
        (d_l < S1_SWEEP_GOAL_SIDE and
         d_r > d_l + S1_SWEEP_SIDE_ASYMMETRY and
         heading_error > math.radians(4.0))
        or
        (d_r < S1_SWEEP_GOAL_SIDE and
         d_l > d_r + S1_SWEEP_SIDE_ASYMMETRY and
         heading_error < -math.radians(4.0))
    )


def s1_wall_corner_sweep_risk(d_f, d_fl, d_fr, d_l, d_r):


    left_corner = d_l < S1_SWEEP_WALL_SIDE and d_fl < S1_SWEEP_WALL_DIAG
    right_corner = d_r < S1_SWEEP_WALL_SIDE and d_fr < S1_SWEEP_WALL_DIAG
    return (
        min(d_fl, d_fr) < S1_SWEEP_WALL_DIAG_HARD
        or (d_f < S1_SWEEP_WALL_FRONT and (left_corner or right_corner))
    )


def encoder_distance_from(start_l, start_r, current_l, current_r):
    return WHEEL_RADIUS * 0.5 * (
        abs(current_l - start_l) + abs(current_r - start_r)
    )


def signed_forward_distance_from(start_l, start_r, current_l, current_r):
    return WHEEL_RADIUS * 0.5 * (
        (current_l - start_l) + (current_r - start_r)
    )


def s1_distance_to_goal(x, y):
    return math.hypot(GOAL_DX - x, GOAL_DY - y)


def s1_goal_heading(x, y):
    return math.atan2(GOAL_DY - y, GOAL_DX - x)


def s1_mline_cross_track(x, y):

    length = math.hypot(GOAL_DX, GOAL_DY)
    if length < 1e-9:
        return 0.0
    return (GOAL_DX * y - GOAL_DY * x) / length


def s1_find_loop_revisit(trace, x, y, goal_distance, path_distance, now):


    for px, py, old_goal, old_path, old_time in trace:
        if path_distance - old_path < S1_LOOP_MIN_PATH:
            continue
        if now - old_time < S1_LOOP_MIN_TIME:
            continue
        if math.hypot(x - px, y - py) > S1_LOOP_REVISIT_RADIUS:
            continue
        goal_gain = old_goal - goal_distance
        if goal_gain < S1_LOOP_MIN_GOAL_PROGRESS:
            return (px, py, old_goal, old_path, old_time, goal_gain)
    return None


S1_SENSOR_GEOMETRY = (
    (0.041, 0.000, 0.000),
    (0.036, 0.018, 0.558505),
    (0.036, -0.018, -0.558505),
    (0.005, 0.026, math.pi/2),
    (0.005, -0.026, -math.pi/2),
    (-0.041, 0.000, math.pi),
)


def s1_map_cell(x, y):
    c = int(math.floor((x - S1_MAP_XMIN) / S1_MAP_RES))
    r = int(math.floor((y - S1_MAP_YMIN) / S1_MAP_RES))
    if 0 <= c < S1_MAP_WIDTH and 0 <= r < S1_MAP_HEIGHT:
        return c, r
    return None


def s1_map_xy(cell):
    return (S1_MAP_XMIN + (cell[0] + 0.5)*S1_MAP_RES,
            S1_MAP_YMIN + (cell[1] + 0.5)*S1_MAP_RES)


def s1_map_trace(a, b):

    x, y = a
    gx, gy = b
    dx, dy = abs(gx - x), abs(gy - y)
    stepx = 1 if x < gx else -1
    stepy = 1 if y < gy else -1
    err = dx - dy
    while True:
        yield (x, y)
        if x == gx and y == gy:
            break
        e2 = 2*err
        if e2 > -dy:
            err -= dy
            x += stepx
        if e2 < dx:
            err += dx
            y += stepy


def s1_map_update(x, y, yaw, ranges):

    pose = s1_map_cell(x, y)
    if pose is None:
        return
    s1_map_visits[pose] = min(50, s1_map_visits.get(pose, 0) + 1)
    co, si = math.cos(yaw), math.sin(yaw)
    for (sx, sy, da), distance in zip(S1_SENSOR_GEOMETRY, ranges):
        ox = x + co*sx - si*sy
        oy = y + si*sx + co*sy
        origin = s1_map_cell(ox, oy)
        if origin is None:
            continue
        dist = min(MAX_SENSOR_RANGE, max(0.0, distance))
        hit = dist < MAX_SENSOR_RANGE - 0.006

        a = yaw + da
        ex = ox + dist*math.cos(a)
        ey = oy + dist*math.sin(a)
        end = s1_map_cell(ex, ey)
        if end is None:
            continue
        cells = list(s1_map_trace(origin, end))
        for c in (cells[:-1] if hit else cells):
            s1_map_odds[c] = max(-6.0, s1_map_odds.get(c, 0.0) - 0.40)
        if hit and dist > 0.025:
            s1_map_odds[end] = min(8.0, s1_map_odds.get(end, 0.0) + 1.8)

    s1_map_odds[pose] = min(-3.0, s1_map_odds.get(pose, 0.0))


def s1_map_blocked():
    blocked = set()
    radius = int(math.ceil(S1_MAP_OBSTACLE_INFLATION / S1_MAP_RES))
    for (cx, cy), logodd in s1_map_odds.items():
        if logodd < 2.0:
            continue
        for dx in range(-radius, radius+1):
            for dy in range(-radius, radius+1):
                if math.hypot(dx,dy)*S1_MAP_RES > S1_MAP_OBSTACLE_INFLATION:
                    continue
                px, py = cx+dx, cy+dy
                if 0 <= px < S1_MAP_WIDTH and 0 <= py < S1_MAP_HEIGHT:
                    blocked.add((px,py))
    return blocked


def s1_map_ray_blocked(start, goal, blocked):
    a, b = s1_map_cell(*start), s1_map_cell(*goal)
    if a is None or b is None:
        return False
    line = list(s1_map_trace(a,b))


    return any(p in blocked for p in line[3:-2])


def s1_map_plan(x, y, gx, gy, now, force=False):
    start = s1_map_cell(x,y)
    goal = s1_map_cell(gx,gy)
    if start is None or goal is None:
        return None
    blocked = s1_map_blocked()
    if not force and not s1_map_ray_blocked((x,y), (gx,gy), blocked):
        return None
    blocked.discard(start)
    blocked.discard(goal)


    hot = []
    for timestamp, rx, ry in s1_map_recovery_points:
        if now - timestamp < S1_MAP_RECOVERY_HOT_AGE:
            rc = s1_map_cell(rx, ry)
            if rc is not None:
                hot.append(rc)
    moves = ((1,0,1.0),(-1,0,1.0),(0,1,1.0),(0,-1,1.0),
             (1,1,1.4142),(-1,1,1.4142),(1,-1,1.4142),(-1,-1,1.4142))
    costs = {start: 0.0}
    prev = {}
    heap = [(math.hypot(start[0]-goal[0], start[1]-goal[1]), 0.0, start)]
    while heap:
        _, g, cell = heapq.heappop(heap)
        if g > costs.get(cell, float('inf')) + 1e-6:
            continue
        if cell == goal:
            break
        for dx,dy,step in moves:
            nxt=(cell[0]+dx,cell[1]+dy)
            if not (0<=nxt[0]<S1_MAP_WIDTH and 0<=nxt[1]<S1_MAP_HEIGHT):
                continue
            if nxt in blocked:
                continue
            if dx and dy and ((cell[0]+dx,cell[1]) in blocked or
                               (cell[0],cell[1]+dy) in blocked):
                continue
            odds=s1_map_odds.get(nxt,0.0)
            unknown_extra = S1_MAP_UNKNOWN_COST if odds > -0.65 else 0.0
            revisit = S1_MAP_REVISIT_COST*min(12,s1_map_visits.get(nxt,0))
            hotspot = 0.0
            for hc in hot:
                dist = math.hypot(nxt[0]-hc[0], nxt[1]-hc[1])*S1_MAP_RES
                if dist < S1_MAP_RECOVERY_HOT_RADIUS:
                    hotspot = max(hotspot, 3.6*(1.0-dist/S1_MAP_RECOVERY_HOT_RADIUS))
            ng=g+step*(1.0+unknown_extra+revisit+hotspot)
            if ng < costs.get(nxt,float('inf')):
                costs[nxt]=ng
                prev[nxt]=cell
                h=math.hypot(nxt[0]-goal[0],nxt[1]-goal[1])
                heapq.heappush(heap,(ng+h,ng,nxt))
    if goal not in costs:
        return None
    route=[]
    c=goal
    while c != start:
        route.append(c)
        c=prev[c]
    route.reverse()
    if not route:
        return None


    steps=max(2,int(S1_MAP_LOOKAHEAD/S1_MAP_RES))
    target=route[min(steps-1,len(route)-1)]
    return (*s1_map_xy(target),len(route),route)


def s1_map_recent_corner_count(x, y, now):

    return sum(1 for t, px, py in s1_map_recovery_points
               if now-t < S1_REPEATED_CORNER_AGE and
               math.hypot(x-px, y-py) < S1_REPEATED_CORNER_RADIUS)


def s1_map_route_target(x, y, now=None):

    global s1_map_route, s1_map_last_advance
    if not s1_map_route:
        return None
    pos = s1_map_cell(x, y)
    if pos is None:
        return None


    window = min(len(s1_map_route), 13)
    nearest = min(range(window), key=lambda i:
                  math.hypot(s1_map_route[i][0]-pos[0],
                             s1_map_route[i][1]-pos[1]))
    error = math.hypot(s1_map_route[nearest][0]-pos[0],
                       s1_map_route[nearest][1]-pos[1])*S1_MAP_RES
    if error > S1_MAP_ROUTE_MAX_ERROR:
        return None
    if nearest:
        s1_map_route = s1_map_route[nearest:]
        if now is not None:
            s1_map_last_advance = now

    index = min(len(s1_map_route)-1,
                max(1, round(S1_MAP_ROUTE_LOOKAHEAD/S1_MAP_RES))-1)
    return s1_map_xy(s1_map_route[index])


def s1_map_release_turn_and_corridor_clear(x, y, yaw, goal_heading,
                                            d_f, d_fl, d_fr, d_l, d_r,
                                            blocked_map):


    if not (d_f > S1_MAP_RELEASE_FRONT and
            d_fl > S1_MAP_RELEASE_DIAG and
            d_fr > S1_MAP_RELEASE_DIAG and
            min(d_l, d_r) > S1_MAP_RELEASE_SIDE):
        return False
    err = wrap_pi(goal_heading - yaw)
    if err > math.radians(12) and d_l <= S1_MAP_RELEASE_TURN_SIDE:
        return False
    if err < -math.radians(12) and d_r <= S1_MAP_RELEASE_TURN_SIDE:
        return False
    if abs(err) > math.radians(75):


        return False

    look = min(S1_MAP_RELEASE_CHECK_DISTANCE,
               math.hypot(GOAL_DX-x, GOAL_DY-y))
    nx, ny = -math.sin(goal_heading), math.cos(goal_heading)
    for distance in (0.14, 0.21, 0.28, 0.32):
        if distance > look:
            continue
        px = x + distance*math.cos(goal_heading)
        py = y + distance*math.sin(goal_heading)
        for offset in (-S1_MAP_RELEASE_CHECK_HALF_WIDTH, 0.0,
                       S1_MAP_RELEASE_CHECK_HALF_WIDTH):
            cell = s1_map_cell(px + offset*nx, py + offset*ny)
            if cell is not None and cell in blocked_map:
                return False
    return True


def s1_map_route_forward_blocked(x, y, blocked_map):


    for cell in s1_map_route[2:S1_MAP_ROUTE_CHECK_CELLS]:
        wx, wy = s1_map_xy(cell)
        if math.hypot(wx-x, wy-y) >= 0.115 and cell in blocked_map:
            return True
    return False


def s1_map_navigation_heading(x, y, yaw, now, d_f=None, d_fl=None,
                               d_fr=None, d_l=None, d_r=None, mode=None):


    global s1_map_last_plan, s1_map_waypoint, s1_map_last_log
    global s1_map_route, s1_map_active, s1_map_origin
    global s1_map_direct_clear_since, s1_map_last_advance

    goal_heading = s1_goal_heading(x, y)
    if s1_distance_to_goal(x,y) < S1_MAP_GOAL_DISABLE_DISTANCE:
        s1_map_waypoint = None
        s1_map_route.clear()
        s1_map_active = False
        s1_map_direct_clear_since = None
        return goal_heading

    if d_f is None:
        d_f, d_fl, d_fr = MAX_SENSOR_RANGE, MAX_SENSOR_RANGE, MAX_SENSOR_RANGE
    if d_l is None:
        d_l = MAX_SENSOR_RANGE
    if d_r is None:
        d_r = MAX_SENSOR_RANGE
    blocked_map = s1_map_blocked()
    ray_blocked = s1_map_ray_blocked((x,y),(GOAL_DX,GOAL_DY),blocked_map)
    recent_trouble = s1_map_recent_corner_count(x,y,now) >= 2
    sensed_near = (d_f < S1_MAP_ACTIVATE_FRONT or
                   min(d_fl,d_fr) < S1_MAP_ACTIVATE_DIAG)

    if s1_map_active:


        far_enough = math.hypot(x-s1_map_origin[0],
                                y-s1_map_origin[1]) >= S1_MAP_COMMIT_MIN_DISTANCE
        direct_clear = (
            far_enough and not ray_blocked and
            s1_map_release_turn_and_corridor_clear(
                x, y, yaw, goal_heading, d_f, d_fl, d_fr, d_l, d_r,
                blocked_map)
        )
        if direct_clear:
            if s1_map_direct_clear_since is None:
                s1_map_direct_clear_since = now
        else:
            s1_map_direct_clear_since = None
        if (s1_map_direct_clear_since is not None and
                now-s1_map_direct_clear_since > S1_MAP_RELEASE_CLEAR_TIME):
            s1_map_active=False
            s1_map_route.clear()
            s1_map_waypoint=None
            s1_map_direct_clear_since=None
            print(f"S1 MAP-RELEASE at t={now:.2f}s clear-route confirmed")
            return goal_heading


    route_target = s1_map_route_target(x,y,now) if s1_map_active else None
    route_obstructed = (s1_map_active and
                        s1_map_route_forward_blocked(x,y,blocked_map))
    route_stalled = (s1_map_active and route_target is not None and
                     now-s1_map_last_advance >= S1_MAP_REPLAN_ACTIVE)
    need_replan = (
        (s1_map_active and
         (route_target is None or route_obstructed or route_stalled) and
         now-s1_map_last_plan >= S1_MAP_REPLAN_MIN_INTERVAL)
        or
        (not s1_map_active and ray_blocked and
         (sensed_near or recent_trouble or mode == 'WALL_FOLLOW') and
         now-s1_map_last_plan >= S1_MAP_REPLAN_IDLE)
    )
    if need_replan:
        s1_map_last_plan=now
        plan=s1_map_plan(x,y,GOAL_DX,GOAL_DY,now, force=s1_map_active)
        if plan is not None:
            if not s1_map_active:
                s1_map_origin=(x,y)
                s1_map_direct_clear_since=None
            s1_map_active=True
            s1_map_route=list(plan[3])
            s1_map_last_advance=now
            route_target=s1_map_route_target(x,y,now)
            if now-s1_map_last_log >= 1.5:
                s1_map_last_log=now
                print(f"S1 MAP-PLAN at t={now:.2f}s pos=({x:+.2f},{y:+.2f}) "
                      f"via=({plan[0]:+.2f},{plan[1]:+.2f}) "
                      f"pathCells={plan[2]} mapCells={len(s1_map_odds)} "
                      f"commit={'yes' if s1_map_active else 'no'}")
        elif route_target is None and s1_map_active:


            s1_map_active=False
            s1_map_route.clear()
            s1_map_direct_clear_since=None
    if s1_map_active and route_target is not None:
        s1_map_waypoint=route_target
        if math.hypot(x-route_target[0],y-route_target[1]) > 0.055:
            return math.atan2(route_target[1]-y,route_target[0]-x)
    s1_map_waypoint=None
    return goal_heading


def s1_scan_stage_safe(d_f, d_fl, d_fr, d_l, d_r, d_b):


    return (d_f > S1_SCAN_STAGE_FRONT and
            min(d_fl,d_fr) > S1_SCAN_STAGE_DIAG and
            min(d_l,d_r) > S1_SCAN_STAGE_SIDE and
            d_b > S1_SCAN_STAGE_REAR)


def s1_scan_candidate_safe(d_f, d_fl, d_fr, d_l, d_r):

    return (d_f >= S1_SCAN_PATH_FRONT and
            min(d_fl,d_fr) >= S1_SCAN_PATH_DIAG and
            min(d_l,d_r) >= S1_SCAN_PATH_SIDE)


def s1_scan_failure_decision(now, x, y, pending, pending_at,
                             pending_origin, pending_goal_distance,
                             pending_reason, nearby_failures, safe_stage,
                             cooldown_until, route_active, route_count,
                             route_last_advance):


    if not pending:
        return False, None
    if now-pending_at > S1_SCAN_PENDING_MAX_AGE:
        return False, 'expired'
    if math.hypot(x-pending_origin[0], y-pending_origin[1]) > S1_SCAN_PENDING_MAX_TRAVEL:
        return False, 'moved-away-from-failure'
    goal_distance=s1_distance_to_goal(x,y)
    if pending_goal_distance-goal_distance > S1_SCAN_PENDING_GOAL_GAIN:
        return False, 'goal-progress'
    if goal_distance <= 0.32:
        return False, 'near-goal'
    if not safe_stage or now < cooldown_until:
        return False, None
    if route_active and route_count and now-route_last_advance < S1_SCAN_ROUTE_PROGRESS_GRACE:
        return False, None


    if pending_reason != 'loop-revisit' and nearby_failures < 2:
        return False, None
    return True, None


def s1_scan_choose_heading(candidates, x, y, now):


    if not candidates:
        return None
    plan = s1_map_plan(x,y,GOAL_DX,GOAL_DY,now,force=True)
    graph_route = list(plan[3]) if plan is not None else []
    graph_bearing = (math.atan2(plan[1]-y,plan[0]-x)
                     if plan is not None else s1_goal_heading(x,y))
    goal_bearing = s1_goal_heading(x,y)
    blocked = s1_map_blocked()
    direct_goal_free = not s1_map_ray_blocked(
        (x,y),(GOAL_DX,GOAL_DY),blocked)
    best = None
    for bearing, front, diagonals in candidates:

        free = True
        for r in (0.10,0.18,0.235):
            c = s1_map_cell(x+r*math.cos(bearing),y+r*math.sin(bearing))
            if c is None or c in blocked:
                free=False
                break
        if not free:
            continue
        end = (x+0.22*math.cos(bearing),y+0.22*math.sin(bearing))
        visit_penalty = min(10,s1_map_visits.get(s1_map_cell(*end),0))


        direct_bonus = (4.0 if direct_goal_free and
                        abs(wrap_pi(bearing-goal_bearing)) < math.radians(18) and
                        front > 0.285 and diagonals > 0.165 else 0.0)
        score = (2.00*math.cos(wrap_pi(bearing-graph_bearing)) +
                 0.55*math.cos(wrap_pi(bearing-goal_bearing)) +
                 direct_bonus +
                 0.60*min(front,MAX_SENSOR_RANGE)/MAX_SENSOR_RANGE +
                 0.20*min(diagonals,MAX_SENSOR_RANGE)/MAX_SENSOR_RANGE -
                 0.13*visit_penalty)
        if best is None or score > best[0]:
            best=(score,bearing)
    if best is None:
        return None
    return (best[1],graph_route,graph_bearing,len(candidates))


def inside_maze(cell):
    c, r = cell
    return 0 <= c < MAZE_COLS and 0 <= r < MAZE_ROWS


def neighbor(cell, direction):
    c, r = cell
    return c + DIR_DC[direction], r + DIR_DR[direction]


def direction_between(a, b):
    dc = b[0] - a[0]
    dr = b[1] - a[1]
    for d in range(4):
        if DIR_DC[d] == dc and DIR_DR[d] == dr:
            return d
    raise ValueError(f"Cells {a} and {b} are not adjacent")


def cardinal_name(cell):
    return f"c{cell[0] + 1}r{cell[1] + 1}"


walls = {
    (c, r): [None, None, None, None]
    for r in range(MAZE_ROWS)
    for c in range(MAZE_COLS)
}


for r in range(MAZE_ROWS):
    walls[(0, r)][DIR_W] = True
    walls[(MAZE_COLS - 1, r)][DIR_E] = True
for c in range(MAZE_COLS):
    walls[(c, 0)][DIR_S] = True
    walls[(c, MAZE_ROWS - 1)][DIR_N] = True


def set_wall(cell, direction, is_wall):
    if not inside_maze(cell):
        return
    walls[cell][direction] = bool(is_wall)
    nb = neighbor(cell, direction)
    if inside_maze(nb):
        walls[nb][(direction + 2) % 4] = bool(is_wall)


def scan_walls_at_cell(cell, heading_dir, d_front, d_left, d_right, d_rear):


    front_dir = heading_dir
    left_dir = (heading_dir + 1) % 4
    right_dir = (heading_dir - 1) % 4
    rear_dir = (heading_dir + 2) % 4

    set_wall(cell, front_dir, d_front < MAZE_FRONT_WALL_THRESHOLD)
    set_wall(cell, left_dir, d_left < MAZE_SIDE_WALL_THRESHOLD)
    set_wall(cell, right_dir, d_right < MAZE_SIDE_WALL_THRESHOLD)
    set_wall(cell, rear_dir, d_rear < MAZE_REAR_WALL_THRESHOLD)


def turn_steps_from_heading(heading_dir, direction):
    delta = (direction - heading_dir) % 4
    if delta == 2:
        return 2
    if delta in (1, 3):
        return 1
    return 0


def relative_direction_rank(reference_dir, direction):


    delta = (direction - reference_dir) % 4
    if delta == 0:
        return 0
    if delta == 1:
        return 1
    if delta == 3:
        return 2
    return 3


def coverage_sweep_rank(cell):


    c, r = cell
    row_rank = r if (c % 2 == 0) else (MAZE_ROWS - 1 - r)
    return c * MAZE_ROWS + row_rank


def known_end_manhattan(cell):

    return abs(cell[0] - KNOWN_END_CELL[0]) + abs(cell[1] - KNOWN_END_CELL[1])


def midgame_end_bias_active():

    return (MIDGAME_END_BIAS_START_VISITED <= len(visited) <
            MIDGAME_END_BIAS_STOP_VISITED)


def startup_transition_candidate(d_front, d_left, d_right, d_rear):

    rays = (d_front, d_left, d_right, d_rear)
    near_count = sum(d < STARTUP_TRANSITION_NEAR for d in rays)
    far_count = sum(d > STARTUP_TRANSITION_FAR for d in rays)
    return near_count >= 1 and far_count >= 2


def startup_transition_confirmed(d_front, d_left, d_right, d_rear):


    return (d_front > STARTUP_TRANSITION_FAR and
            d_rear > STARTUP_TRANSITION_FAR and
            min(d_left, d_right) < STARTUP_TRANSITION_NEAR)


def endgame_frontier_active():

    return len(visited) >= ENDGAME_START_VISITED


def open_unvisited_neighbors(cell, visited, reference_dir):


    choices = []
    for d in range(4):
        nb = neighbor(cell, d)
        if inside_maze(nb) and walls[cell][d] is False and nb not in visited:
            choices.append((d, nb))


    if len(visited) < MAZE_COLS * MAZE_ROWS - 1:
        available = frontier_edges()
        if any(child != KNOWN_END_CELL for _, _, child in available):
            choices = [item for item in choices if item[1] != KNOWN_END_CELL]


    choices.sort(
        key=lambda item: (
            1 if item[1] == KNOWN_END_CELL and
                 len(visited) < MAZE_COLS * MAZE_ROWS - 1 else 0,
            coverage_sweep_rank(item[1]),
            relative_direction_rank(reference_dir, item[0]),
            turn_steps_from_heading(reference_dir, item[0]),
        )
    )
    return choices

def bfs_path(start, goal):
    if start == goal:
        return []
    q = deque([start])
    prev = {start: None}
    while q:
        cur = q.popleft()
        for d in range(4):
            if walls[cur][d] is not False:
                continue
            nb = neighbor(cur, d)
            if not inside_maze(nb) or nb in prev:
                continue
            prev[nb] = cur
            if nb == goal:
                q.clear()
                break
            q.append(nb)

    if goal not in prev:
        return None

    path = []
    cur = goal
    while cur != start:
        path.append(cur)
        cur = prev[cur]
    path.reverse()
    return path


def bfs_path_visited(start, goal):

    if start == goal:
        return []
    if start not in visited or goal not in visited:
        return None
    q = deque([start])
    prev = {start: None}
    while q:
        cur = q.popleft()
        for d in range(4):
            if walls[cur][d] is not False:
                continue
            nb = neighbor(cur, d)
            if not inside_maze(nb) or nb not in visited or nb in prev:
                continue
            prev[nb] = cur
            if nb == goal:
                q.clear()
                break
            q.append(nb)
    if goal not in prev:
        return None
    path = []
    cur = goal
    while cur != start:
        path.append(cur)
        cur = prev[cur]
    path.reverse()
    return path


def frontier_edges():

    out = []
    for parent in visited:
        for d in range(4):
            if walls[parent][d] is not False:
                continue
            child = neighbor(parent, d)
            if inside_maze(child) and child not in visited:
                out.append((parent, d, child))
    if len(visited) < MAZE_COLS * MAZE_ROWS - 1:
        unfinished = [edge for edge in out if edge[2] != KNOWN_END_CELL]
        if unfinished:
            return unfinished
    return out


def sync_frontier_births():

    active = set((parent, child) for parent, _, child in frontier_edges())
    visit_count = len(visited)
    for edge in active:
        frontier_birth_visit.setdefault(edge, visit_count)
    for edge in list(frontier_birth_visit):
        if edge not in active:
            del frontier_birth_visit[edge]


def frontier_debt_economics(from_cell, parent, direction, child, path,
                            local_rank, visit_count):


    birth = frontier_birth_visit.get((parent, child), visit_count)
    age = visit_count - birth
    lag = local_rank - coverage_sweep_rank(child)
    travel_cost, final_direction = path_motion_cost(
        from_cell, path, arrival_dir_for_decision
    )
    turn = turn_steps_from_heading(final_direction, direction)
    if turn == 2:
        turn_cost = FRONTIER_UTURN_COST
    elif turn == 1:
        turn_cost = FRONTIER_TURN_90_COST
    else:
        turn_cost = 0.0
    detour_cost = (
        FRONTIER_DEBT_RETURN_WEIGHT * travel_cost
        + turn_cost + FRONTIER_DEBT_SWITCH_COST
    )
    pressure = (
        FRONTIER_DEBT_AGE_WEIGHT * age
        + FRONTIER_DEBT_SWEEP_WEIGHT * max(0, lag)
        - detour_cost
    )
    return age, lag, travel_cost, detour_cost, pressure


def graph_known_route_cost(start, goal):

    if start == goal:
        return 0.0
    path = bfs_path_visited(start, goal)
    if path is None:
        return float("inf")


    cost = float(len(path))
    previous = None
    at = start
    for nxt in path:
        move_dir = direction_between(at, nxt)
        if previous is not None:
            delta = (move_dir - previous) % 4
            if delta == 2:
                cost += FRONTIER_UTURN_COST
            elif delta in (1, 3):
                cost += FRONTIER_TURN_90_COST
        previous = move_dir
        at = nxt
    return cost


def graph_frontier_tour_cost(from_cell, first_parent, frontier_list):


    parents = sorted(set(p for p, _, ch in frontier_list
                         if ch != KNOWN_END_CELL))
    if not parents or first_parent not in parents or len(parents) > GRAPH_TOUR_MAX_PARENTS:
        return None
    n = len(parents)
    index = {parent: i for i, parent in enumerate(parents)}
    first = index[first_parent]
    inter = [[graph_known_route_cost(a, b) for b in parents] for a in parents]
    entry = [graph_known_route_cost(from_cell, p) for p in parents]
    if not math.isfinite(entry[first]):
        return None


    terminal_parents = [p for p, _, ch in frontier_edges()
                        if ch == KNOWN_END_CELL]
    if terminal_parents:
        terminal = [min(graph_known_route_cost(p, ep) + 1.0
                        for ep in terminal_parents) for p in parents]
    else:
        terminal = [float(known_end_manhattan(p)) for p in parents]

    @lru_cache(maxsize=None)
    def solve(here, mask):
        if not mask:
            return terminal[here]
        best = float("inf")
        for j in range(n):
            if mask & (1 << j):
                cost = inter[here][j] + solve(j, mask ^ (1 << j))
                if cost < best:
                    best = cost
        return best

    return entry[first] + solve(first, ((1 << n) - 1) ^ (1 << first))


def choose_column_checkpoint(from_cell, local_choices):


    if not local_choices or endgame_frontier_active():
        return None
    if frontier_debt_probe is not None or route_mode is not None:
        return None

    local_child = local_choices[0][1]
    if local_child[0] <= from_cell[0]:
        return None

    sync_frontier_births()
    all_frontiers = frontier_edges()

    local_tour = graph_frontier_tour_cost(from_cell, from_cell, all_frontiers)
    if local_tour is None:
        return None

    visit_count = len(visited)
    selected = None
    for parent, direction, child in all_frontiers:
        if parent == from_cell or child == KNOWN_END_CELL:
            continue
        if child[0] >= local_child[0]:
            continue
        age = visit_count - frontier_birth_visit.get((parent, child), visit_count)
        if age < COLUMN_CHECKPOINT_MIN_AGE:
            continue
        path = bfs_path_visited(from_cell, parent)
        if not path:
            continue
        gap = local_child[0] - child[0]
        limit = (COLUMN_CHECKPOINT_MAX_RETURN if gap >= 2
                 else COLUMN_CHECKPOINT_SAME_COL_RETURN)
        if len(path) > limit:
            continue

        old_tour = graph_frontier_tour_cost(from_cell, parent, all_frontiers)
        if old_tour is None:
            continue
        travel_cost, _ = path_motion_cost(from_cell, path, arrival_dir_for_decision)


        unknown_count = sum(1 for d in range(4)
                            if inside_maze(neighbor(child, d)) and
                            walls[child][d] is None)


        lead = max(0, known_end_manhattan(child) -
                   known_end_manhattan(local_child))
        coverage_left = (MAZE_COLS * MAZE_ROWS - visit_count) / float(MAZE_COLS * MAZE_ROWS)
        exposure_credit = 0.85 * lead * coverage_left


        distinct_parents = len(set(p for p, _, _ in all_frontiers))
        forward_columns = max(0, MAZE_COLS - 1 - local_child[0])
        exposure_region = 0.0
        if distinct_parents == 2 and gap >= 2 and lead >= 2:
            exposure_region = (GRAPH_REGION_EXPOSURE_WEIGHT *
                               forward_columns * coverage_left)
        gain = (local_tour - old_tour + exposure_credit + exposure_region -
                GRAPH_CHECKPOINT_UNSEEN_PENALTY * unknown_count)
        if gain < GRAPH_CHECKPOINT_MIN_GAIN:
            continue
        key = (-gain, travel_cost, -age, coverage_sweep_rank(child))
        if selected is None or key < selected[0]:
            selected = (key, parent, direction, child, path,
                        age, gap, travel_cost, gain, local_tour, old_tour)

    if selected is None:
        return None
    (_, parent, direction, child, path, age, gap, travel_cost,
     gain, local_tour, old_tour) = selected
    print(
        f"GRAPH-CHECKPOINT at={cardinal_name(from_cell)} "
        f"next={cardinal_name(local_child)} older={cardinal_name(child)} "
        f"age={age} columns={gap} knownMoves={len(path)} "
        f"travel={travel_cost:.2f} tourLocal={local_tour:.2f} "
        f"tourOld={old_tour:.2f} gain={gain:.2f}"
    )
    return {
        "parent": parent, "direction": direction, "child": child,
        "path": path, "return_dist": len(path), "age": age,
        "lag": coverage_sweep_rank(local_child) - coverage_sweep_rank(child),
        "pressure": gain,
    }


def choose_frontier_debt_preemption(from_cell, local_choices):


    if endgame_frontier_active() or not local_choices:
        return None

    sync_frontier_births()
    local_child = local_choices[0][1]
    local_rank = coverage_sweep_rank(local_child)
    visit_count = len(visited)
    eligible = []

    for parent, direction, child in frontier_edges():
        if parent == from_cell:
            continue
        if child == KNOWN_END_CELL and visit_count < MAZE_COLS * MAZE_ROWS - 1:
            continue
        path = bfs_path_visited(from_cell, parent)
        if path is None or len(path) < FRONTIER_DEBT_MIN_RETURN:
            continue

        age, lag, travel_cost, detour_cost, pressure = frontier_debt_economics(
            from_cell, parent, direction, child, path, local_rank, visit_count
        )
        if age < FRONTIER_DEBT_MIN_AGE:
            continue
        key = (
            -pressure, detour_cost, -age, coverage_sweep_rank(child),
            relative_direction_rank(arrival_dir_for_decision, direction),
        )
        eligible.append((
            key, parent, direction, child, path, age, lag,
            travel_cost, detour_cost, pressure
        ))

    if not eligible:
        return None

    eligible.sort(key=lambda item: item[0])
    (_, parent, direction, child, path, age, lag,
     travel_cost, detour_cost, pressure) = eligible[0]
    print(
        f"FRONTIER-DEBT-CHECK at={cardinal_name(from_cell)} "
        f"local={cardinal_name(local_child)} candidate={cardinal_name(child)} "
        f"age={age} dist={len(path)} travel={travel_cost:.2f} "
        f"detour={detour_cost:.2f} lag={lag} pressure={pressure:.1f} "
        f"threshold={FRONTIER_DEBT_PRESSURE_TRIGGER:.1f}"
    )

    if pressure < FRONTIER_DEBT_PRESSURE_TRIGGER:
        return None

    return {
        "parent": parent, "direction": direction, "child": child,
        "path": path, "return_dist": len(path), "age": age,
        "lag": lag, "pressure": pressure, "detour_cost": detour_cost,
    }


def start_frontier_debt_probe(from_cell, decision):

    global frontier_debt_probe
    frontier_debt_probe = {
        "parent": decision["parent"],
        "direction": decision["direction"],
        "child": decision["child"],
        "start_visits": len(visited),
        "budget": FRONTIER_DEBT_PROBE_BUDGET,
        "trigger_age": decision["age"],
        "trigger_lag": decision["lag"],
        "trigger_pressure": decision["pressure"],
    }
    print(
        f"FRONTIER-DEBT-WARNING at={cardinal_name(from_cell)} "
        f"candidate={cardinal_name(decision['child'])} age={decision['age']} "
        f"dist={decision['return_dist']} lag={decision['lag']} "
        f"pressure={decision['pressure']:.1f} probe={FRONTIER_DEBT_PROBE_BUDGET} new cells"
    )


def update_frontier_debt_probe(from_cell, local_choices):


    global frontier_debt_probe
    if frontier_debt_probe is None:
        return None

    sync_frontier_births()
    probe = frontier_debt_probe
    parent = probe["parent"]
    child = probe["child"]
    active = any(p == parent and c == child for p, _, c in frontier_edges())
    discovered = len(visited) - probe["start_visits"]

    if not active:
        print(
            f"FRONTIER-DEBT-PROBE-RESOLVED at={cardinal_name(from_cell)} "
            f"candidate={cardinal_name(child)} new={discovered}/{probe['budget']}"
        )
        frontier_debt_probe = None
        return None


    if discovered >= probe["budget"] and not local_choices:
        print(
            f"FRONTIER-DEBT-PROBE-COMPLETE at={cardinal_name(from_cell)} "
            f"candidate={cardinal_name(child)} new={discovered}/{probe['budget']} "
            f"local region terminated within budget"
        )
        frontier_debt_probe = None
        return None


    if endgame_frontier_active():
        print(
            f"FRONTIER-DEBT-PROBE-ENDGAME at={cardinal_name(from_cell)} "
            f"candidate={cardinal_name(child)} new={discovered}/{probe['budget']}"
        )
        frontier_debt_probe = None
        return None

    if discovered < probe["budget"]:
        print(
            f"FRONTIER-DEBT-PROBE at={cardinal_name(from_cell)} "
            f"candidate={cardinal_name(child)} new={discovered}/{probe['budget']}"
        )
        return None


    path = bfs_path_visited(from_cell, parent)
    if path is None:
        print(
            f"FRONTIER-DEBT-PROBE-CANCEL at={cardinal_name(from_cell)} "
            f"candidate={cardinal_name(child)} reason=no-known-route"
        )
        frontier_debt_probe = None
        return None
    if not path:


        print(
            f"FRONTIER-DEBT-PROBE-ARRIVED at={cardinal_name(from_cell)} "
            f"candidate={cardinal_name(child)}"
        )
        frontier_debt_probe = None
        return None

    local_rank = (
        coverage_sweep_rank(local_choices[0][1]) if local_choices
        else coverage_sweep_rank(from_cell)
    )
    age, lag, travel_cost, detour_cost, pressure = frontier_debt_economics(
        from_cell, parent, probe["direction"], child, path,
        local_rank, len(visited)
    )
    frontier_debt_probe = None
    if pressure < FRONTIER_DEBT_PRESSURE_TRIGGER:
        print(
            f"FRONTIER-DEBT-PROBE-DEFER at={cardinal_name(from_cell)} "
            f"candidate={cardinal_name(child)} new={discovered}/{probe['budget']} "
            f"dist={len(path)} detour={detour_cost:.2f} "
            f"pressure={pressure:.1f} reason=cost-outweighs-urgency"
        )
        return None

    decision = {
        "parent": parent, "direction": probe["direction"], "child": child,
        "path": path, "return_dist": len(path), "age": age,
        "lag": lag, "pressure": pressure, "detour_cost": detour_cost,
    }
    print(
        f"FRONTIER-DEBT-PROBE-EXPIRED at={cardinal_name(from_cell)} "
        f"candidate={cardinal_name(child)} new={discovered}/{probe['budget']} "
        f"dist={len(path)} detour={detour_cost:.2f} pressure={pressure:.1f}"
    )
    route_action = arm_frontier_debt_route(from_cell, decision)
    if route_action is None:
        return None
    direction, target, kind = route_action
    return ("MOVE", direction, target, kind)


def arm_frontier_debt_route(from_cell, decision):

    global route_queue, route_mode, route_frontier_child, route_stack_restore
    global debt_route_child
    if decision is None or not decision.get("path"):
        return None
    path = decision["path"]
    route_mode = "FRONTIER"
    route_frontier_child = decision["child"]
    route_stack_restore = None
    debt_route_child = decision["child"]
    route_queue = deque(path[1:])
    print(
        f"FRONTIER-DEBT-PREEMPT {cardinal_name(from_cell)} -> "
        f"{cardinal_name(decision['parent'])} ({len(path)} known moves), then "
        f"{cardinal_name(decision['child'])} age={decision['age']} "
        f"lag={decision['lag']} pressure={decision['pressure']:.1f}"
    )
    return direction_between(from_cell, path[0]), path[0], "ROUTE"


def path_motion_cost(start_cell, path, reference_dir):


    cost = 0.0
    cur = start_cell
    prev_dir = reference_dir
    for nxt in path:
        direction = direction_between(cur, nxt)
        cost += 1.0
        delta = (direction - prev_dir) % 4
        if delta in (1, 3):
            cost += FRONTIER_TURN_90_COST
        elif delta == 2:
            cost += FRONTIER_UTURN_COST
        prev_dir = direction
        cur = nxt
    return cost, prev_dir


def frontier_candidate_score(from_cell, reference_dir, candidate, all_frontiers=None):

    if all_frontiers is None:
        all_frontiers = frontier_edges()
    parent, direction, child = candidate
    path_here = bfs_path_visited(from_cell, parent)
    if path_here is None:
        return float("inf")

    route_cost, _ = path_motion_cost(from_cell, path_here, reference_dir)
    score = route_cost + 1.0


    siblings = sum(1 for p, _, _ in all_frontiers if p == parent)
    score -= 0.10 * max(0, siblings - 1)


    future = []
    return_ref = (direction + 2) % 4
    for p2, d2, child2 in all_frontiers:
        if (p2, d2, child2) == candidate:
            continue
        path2 = bfs_path_visited(parent, p2)
        if path2 is None:
            continue
        c2, _ = path_motion_cost(parent, path2, return_ref)
        future.append(c2 + 1.0)
    if future:
        score += FRONTIER_LOOKAHEAD_WEIGHT * min(future)


    completion = len(visited) / float(MAZE_COLS * MAZE_ROWS)
    terminal_weight = FRONTIER_END_WEIGHT_MAX * completion * completion
    score += terminal_weight * known_end_manhattan(child)
    return score


def choose_travel_aware_frontier(from_cell, reference_dir):

    all_frontiers = frontier_edges()
    candidates = []
    for parent, direction, child in all_frontiers:
        path_here = bfs_path_visited(from_cell, parent)
        if path_here is None:
            continue
        score = frontier_candidate_score(
            from_cell, reference_dir, (parent, direction, child), all_frontiers
        )
        key = (
            score,
            1 if child == KNOWN_END_CELL and len(visited) < MAZE_COLS * MAZE_ROWS - 1 else 0,
            coverage_sweep_rank(child),
            relative_direction_rank(reference_dir, direction),
        )
        candidates.append((key, parent, direction, child, path_here, score))
    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    _, parent, direction, child, path_here, score = candidates[0]
    return parent, direction, child, path_here, score


def deepest_dfs_frontier(stack_view, reference_dir):

    all_frontiers = frontier_edges()
    by_parent = {}
    for parent, direction, child in all_frontiers:
        by_parent.setdefault(parent, []).append((direction, child))


    for idx in range(len(stack_view) - 2, -1, -1):
        parent = stack_view[idx]
        options = by_parent.get(parent, [])
        if not options:
            continue
        options.sort(
            key=lambda item: (
                1 if item[1] == KNOWN_END_CELL and len(visited) < MAZE_COLS * MAZE_ROWS - 1 else 0,
                coverage_sweep_rank(item[1]),
                relative_direction_rank(reference_dir, item[0]),
            )
        )
        direction, child = options[0]
        return idx, parent, direction, child
    return None


def choose_exhausted_frontier(from_cell, reference_dir, stack_view):


    global_best = choose_travel_aware_frontier(from_cell, reference_dir)
    preferred = deepest_dfs_frontier(stack_view, reference_dir)

    if preferred is None:
        if global_best is None:
            return None
        parent, direction, child, path, score = global_best
        return {
            "kind": "ROUTE", "parent": parent, "direction": direction,
            "child": child, "path": path, "score": score,
            "stack_restore": None, "reason": "global-no-dfs-frontier",
        }

    idx, parent, direction, child = preferred
    preferred_path = bfs_path_visited(from_cell, parent)
    if preferred_path is None:
        preferred_path = []
    all_frontiers = frontier_edges()
    preferred_score = frontier_candidate_score(
        from_cell, reference_dir, (parent, direction, child), all_frontiers
    )

    selected_parent, selected_direction, selected_child = parent, direction, child
    selected_path = preferred_path
    selected_score = preferred_score
    selected_restore = stack_view[:idx + 1]
    reason = "dfs-preferred"

    if global_best is not None:
        gp, gd, gc, gpath, gscore = global_best
        if ((gp, gd, gc) != (parent, direction, child) and
                gscore + FRONTIER_SWITCH_MARGIN < preferred_score):
            selected_parent, selected_direction, selected_child = gp, gd, gc
            selected_path, selected_score = gpath, gscore
            selected_restore = None
            reason = "travel-score-switch"


    if reason == "dfs-preferred":
        tree_edges = (len(stack_view) - 1) - idx
        saving = tree_edges - len(selected_path)
        if saving < FRONTIER_SHORTCUT_MIN_SAVING:
            if len(stack_view) > 1:
                target = stack_view[-2]
                return {
                    "kind": "BACKTRACK",
                    "direction": direction_between(from_cell, target),
                    "target": target,
                    "score": preferred_score,
                }
            return None
        reason = f"dfs-loop-shortcut-{saving}"

    return {
        "kind": "ROUTE", "parent": selected_parent,
        "direction": selected_direction, "child": selected_child,
        "path": selected_path, "score": selected_score,
        "stack_restore": selected_restore, "reason": reason,
    }


def choose_global_frontier(from_cell):


    frontier_list = frontier_edges()
    if not frontier_list:
        return None

    earliest_column = min(child[0] for _, _, child in frontier_list)
    candidates = []
    for parent, direction, child in frontier_list:
        path = bfs_path_visited(from_cell, parent)
        if path is None:
            continue
        access_cost, approach_dir = path_motion_cost(
            from_cell, path, arrival_dir_for_decision
        )
        entry_turn = (direction - approach_dir) % 4
        if entry_turn == 2:
            entry_cost = FRONTIER_UTURN_COST
        elif entry_turn in (1, 3):
            entry_cost = FRONTIER_TURN_90_COST
        else:
            entry_cost = 0.0

        next_costs = []
        for other_parent, other_dir, other_child in frontier_list:
            if (other_parent, other_dir, other_child) == (parent, direction, child):
                continue
            future_path = bfs_path_visited(parent, other_parent)
            if future_path is not None:
                future_cost, _ = path_motion_cost(
                    parent, future_path, (direction + 2) % 4
                )
                next_costs.append(future_cost + 1.0)

        score = access_cost + 1.0 + entry_cost
        if next_costs:
            score += COLUMN_ENDGAME_NEXT_WEIGHT * min(next_costs)


            score -= COLUMN_ENDGAME_TERMINAL_WEIGHT * known_end_manhattan(child)
        score += COLUMN_ENDGAME_BIAS * (child[0] - earliest_column)
        key = (
            1 if child == KNOWN_END_CELL and len(visited) < MAZE_COLS * MAZE_ROWS - 1 else 0,
            score, child[0], coverage_sweep_rank(child),
            relative_direction_rank(arrival_dir_for_decision, direction),
        )
        candidates.append((key, parent, direction, child, path))

    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0])
    _, legacy_parent, legacy_direction, legacy_child, legacy_path = candidates[0]


    if len(frontier_list) > 1:
        baseline_tour = graph_frontier_tour_cost(
            from_cell, legacy_parent, frontier_list
        )
        if baseline_tour is not None:
            scored = []
            for parent, direction, child in frontier_list:

                tour_cost = graph_frontier_tour_cost(
                    from_cell, parent, frontier_list
                )
                if tour_cost is None:
                    continue
                path = bfs_path_visited(from_cell, parent)
                if path is None:
                    continue
                scored.append((tour_cost, coverage_sweep_rank(child),
                               parent, direction, child, path))
            if scored:
                scored.sort(key=lambda item: item[:2])
                best_cost, _, best_parent, best_dir, best_child, best_path = scored[0]
                if (best_cost + GRAPH_ENDGAME_SWITCH_MARGIN < baseline_tour and
                        best_parent != legacy_parent):
                    print(
                        f"GRAPH-ENDGAME-ORDER at={cardinal_name(from_cell)} "
                        f"baseline={cardinal_name(legacy_child)} "
                        f"chosen={cardinal_name(best_child)} "
                        f"tourSaved={baseline_tour - best_cost:.2f}"
                    )
                    return best_parent, best_dir, best_child, best_path
    return legacy_parent, legacy_direction, legacy_child, legacy_path


def preview_frontier_action(from_cell):


    if not endgame_frontier_active():
        return None
    plan = choose_global_frontier(from_cell)
    if plan is None:
        return None
    parent, direction, child, path = plan
    if not path:
        return direction, child, "DESCEND"
    first = path[0]
    return direction_between(from_cell, first), first, "FRONTIER_ROUTE"


def activate_frontier_route_first_step(from_cell, first_target):


    global route_queue, route_mode, route_frontier_child, route_stack_restore
    global debt_route_child

    debt_route_child = None
    plan = choose_global_frontier(from_cell)
    if plan is None:
        return None
    parent, direction, child, path = plan
    if not path or path[0] != first_target:
        return None

    route_mode = "FRONTIER"
    route_frontier_child = child
    route_stack_restore = None
    route_queue = deque(path[1:])

    goal_note = f" goalMan={known_end_manhattan(child)}"
    print(
        f"ENDGAME-FLOW {cardinal_name(from_cell)} -> "
        f"{cardinal_name(parent)} ({len(path)} known moves), then "
        f"{cardinal_name(child)} sweep={coverage_sweep_rank(child)}{goal_note}"
    )
    return "ROUTE"


def frontier_descend_action(parent_cell):

    if route_mode != "FRONTIER" or route_frontier_child is None:
        return None
    child = route_frontier_child
    if child in visited:
        return None
    direction = direction_between(parent_cell, child)
    if walls[parent_cell][direction] is not False:
        return None
    return direction, child, "FRONTIER_DESCEND"


def activate_frontier_descend(parent_cell, child):

    global route_mode, route_frontier_child, route_queue, dfs_stack
    global route_stack_restore, debt_route_child
    if (route_mode != "FRONTIER" or route_frontier_child != child or
            child in visited):
        return False
    route_mode = None
    route_frontier_child = None
    route_queue.clear()
    if route_stack_restore is not None:
        dfs_stack = list(route_stack_restore)
    else:
        dfs_stack = [parent_cell]
    route_stack_restore = None
    if debt_route_child == child:
        print(
            f"FRONTIER-DEBT-SERVICE {cardinal_name(parent_cell)} -> "
            f"{cardinal_name(child)}"
        )
        debt_route_child = None
    else:
        print(
            f"ENDGAME-FLOW-DESCEND {cardinal_name(parent_cell)} -> "
            f"{cardinal_name(child)} goalMan={known_end_manhattan(child)}"
        )
    return True


def commit_exhausted_route(from_cell, decision, first_target=None):

    global route_queue, route_mode, route_frontier_child, route_stack_restore
    global debt_route_child

    debt_route_child = None
    if decision is None or decision.get("kind") != "ROUTE":
        return None
    path = decision["path"]
    if not path:
        return None
    if first_target is not None and path[0] != first_target:
        return None

    route_mode = "FRONTIER"
    route_frontier_child = decision["child"]
    route_stack_restore = decision.get("stack_restore")
    route_queue = deque(path[1:] if first_target is not None else path)

    print(
        f"FRONTIER-TRAVEL {cardinal_name(from_cell)} -> "
        f"{cardinal_name(decision['parent'])} ({len(path)} known moves), then "
        f"{cardinal_name(decision['child'])} reason={decision['reason']} "
        f"score={decision['score']:.2f}"
    )
    return "ROUTE"


def preview_exhausted_action(from_cell, reference_dir, stack_view):

    decision = choose_exhausted_frontier(from_cell, reference_dir, stack_view)
    if decision is None:
        return None
    if decision["kind"] == "BACKTRACK":
        return decision["direction"], decision["target"], "BACKTRACK"
    path = decision["path"]
    if not path:

        return decision["direction"], decision["child"], "FRONTIER_DESCEND"


    return None


def start_exhausted_frontier_plan(from_cell, reference_dir, stack_view):

    global dfs_stack, route_stack_restore
    decision = choose_exhausted_frontier(from_cell, reference_dir, stack_view)
    if decision is None:
        finish_maze_exploration()
        return
    if decision["kind"] == "BACKTRACK":
        start_maze_move(decision["direction"], decision["target"], "BACKTRACK")
        return
    if not decision["path"]:
        if decision.get("stack_restore") is not None:
            dfs_stack = list(decision["stack_restore"])
        else:
            dfs_stack = [from_cell]
        route_stack_restore = None
        print(
            f"FRONTIER-DESCEND {cardinal_name(from_cell)} -> "
            f"{cardinal_name(decision['child'])} reason={decision['reason']}"
        )
        start_maze_move(decision["direction"], decision["child"], "DESCEND")
        return

    if commit_exhausted_route(from_cell, decision) is None:
        finish_maze_exploration()
        return
    nxt = route_queue.popleft()
    start_maze_move(direction_between(from_cell, nxt), nxt, "ROUTE")


def start_frontier_plan(from_cell, arrival_direction):

    global route_queue, route_mode, route_frontier_child, dfs_stack
    global debt_route_child
    debt_route_child = None
    global route_stack_restore

    print(
        f"ENDGAME-PLAN visited={len(visited)}/36 remaining={36-len(visited)} "
        f"fixedEnd={cardinal_name(KNOWN_END_CELL)}"
    )
    plan = choose_global_frontier(from_cell)
    if plan is None:
        finish_maze_exploration()
        return

    parent, direction, child, path = plan

    if not path:
        route_stack_restore = None
        dfs_stack = [from_cell]
        print(
            f"ENDGAME-DESCEND {cardinal_name(from_cell)} -> "
            f"{cardinal_name(child)} sweep={coverage_sweep_rank(child)} "
            f"goalMan={known_end_manhattan(child)}"
        )
        start_maze_move(direction, child, "DESCEND")
        return

    route_mode = "FRONTIER"
    route_frontier_child = child
    route_stack_restore = None
    route_queue = deque(path)
    nxt = route_queue.popleft()

    print(
        f"ENDGAME-ROUTE {cardinal_name(from_cell)} -> "
        f"{cardinal_name(parent)} ({len(path)} known moves), then "
        f"{cardinal_name(child)} sweep={coverage_sweep_rank(child)} "
        f"goalMan={known_end_manhattan(child)}"
    )
    start_maze_move(direction_between(from_cell, nxt), nxt, "ROUTE")


def finish_route_arrival():

    global route_mode, route_frontier_child, route_queue, dfs_stack, state
    global route_stack_restore, debt_route_child

    if route_mode == "FRONTIER":
        child = route_frontier_child
        restore_stack = route_stack_restore
        route_mode = None
        route_frontier_child = None
        route_stack_restore = None
        route_queue.clear()

        if child is None or child in visited:
            start_frontier_plan(current_cell, arrival_dir_for_decision)
            return

        direction = direction_between(current_cell, child)
        if walls[current_cell][direction] is not False:
            print(
                f"FRONTIER-EDGE-INVALID at {cardinal_name(current_cell)}; replanning"
            )
            start_frontier_plan(current_cell, arrival_dir_for_decision)
            return

        if restore_stack is not None:
            dfs_stack = list(restore_stack)
        else:
            dfs_stack = [current_cell]
        if debt_route_child == child:
            print(
                f"FRONTIER-DEBT-SERVICE {cardinal_name(current_cell)} -> "
                f"{cardinal_name(child)}"
            )
            debt_route_child = None
        else:
            print(
                f"FRONTIER-ARRIVE {cardinal_name(current_cell)} -> "
                f"{cardinal_name(child)}"
            )
        start_maze_move(direction, child, "DESCEND")
        return

    route_mode = None
    route_frontier_child = None
    route_queue.clear()
    set_wheels(0.0, 0.0)
    state = "S2_FINISH"


def print_maze_summary():
    print("\n--- SECTION 2 MAP SUMMARY ---")
    print(f"Visited cells: {len(visited)}/{MAZE_COLS * MAZE_ROWS}")
    print(f"Blue tiles: {blue_count} | Green tiles: {green_count}")
    print(f"Fixed end: {cardinal_name(KNOWN_END_CELL)}")
    print(f"RED confirmed at: {cardinal_name(end_cell) if end_cell else 'not detected'}")
    if tile_by_cell:
        items = sorted(tile_by_cell.items(), key=lambda kv: (kv[0][1], kv[0][0]))
        print("Detected coloured cells:")
        for cell, colour in items:
            print(f"  {cardinal_name(cell)} = {colour}")
    print("-----------------------------\n")


state = "STARTUP_CLASSIFY"


wall_side = None
wall_start_time = 0.0
wall_hit_goal_distance = float("inf")
wall_hit_cross_track = 0.0
recovery_start_time = 0.0
recovery_left = True
escape_start_time = 0.0
escape_phase_start_time = 0.0
escape_left = True
escape_clear_steps = 0
escape_cycles = 0
escape_backoff_l = 0.0
escape_backoff_r = 0.0
s1_x = 0.0
s1_y = 0.0
s1_last_l = None
s1_last_r = None
s1_path_distance = 0.0
left_start_tile = False
progress_ref_time = 0.0
progress_ref_x = 0.0
progress_ref_y = 0.0


s1_nav_mode = "FAST"
s1_robust_clear_start_time = None
s1_robust_clear_x = 0.0
s1_robust_clear_y = 0.0


s1_map_odds = {}
s1_map_visits = {}
s1_map_recovery_points = deque(maxlen=28)
s1_map_last_plan = -100.0
s1_map_last_log = -100.0
s1_map_waypoint = None
s1_map_route = []
s1_map_active = False
s1_map_origin = (0.0, 0.0)
s1_map_direct_clear_since = None
s1_map_last_advance = -100.0
s1_recovery_soft_hold_until = -100.0

s1_false_red_last_log = -100.0
s1_scan_pending = False
s1_scan_pending_at = -100.0
s1_scan_pending_origin = (0.0, 0.0)
s1_scan_pending_goal_distance = float('inf')
s1_scan_pending_reason = None
s1_scan_cooldown_until = 0.0
s1_scan_start_time = 0.0
s1_scan_previous_yaw = 0.0
s1_scan_total_angle = 0.0
s1_scan_sample_yaw = 0.0
s1_scan_candidates = []
s1_scan_target_yaw = 0.0
s1_scan_advance_x = 0.0
s1_scan_advance_y = 0.0
s1_scan_align_stable = 0


s1_loop_trace = deque(maxlen=64)
s1_loop_last_sample_path = -1e9
s1_loop_cooldown_until = -1e9
s1_loop_escape_active = False
s1_escape_resume_wall_episode = False


entry_nonred_steps = 0
entry_edge_l = 0.0
entry_edge_r = 0.0
entry_align_stable = 0
startup_probe_stable = 0


current_cell = None
heading_dir = DIR_N
visited = set()
tile_by_cell = {}
blue_count = 0
green_count = 0
end_cell = None
dfs_stack = []

cell_settle_start = 0.0
planned_direction = None
planned_target = None
move_kind = None
reverse_target = None
reverse_direction = None
reverse_kind = None
reverse_start_l = 0.0
reverse_start_r = 0.0

pending_reverse_target = None
pending_reverse_direction = None
pending_reverse_kind = None
reverse_launch_start = -1.0
reverse_launch_duration = MAZE_REVERSE_RAMP_TIME_KNOWN


forward_launch_start = -1.0
forward_launch_duration = 0.0
pending_forward_direction = None
pending_forward_target = None
pending_forward_kind = None
turn_stable_steps = 0
move_start_l = 0.0
move_start_r = 0.0
maze_path_distance = 0.0
route_queue = deque()
route_mode = None
route_frontier_child = None


route_stack_restore = None


frontier_birth_visit = {}
frontier_debt_probe = None
debt_route_child = None
exploration_finished = False


arrival_dir_for_decision = DIR_N


roll_scan_target = None
roll_scan_samples = []
roll_scan_done = False
roll_scan_action = None


corner_left = False
corner_radius = 0.0
corner_next_direction = None
corner_next_target = None
corner_next_kind = None
corner_reverse = False
corner_known_flow = False
corner_prev_err = None


bounce_source_cell = None
bounce_dead_cell = None
bounce_travel_direction = None
bounce_incoming_reverse = False
bounce_origin_l = 0.0
bounce_origin_r = 0.0
bounce_return_start_l = 0.0
bounce_return_start_r = 0.0
bounce_return_distance = 0.0
bounce_return_direction = None
bounce_return_reverse = False
bounce_return_launch_time = -1.0

last_print = -1.0
maze_prev_pitch = None
maze_pitch_rate = 0.0

print("\n=== PeraBots integrated controller v75 selective faster-scan S1 / v69 maze frozen ===")
print("Section 1: goal seeking + obstacle-boundary recovery")
print("Section 2: online maze mapping + bounded frontier-debt routing")
print("Balance wheel shift: +12 mm in local +X")
print("Startup: direct Section-2 transition detection enabled")


def reset_roll_scan(target=None):

    global roll_scan_target, roll_scan_samples, roll_scan_done, roll_scan_action
    roll_scan_target = target
    roll_scan_samples = []
    roll_scan_done = False
    roll_scan_action = None


def rolling_floor_vote(samples):

    labels = [sample[0] for sample in samples]


    coloured = [(labels.count(c), c) for c in ("RED", "GREEN", "BLUE")]
    best_count, best_colour = max(coloured) if coloured else (0, "OTHER")
    if best_count > 0:
        return best_colour


    best = labels[-1] if labels else "OTHER"
    best_count = -1
    for label in labels:
        count = labels.count(label)
        if count >= best_count:
            best = label
            best_count = count
    return best


def rolling_median(samples, index):
    vals = sorted(sample[index] for sample in samples)
    n = len(vals)
    if n == 0:
        return MAX_SENSOR_RANGE
    if n % 2:
        return vals[n // 2]
    return 0.5 * (vals[n // 2 - 1] + vals[n // 2])


def record_rolling_new_cell(cell, travel_direction, samples):

    global blue_count, green_count, end_cell

    floor_vote = rolling_floor_vote(samples)
    sf = rolling_median(samples, 1)
    sl = rolling_median(samples, 2)
    sr = rolling_median(samples, 3)
    sb = rolling_median(samples, 4)


    front_dir = heading_dir
    left_dir = (heading_dir + 1) % 4
    right_dir = (heading_dir - 1) % 4
    rear_dir = (heading_dir + 2) % 4
    set_wall(cell, front_dir, sf < MAZE_ROLL_FRONT_WALL_THRESHOLD)
    set_wall(cell, left_dir, sl < MAZE_SIDE_WALL_THRESHOLD)
    set_wall(cell, right_dir, sr < MAZE_SIDE_WALL_THRESHOLD)
    set_wall(cell, rear_dir, sb < MAZE_REAR_WALL_THRESHOLD)


    set_wall(cell, (travel_direction + 2) % 4, False)

    if cell not in visited:
        visited.add(cell)
        if floor_vote in ("BLUE", "GREEN", "RED"):
            tile_by_cell[cell] = floor_vote
            if floor_vote == "BLUE":
                blue_count += 1
            elif floor_vote == "GREEN":
                green_count += 1
            else:
                end_cell = cell

        print(
            f"ROLL-SCAN {cardinal_name(cell)} "
            f"heading={DIR_NAMES[heading_dir]} floor={floor_vote} "
            f"walls(F/L/R/B)="
            f"{int(sf < MAZE_ROLL_FRONT_WALL_THRESHOLD)}/"
            f"{int(sl < MAZE_SIDE_WALL_THRESHOLD)}/"
            f"{int(sr < MAZE_SIDE_WALL_THRESHOLD)}/"
            f"{int(sb < MAZE_REAR_WALL_THRESHOLD)} "
            f"med={sf*1000:.0f}/{sl*1000:.0f}/{sr*1000:.0f}/{sb*1000:.0f}mm "
            f"samples={len(samples)} visited={len(visited)}/36 "
            f"B={blue_count} G={green_count}"
        )

    sync_frontier_births()


def plan_after_rolling_descend(target_cell, parent_cell, arrival_direction):

    if len(visited) >= MAZE_COLS * MAZE_ROWS:
        return ("FINISH", None, None)

    choices = open_unvisited_neighbors(target_cell, visited, arrival_direction)


    probe_action = update_frontier_debt_probe(target_cell, choices)
    if probe_action is not None:
        return probe_action

    if choices:
        checkpoint = choose_column_checkpoint(target_cell, choices)
        if checkpoint is not None:
            route_action = arm_frontier_debt_route(target_cell, checkpoint)
            if route_action is not None:
                direction, target, kind = route_action
                return ("MOVE", direction, target, kind)

        if frontier_debt_probe is None:
            debt = choose_frontier_debt_preemption(target_cell, choices)
            if debt is not None:
                start_frontier_debt_probe(target_cell, debt)

        direction, target = choices[0]
        if len(choices) > 1:
            option_text = ", ".join(
                f"{cardinal_name(nb)}(sweep={coverage_sweep_rank(nb)})"
                for d, nb in choices
            )
            print(
                f"BRANCH {cardinal_name(target_cell)}: "
                f"[{option_text}] -> {cardinal_name(target)} first"
            )
        return ("MOVE", direction, target, "DESCEND")

    direction = direction_between(target_cell, parent_cell)
    return ("MOVE", direction, parent_cell, "BACKTRACK")


def update_rolling_scan(target_cell, travel_direction, remaining, floor_label,
                        d_front, d_left, d_right, d_rear):

    global roll_scan_target, roll_scan_samples, roll_scan_done, roll_scan_action

    if roll_scan_target != target_cell:
        reset_roll_scan(target_cell)

    if roll_scan_done:
        return roll_scan_action

    if remaining <= MAZE_ROLL_SCAN_START:
        roll_scan_samples.append((floor_label, d_front, d_left, d_right, d_rear))

        if len(roll_scan_samples) > 6:
            roll_scan_samples.pop(0)

    should_commit = (
        len(roll_scan_samples) >= MAZE_ROLL_SCAN_MIN_SAMPLES and
        remaining <= MAZE_ROLL_SCAN_COMMIT
    )

    if remaining <= 0.014 and roll_scan_samples:
        should_commit = True

    if should_commit:
        record_rolling_new_cell(target_cell, travel_direction, roll_scan_samples)
        roll_scan_action = plan_after_rolling_descend(target_cell, current_cell, travel_direction)
        roll_scan_done = True

    return roll_scan_action


def can_start_early_deadend_bounce(action, travel_direction, remaining):


    return (
        action_is_translation_reversal(action, travel_direction) and
        action is not None and action[3] == "BACKTRACK" and
        remaining >= MAZE_BOUNCE_MIN_START_REMAINING
    )


def begin_early_deadend_bounce(target_cell, travel_direction, incoming_reverse):

    global bounce_source_cell, bounce_dead_cell, bounce_travel_direction
    global bounce_incoming_reverse, bounce_origin_l, bounce_origin_r, state

    bounce_source_cell = current_cell
    bounce_dead_cell = target_cell
    bounce_travel_direction = travel_direction
    bounce_incoming_reverse = incoming_reverse
    if incoming_reverse:
        bounce_origin_l = reverse_start_l
        bounce_origin_r = reverse_start_r
    else:
        bounce_origin_l = move_start_l
        bounce_origin_r = move_start_r


    set_wall(bounce_source_cell, bounce_travel_direction, False)
    state = "S2_BOUNCE_BRAKE"
    set_wheels(
        approach_zero(last_cmd_left, MAZE_BOUNCE_BRAKE_STEP),
        approach_zero(last_cmd_right, MAZE_BOUNCE_BRAKE_STEP),
    )
    print(
        f"EARLY-BOUNCE-BRAKE {cardinal_name(bounce_source_cell)} -> "
        f"{cardinal_name(bounce_dead_cell)} "
        f"dir={DIR_NAMES[bounce_travel_direction]}"
    )


def bounce_progress_from_source(enc_l, enc_r):

    signed = signed_forward_distance_from(
        bounce_origin_l, bounce_origin_r, enc_l, enc_r
    )
    return -signed if bounce_incoming_reverse else signed


def launch_early_bounce_return(now, enc_l, enc_r, pitch):

    global current_cell, arrival_dir_for_decision, maze_path_distance
    global bounce_return_start_l, bounce_return_start_r, bounce_return_distance
    global bounce_return_direction, bounce_return_reverse, bounce_return_launch_time
    global state

    progress = clamp(bounce_progress_from_source(enc_l, enc_r), 0.0, CELL_PITCH + 0.020)


    if abs(pitch) > MAZE_REVERSAL_PITCH_READY:
        set_wheels(0.0, 0.0)
        return False


    current_cell = bounce_dead_cell
    arrival_dir_for_decision = bounce_travel_direction
    if not dfs_stack or dfs_stack[-1] != current_cell:
        dfs_stack.append(current_cell)

    maze_path_distance += progress
    bounce_return_distance = progress
    bounce_return_start_l = enc_l
    bounce_return_start_r = enc_r
    bounce_return_direction = (bounce_travel_direction + 2) % 4
    bounce_return_reverse = not bounce_incoming_reverse
    bounce_return_launch_time = now
    reset_roll_scan(None)
    state = "S2_BOUNCE_RETURN"

    saved = max(0.0, 2.0 * (CELL_PITCH - progress))
    print(
        f"EARLY-BOUNCE-RETURN {cardinal_name(current_cell)} -> "
        f"{cardinal_name(bounce_source_cell)} turn={progress*1000:.0f}mm "
        f"saved~{saved*1000:.0f}mm"
    )
    return True


def clear_bounce_state():
    global bounce_source_cell, bounce_dead_cell, bounce_travel_direction
    global bounce_incoming_reverse, bounce_return_distance
    global bounce_return_direction, bounce_return_reverse, bounce_return_launch_time
    bounce_source_cell = None
    bounce_dead_cell = None
    bounce_travel_direction = None
    bounce_incoming_reverse = False
    bounce_return_distance = 0.0
    bounce_return_direction = None
    bounce_return_reverse = False
    bounce_return_launch_time = -1.0


def materialize_flow_action(parent_cell, action):

    if action is None:
        return None
    direction, target, kind = action
    if kind == "FRONTIER_ROUTE":
        if activate_frontier_route_first_step(parent_cell, target) is None:
            return None
        kind = "ROUTE"
    elif kind == "FRONTIER_DESCEND":
        if not activate_frontier_descend(parent_cell, target):
            return None
        kind = "DESCEND"
    return direction, target, kind


def bounce_parent_action():


    if bounce_source_cell is None or bounce_return_direction is None:
        return None
    return peek_after_backtrack_arrival(
        bounce_source_cell, bounce_return_direction
    )


def begin_bounce_parent_corner(action, remaining):


    global current_cell, arrival_dir_for_decision, maze_path_distance

    dead = current_cell
    parent = bounce_source_cell
    action = materialize_flow_action(parent, action)
    if action is None:
        return
    nxt_dir, nxt_target, nxt_kind = action
    incoming_dir = bounce_return_direction
    reverse_motion = bounce_return_reverse
    return_distance = bounce_return_distance

    set_wall(dead, incoming_dir, False)
    current_cell = parent
    arrival_dir_for_decision = incoming_dir
    maze_path_distance += return_distance
    if len(dfs_stack) > 1 and dfs_stack[-1] == dead:
        dfs_stack.pop()

    tag = "BOUNCE-CORNER-REV" if reverse_motion else "BOUNCE-CORNER-FWD"
    print(
        f"{tag} {cardinal_name(parent)} "
        f"{DIR_NAMES[incoming_dir]}->{DIR_NAMES[nxt_dir]} "
        f"R={remaining*1000:.0f}mm -> {cardinal_name(nxt_target)} "
        f"kind={nxt_kind}"
    )

    clear_bounce_state()
    reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
    configure_corner(
        incoming_dir, nxt_dir, nxt_target, nxt_kind, remaining, reverse_motion, known_flow=True
    )


def complete_bounce_parent_straight(action, enc_l, enc_r, overshoot):

    global current_cell, arrival_dir_for_decision, maze_path_distance
    global planned_direction, planned_target, move_kind, move_start_l, move_start_r
    global reverse_direction, reverse_target, reverse_kind
    global reverse_start_l, reverse_start_r, reverse_launch_start, reverse_launch_duration, state

    dead = current_cell
    parent = bounce_source_cell
    action = materialize_flow_action(parent, action)
    if action is None:
        return
    nxt_dir, nxt_target, nxt_kind = action
    incoming_dir = bounce_return_direction
    reverse_motion = bounce_return_reverse
    return_distance = bounce_return_distance

    set_wall(dead, incoming_dir, False)
    current_cell = parent
    arrival_dir_for_decision = incoming_dir
    maze_path_distance += return_distance
    if len(dfs_stack) > 1 and dfs_stack[-1] == dead:
        dfs_stack.pop()

    if reverse_motion:
        reverse_direction = nxt_dir
        reverse_target = nxt_target
        reverse_kind = nxt_kind
        reverse_start_l, reverse_start_r = carry_reverse_overshoot(
            enc_l, enc_r, overshoot
        )
        reverse_launch_start = -1.0
        state = "S2_REVERSE"
        tag = "BOUNCE-PASS-REV"
    else:
        planned_direction = nxt_dir
        planned_target = nxt_target
        move_kind = nxt_kind
        move_start_l, move_start_r = carry_forward_overshoot(
            enc_l, enc_r, overshoot
        )
        state = "S2_MOVE"
        tag = "BOUNCE-PASS-FWD"

    print(
        f"{tag} {cardinal_name(parent)} -> {cardinal_name(nxt_target)} "
        f"kind={nxt_kind}"
    )
    clear_bounce_state()
    reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)


def start_reverse_move(direction, target, kind, announce=True):


    global pending_reverse_target, pending_reverse_direction, pending_reverse_kind
    global reverse_target, reverse_direction, reverse_kind
    global reverse_start_l, reverse_start_r, reverse_launch_start, reverse_launch_duration
    global state

    reset_roll_scan(target if kind == "DESCEND" else None)
    pending_reverse_target = target
    pending_reverse_direction = direction
    pending_reverse_kind = kind

    common = 0.5 * (last_cmd_left + last_cmd_right)
    peak = max(abs(last_cmd_left), abs(last_cmd_right))
    pitch_now = imu.getRollPitchYaw()[1]
    quick_ok = (
        peak <= MAZE_HANDOVER_HIGH_SPEED and
        abs(pitch_now) <= MAZE_HANDOVER_DIRECT_PITCH and
        abs(maze_pitch_rate) <= math.radians(70.0)
    )

    if quick_ok:
        reverse_target = target
        reverse_direction = direction
        reverse_kind = kind
        reverse_start_l = left_encoder.getValue()
        reverse_start_r = right_encoder.getValue()
        reverse_launch_start = robot.getTime()
        reverse_launch_duration = MAZE_HANDOVER_QUICK_RAMP
        state = "S2_REVERSE"
        set_wheels(-MAZE_HANDOVER_QUICK_SPEED, -MAZE_HANDOVER_QUICK_SPEED)
        if announce:
            print(
                f"QUICK-REVERSE {cardinal_name(current_cell)} -> {cardinal_name(target)} "
                f"kind={kind} from={common:+.1f}rad/s"
            )
        return

    reverse_launch_duration = MAZE_REVERSE_RAMP_TIME_KNOWN
    state = "S2_REVERSAL"
    if announce:
        print(
            f"SMOOTH-REVERSE {cardinal_name(current_cell)} -> {cardinal_name(target)} "
            f"kind={kind} from={common:+.1f}rad/s (high-speed anti-tip)"
        )


def launch_reverse_from_prebraked_center(direction, target, kind, now, enc_l, enc_r, pitch):


    global reverse_target, reverse_direction, reverse_kind
    global reverse_start_l, reverse_start_r, reverse_launch_start, reverse_launch_duration, state

    set_wheels(0.0, 0.0)
    if abs(pitch) > MAZE_REVERSAL_PITCH_READY:
        start_reverse_move(direction, target, kind, announce=False)
        return

    reverse_target = target
    reverse_direction = direction
    reverse_kind = kind
    reverse_start_l = enc_l
    reverse_start_r = enc_r
    reverse_launch_start = now
    reverse_launch_duration = MAZE_REVERSE_RAMP_TIME_DISCOVERY
    state = "S2_REVERSE"
    print(
        f"PREBRAKED-REVERSE-LAUNCH {cardinal_name(current_cell)} -> "
        f"{cardinal_name(target)} pitch={math.degrees(pitch):+.1f}deg"
    )


def start_maze_move(direction, target, kind):


    global planned_direction, planned_target, move_kind
    global turn_stable_steps, move_start_l, move_start_r, state
    global forward_launch_start, forward_launch_duration
    global pending_forward_direction, pending_forward_target, pending_forward_kind

    reset_roll_scan(target if kind == "DESCEND" else None)
    delta = (direction - heading_dir) % 4
    if delta == 2:
        start_reverse_move(direction, target, kind)
        return

    planned_direction = direction
    planned_target = target
    move_kind = kind
    turn_stable_steps = 0

    if delta == 0:
        common = 0.5 * (last_cmd_left + last_cmd_right)
        peak = max(abs(last_cmd_left), abs(last_cmd_right))
        pitch_now = imu.getRollPitchYaw()[1]
        changing_from_reverse = common < -0.25
        quick_ok = (
            changing_from_reverse and
            peak <= MAZE_HANDOVER_HIGH_SPEED and
            abs(pitch_now) <= MAZE_HANDOVER_DIRECT_PITCH and
            abs(maze_pitch_rate) <= math.radians(70.0)
        )

        if quick_ok:
            move_start_l = left_encoder.getValue()
            move_start_r = right_encoder.getValue()
            forward_launch_start = robot.getTime()
            forward_launch_duration = MAZE_HANDOVER_QUICK_RAMP
            state = "S2_MOVE"
            set_wheels(MAZE_HANDOVER_QUICK_SPEED, MAZE_HANDOVER_QUICK_SPEED)
            print(
                f"QUICK-FORWARD {cardinal_name(current_cell)} -> {cardinal_name(target)} "
                f"kind={kind} from={common:+.1f}rad/s"
            )
            return

        if changing_from_reverse and peak > MAZE_HANDOVER_HIGH_SPEED:
            pending_forward_direction = direction
            pending_forward_target = target
            pending_forward_kind = kind
            state = "S2_FORWARD_HANDOVER"
            print(
                f"SMOOTH-FORWARD {cardinal_name(current_cell)} -> {cardinal_name(target)} "
                f"kind={kind} from={common:+.1f}rad/s (high-speed anti-tip)"
            )
            return


        move_start_l = left_encoder.getValue()
        move_start_r = right_encoder.getValue()
        forward_launch_start = -1.0
        state = "S2_MOVE"
        return


    set_wheels(0.0, 0.0)
    forward_launch_start = -1.0
    state = "S2_TURN"


def plan_after_known_arrival(arrival_direction=None):

    reference_dir = arrival_dir_for_decision if arrival_direction is None else arrival_direction
    choices = open_unvisited_neighbors(current_cell, visited, reference_dir)
    if choices:
        checkpoint = choose_column_checkpoint(current_cell, choices)
        if checkpoint is not None:
            route_action = arm_frontier_debt_route(current_cell, checkpoint)
            if route_action is not None:
                direction, target, _ = route_action
                start_maze_move(direction, target, "ROUTE")
                return

        direction, target = choices[0]
        if len(choices) > 1:
            option_text = ", ".join(
                f"{cardinal_name(nb)}(sweep={coverage_sweep_rank(nb)})"
                for d, nb in choices
            )
            print(
                f"BRANCH {cardinal_name(current_cell)}: "
                f"[{option_text}] -> {cardinal_name(target)} first"
            )
        start_maze_move(direction, target, "DESCEND")
    elif endgame_frontier_active():

        start_frontier_plan(current_cell, reference_dir)
    elif len(dfs_stack) > 1:


        start_exhausted_frontier_plan(current_cell, reference_dir, dfs_stack[:])
    else:


        start_exhausted_frontier_plan(current_cell, reference_dir, dfs_stack[:])


def finish_maze_exploration():
    global exploration_finished, route_queue, route_mode, route_frontier_child, state
    global route_stack_restore
    exploration_finished = True

    path = bfs_path(current_cell, KNOWN_END_CELL)
    print_maze_summary()
    if end_cell != KNOWN_END_CELL:
        print(
            f"NOTE: fixed end is {cardinal_name(KNOWN_END_CELL)}; "
            f"camera RED confirmation={cardinal_name(end_cell) if end_cell else 'not seen'}"
        )
    if path is None:
        print("ERROR: BFS could not find a sensed-open route to the fixed end cell. Stopping.")
        set_wheels(0.0, 0.0)
        state = "ERROR"
        return

    route_mode = "END"
    route_frontier_child = None
    route_stack_restore = None
    route_queue = deque(path)
    print(f"Exploration complete. BFS route to fixed end has {len(path)} cell moves.")
    if not route_queue:
        finish_route_arrival()
    else:
        nxt = route_queue.popleft()
        start_maze_move(direction_between(current_cell, nxt), nxt, "ROUTE")


def peek_after_backtrack_arrival(target_cell, arrival_direction):

    choices = open_unvisited_neighbors(target_cell, visited, arrival_direction)
    if choices:
        direction, target = choices[0]
        return direction, target, "DESCEND"

    if not endgame_frontier_active():
        stack_after = dfs_stack[:-1] if len(dfs_stack) > 1 else dfs_stack[:]
        return preview_exhausted_action(target_cell, arrival_direction, stack_after)


    return preview_frontier_action(target_cell)


def forward_known_arrival_action():

    if move_kind == "BACKTRACK":
        return peek_after_backtrack_arrival(planned_target, planned_direction)
    if move_kind == "ROUTE":
        if route_queue:
            target = route_queue[0]
            return (direction_between(planned_target, target), target, "ROUTE")
        return frontier_descend_action(planned_target)
    return None


def forward_pass_through_plan():

    action = forward_known_arrival_action()
    if action is not None and action[0] == planned_direction:
        return action
    return None


def reverse_known_arrival_action():

    if reverse_kind == "BACKTRACK":
        return peek_after_backtrack_arrival(reverse_target, reverse_direction)
    if reverse_kind == "ROUTE":
        if route_queue:
            target = route_queue[0]
            return (direction_between(reverse_target, target), target, "ROUTE")
        return frontier_descend_action(reverse_target)
    return None


def reverse_pass_through_plan():

    action = reverse_known_arrival_action()
    travel_dir = reverse_direction
    if action is not None and action[0] == travel_dir:
        return action
    return None


def carry_forward_overshoot(enc_l, enc_r, overshoot):


    extra = max(0.0, overshoot) / WHEEL_RADIUS
    return enc_l - extra, enc_r - extra


def carry_reverse_overshoot(enc_l, enc_r, overshoot):
    extra = max(0.0, overshoot) / WHEEL_RADIUS
    return enc_l + extra, enc_r + extra


def command_rolling_corner(left_turn, radius, outer_speed, reverse=False):


    radius = max(1e-4, radius)
    ratio = (radius - WHEEL_HALF_TRACK) / (radius + WHEEL_HALF_TRACK)
    inner = outer_speed * ratio
    if not reverse:
        if left_turn:
            set_wheels(inner, outer_speed)
        else:
            set_wheels(outer_speed, inner)
    else:
        if left_turn:
            set_wheels(-outer_speed, -inner)
        else:
            set_wheels(-inner, -outer_speed)


def quarter_turn(direction_in, direction_out):
    return (direction_out - direction_in) % 4 in (1, 3)


def configure_corner(incoming_dir, nxt_dir, nxt_target, nxt_kind, remaining, reverse, known_flow=False):


    global corner_left, corner_radius, corner_next_direction
    global corner_next_target, corner_next_kind, corner_reverse, corner_known_flow, state
    global corner_prev_err

    corner_left = ((nxt_dir - incoming_dir) % 4) == 1
    corner_radius = remaining
    corner_next_direction = nxt_dir
    corner_next_target = nxt_target
    corner_next_kind = nxt_kind
    corner_reverse = reverse
    corner_known_flow = known_flow
    corner_heading = (nxt_dir + 2) % 4 if reverse else nxt_dir
    corner_prev_err = wrap_pi(DIR_YAW[corner_heading] - yaw)
    state = "S2_CORNER"
    outer = MAZE_CORNER_OUTER_MAX_KNOWN if known_flow else MAZE_CORNER_OUTER_MAX
    command_rolling_corner(
        corner_left, corner_radius, outer, reverse=corner_reverse
    )


def can_start_corner_to(action_dir, target_cell, remaining, incoming_dir):

    if not quarter_turn(incoming_dir, action_dir):
        return False
    if not (MAZE_CORNER_MIN_RADIUS <= remaining <= MAZE_CORNER_MAX_RADIUS):
        return False
    if target_cell is None or not inside_maze(target_cell):
        return False
    nxt = neighbor(target_cell, action_dir)
    if not inside_maze(nxt):
        return False
    return walls[target_cell][action_dir] is False


def can_start_rolling_corner(action, incoming_direction, remaining):

    if action is None or action[0] != "MOVE":
        return False
    _, nxt_dir, nxt_target, _ = action
    if planned_target is None or nxt_target != neighbor(planned_target, nxt_dir):
        return False
    return can_start_corner_to(nxt_dir, planned_target, remaining, incoming_direction)


def begin_rolling_corner(action, remaining, enc_l, enc_r):

    global current_cell, maze_path_distance, arrival_dir_for_decision

    _, nxt_dir, nxt_target, nxt_kind = action
    incoming_dir = planned_direction
    source = current_cell
    entered = planned_target

    set_wall(source, incoming_dir, False)
    current_cell = entered
    arrival_dir_for_decision = incoming_dir
    maze_path_distance += CELL_PITCH
    if move_kind == "DESCEND":
        dfs_stack.append(current_cell)

    print(
        f"ROLL-CORNER-FWD {cardinal_name(current_cell)} "
        f"{DIR_NAMES[incoming_dir]}->{DIR_NAMES[nxt_dir]} "
        f"R={remaining*1000:.0f}mm -> {cardinal_name(nxt_target)} "
        f"kind={nxt_kind}"
    )
    reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
    configure_corner(incoming_dir, nxt_dir, nxt_target, nxt_kind, remaining, False)


def begin_known_forward_corner(action, remaining):

    global current_cell, maze_path_distance, arrival_dir_for_decision

    incoming_dir = planned_direction
    source = current_cell
    entered = planned_target
    action = materialize_flow_action(entered, action)
    if action is None:
        return
    nxt_dir, nxt_target, nxt_kind = action

    set_wall(source, incoming_dir, False)
    current_cell = entered
    arrival_dir_for_decision = incoming_dir
    maze_path_distance += CELL_PITCH

    if move_kind == "BACKTRACK" and len(dfs_stack) > 1:
        dfs_stack.pop()
    elif move_kind == "ROUTE":
        if route_queue and route_queue[0] == nxt_target:
            route_queue.popleft()

    print(
        f"ROLL-CORNER-KNOWN-FWD {cardinal_name(current_cell)} "
        f"{DIR_NAMES[incoming_dir]}->{DIR_NAMES[nxt_dir]} "
        f"R={remaining*1000:.0f}mm -> {cardinal_name(nxt_target)} "
        f"kind={nxt_kind}"
    )
    reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
    configure_corner(incoming_dir, nxt_dir, nxt_target, nxt_kind, remaining, False, known_flow=True)


def begin_reverse_corner(action, remaining, from_new_scan):

    global current_cell, maze_path_distance, arrival_dir_for_decision

    incoming_dir = reverse_direction
    source = current_cell
    entered = reverse_target

    if from_new_scan:
        _, nxt_dir, nxt_target, nxt_kind = action
    else:
        action = materialize_flow_action(entered, action)
        if action is None:
            return
        nxt_dir, nxt_target, nxt_kind = action

    set_wall(source, incoming_dir, False)
    current_cell = entered
    arrival_dir_for_decision = incoming_dir
    maze_path_distance += CELL_PITCH

    if reverse_kind == "DESCEND":
        dfs_stack.append(current_cell)
    elif reverse_kind == "BACKTRACK" and len(dfs_stack) > 1:
        dfs_stack.pop()
    elif reverse_kind == "ROUTE":
        if route_queue and route_queue[0] == nxt_target:
            route_queue.popleft()

    tag = "ROLL-CORNER-REV" if from_new_scan else "ROLL-CORNER-KNOWN-REV"
    print(
        f"{tag} {cardinal_name(current_cell)} "
        f"{DIR_NAMES[incoming_dir]}->{DIR_NAMES[nxt_dir]} "
        f"R={remaining*1000:.0f}mm -> {cardinal_name(nxt_target)} "
        f"kind={nxt_kind}"
    )
    reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
    configure_corner(incoming_dir, nxt_dir, nxt_target, nxt_kind, remaining, True, known_flow=(not from_new_scan))


def finish_rolling_corner(enc_l, enc_r):

    global heading_dir, planned_direction, planned_target, move_kind
    global move_start_l, move_start_r, reverse_direction, reverse_target
    global reverse_kind, reverse_start_l, reverse_start_r, state

    progress = corner_radius / WHEEL_RADIUS

    if not corner_reverse:
        heading_dir = corner_next_direction
        planned_direction = corner_next_direction
        planned_target = corner_next_target
        move_kind = corner_next_kind
        move_start_l = enc_l - progress
        move_start_r = enc_r - progress
        state = "S2_MOVE"
        exit_speed = (
            MAZE_CORNER_EXIT_SPEED_KNOWN
            if corner_known_flow and corner_next_kind != "DESCEND"
            else MAZE_CORNER_EXIT_SPEED
        )
        set_wheels(exit_speed, exit_speed)
    else:

        heading_dir = (corner_next_direction + 2) % 4
        reverse_direction = corner_next_direction
        reverse_target = corner_next_target
        reverse_kind = corner_next_kind
        reverse_start_l = enc_l + progress
        reverse_start_r = enc_r + progress
        state = "S2_REVERSE"
        exit_speed = (
            MAZE_CORNER_EXIT_SPEED_KNOWN
            if corner_known_flow and corner_next_kind != "DESCEND"
            else MAZE_CORNER_EXIT_SPEED
        )
        set_wheels(-exit_speed, -exit_speed)


while robot.step(TIME_STEP) != -1:
    now = robot.getTime()
    previous_control_state = state


    d_fl = sensors["ds_front_left"].getValue()
    d_f = sensors["ds_front"].getValue()
    d_fr = sensors["ds_front_right"].getValue()
    d_l = sensors["ds_left"].getValue()
    d_r = sensors["ds_right"].getValue()
    d_b = sensors["ds_rear"].getValue()
    roll, pitch, yaw = imu.getRollPitchYaw()
    if maze_prev_pitch is None:
        raw_pitch_rate = 0.0
    else:
        raw_pitch_rate = (pitch - maze_prev_pitch) / (TIME_STEP / 1000.0)
    maze_pitch_rate = 0.65 * maze_pitch_rate + 0.35 * raw_pitch_rate
    maze_prev_pitch = pitch
    enc_l = left_encoder.getValue()
    enc_r = right_encoder.getValue()

    rgb_r, rgb_g, rgb_b = central_average_rgb(floor_camera)
    floor = classify_floor_colour(rgb_r, rgb_g, rgb_b)


    if state == "STARTUP_CLASSIFY":
        if floor == "RED" and startup_transition_candidate(d_f, d_l, d_r, d_b):
            set_wheels(0.0, 0.0)
            state = "STARTUP_S2_PROBE"
            startup_probe_stable = 0
            print(
                "STARTUP S2-PROBE: RED + transition-like geometry; "
                "aligning to +Y for confirmation "
                f"F/L/R/Bk={d_f*1000:.0f}/{d_l*1000:.0f}/"
                f"{d_r*1000:.0f}/{d_b*1000:.0f}mm"
            )
        else:
            state = "GOAL_SEEK"
            progress_ref_time = now
            progress_ref_x = s1_x
            progress_ref_y = s1_y
            print(
                "STARTUP SECTION-1: normal start geometry "
                f"floor={floor} F/L/R/Bk={d_f*1000:.0f}/{d_l*1000:.0f}/"
                f"{d_r*1000:.0f}/{d_b*1000:.0f}mm"
            )

    if state == "STARTUP_S2_PROBE":
        target = DIR_YAW[DIR_N]
        err = wrap_pi(target - yaw)
        if abs(err) <= MAZE_TURN_TOL:
            set_wheels(0.0, 0.0)
            startup_probe_stable += 1
            if startup_probe_stable >= MAZE_TURN_STABLE_STEPS:
                if floor == "RED" and startup_transition_confirmed(d_f, d_l, d_r, d_b):
                    state = "S2_LEAVE_RED"
                    entry_nonred_steps = 0
                    print(
                        "STARTUP DIRECT-S2 CONFIRMED: transition RED chamber; "
                        "Section 1 skipped. Driving off transition tile..."
                    )
                else:
                    state = "GOAL_SEEK"
                    progress_ref_time = now
                    progress_ref_x = s1_x
                    progress_ref_y = s1_y
                    print(
                        "STARTUP S2-PROBE REJECTED: geometry is not the aligned "
                        "transition chamber; continuing Section 1."
                    )
        else:
            startup_probe_stable = 0
            speed = clamp(MAZE_K_TURN * abs(err), MAZE_TURN_MIN, MAZE_TURN_MAX)
            turn_in_place(err > 0.0, speed)


    if state in ("SETTLE", "GOAL_SEEK", "WALL_FOLLOW", "CLEARANCE_BACKOFF", "CLEARANCE_PIVOT", "RECOVERY", "S1_SCAN_ROTATE", "S1_SCAN_ALIGN", "S1_SCAN_ADVANCE"):
        if s1_last_l is None:
            s1_last_l = enc_l
            s1_last_r = enc_r
            progress_ref_time = now
        else:
            dl = enc_l - s1_last_l
            dr = enc_r - s1_last_r
            s1_last_l = enc_l
            s1_last_r = enc_r
            ds = WHEEL_RADIUS * 0.5 * (dl + dr)
            s1_path_distance += abs(ds)
            s1_x += ds * math.cos(yaw)
            s1_y += ds * math.sin(yaw)

        s1_map_update(s1_x, s1_y, yaw, (d_f,d_fl,d_fr,d_l,d_r,d_b))

        if floor == "WHITE":
            left_start_tile = True


        if (left_start_tile and floor == "RED" and
                s1_distance_to_goal(s1_x,s1_y) > S1_GOAL_RED_ACCEPT_RADIUS and
                now-s1_false_red_last_log > 1.5):
            s1_false_red_last_log=now
            print(f"S1 FALSE-RED-REJECTED at t={now:.2f}s "
                  f"pos=({s1_x:+.2f},{s1_y:+.2f}) "
                  f"goalDist={s1_distance_to_goal(s1_x,s1_y):.2f}m")
        if (left_start_tile and floor == "RED" and state != "SETTLE" and
                s1_distance_to_goal(s1_x,s1_y) <= S1_GOAL_RED_ACCEPT_RADIUS):
            set_wheels(0.0, 0.0)
            state = "S2_ALIGN_ENTRY"
            entry_align_stable = 0
            s1_map_odds.clear()
            s1_map_visits.clear()
            s1_map_recovery_points.clear()
            s1_map_waypoint = None
            s1_map_route.clear()
            s1_map_active = False
            s1_map_direct_clear_since = None
            s1_map_last_advance = -100.0
            s1_scan_pending=False
            s1_scan_pending_reason=None
            s1_scan_candidates.clear()
            print(
                f"\nSECTION 1 COMPLETE at t={now:.2f}s | "
                f"path={s1_path_distance:.2f} m | odom=({s1_x:.2f},{s1_y:.2f})"
            )
            print("Aligning with maze entrance (+Y / 90 deg)...\n")


    if state in ("GOAL_SEEK","WALL_FOLLOW") and left_start_tile:
        scan_ready, scan_cancel = s1_scan_failure_decision(
            now, s1_x, s1_y, s1_scan_pending, s1_scan_pending_at,
            s1_scan_pending_origin, s1_scan_pending_goal_distance,
            s1_scan_pending_reason, s1_map_recent_corner_count(s1_x,s1_y,now),
            s1_scan_stage_safe(d_f,d_fl,d_fr,d_l,d_r,d_b),
            s1_scan_cooldown_until, s1_map_active, len(s1_map_route),
            s1_map_last_advance)
        if scan_cancel is not None:
            s1_scan_pending=False
            s1_scan_pending_reason=None
            print(f"S1 JUNCTION-SCAN-CANCEL at t={now:.2f}s reason={scan_cancel}")
        if scan_ready:
            s1_scan_pending=False
            s1_scan_pending_reason=None
            s1_scan_cooldown_until=now+S1_SCAN_COOLDOWN
            s1_scan_start_time=now
            s1_scan_previous_yaw=yaw
            s1_scan_sample_yaw=yaw
            s1_scan_total_angle=0.0
            s1_scan_candidates=[]
            s1_scan_align_stable=0
            state="S1_SCAN_ROTATE"
            set_wheels(-S1_SCAN_SPEED,S1_SCAN_SPEED)
            print(f"S1 JUNCTION-SCAN-START at t={now:.2f}s "
                  f"pos=({s1_x:+.2f},{s1_y:+.2f}) "
                  f"goalDist={s1_distance_to_goal(s1_x,s1_y):.2f}m "
                  f"wheelSpeed={S1_SCAN_SPEED:.1f}rad/s")

    if state == "SETTLE":
        set_wheels(0.0, 0.0)
        if now >= SETTLE_TIME:
            state = "GOAL_SEEK"
            progress_ref_time = now
            progress_ref_x = s1_x
            progress_ref_y = s1_y

    elif state == "GOAL_SEEK":
        target_yaw = s1_map_navigation_heading(
            s1_x, s1_y, yaw, now, d_f, d_fl, d_fr, d_l, d_r,
            mode='GOAL_SEEK')
        err = wrap_pi(target_yaw - yaw)
        blocked = (
            d_f < S1_FRONT_BLOCK or
            d_fl < S1_DIAG_BLOCK or
            d_fr < S1_DIAG_BLOCK
        )


        if s1_nav_mode == "FAST":
            if (s1_fast_needs_robust(d_f, d_fl, d_fr)
                    or s1_goal_side_sweep_risk(d_l, d_r, err)):
                side_sweep = s1_goal_side_sweep_risk(d_l, d_r, err)
                s1_nav_mode = "ROBUST"
                s1_robust_clear_start_time = None
                escape_left = s1_choose_escape_left(d_f, d_fl, d_fr, d_l, d_r)
                s1_escape_resume_wall_episode = False
                s1_loop_escape_active = False
                escape_start_time = now
                escape_phase_start_time = now
                escape_clear_steps = 0
                escape_cycles = 0
                escape_backoff_l = enc_l
                escape_backoff_r = enc_r
                progress_ref_time = now
                progress_ref_x = s1_x
                progress_ref_y = s1_y
                if d_b > S1_ESCAPE_REAR_START:
                    state = "CLEARANCE_BACKOFF"
                    set_wheels(-S1_ESCAPE_BACKOFF_SPEED, -S1_ESCAPE_BACKOFF_SPEED)
                    phase = "BACKOFF"
                else:
                    state = "CLEARANCE_PIVOT"
                    turn_in_place(escape_left, S1_ESCAPE_TURN_SPEED)
                    phase = "PIVOT"
                print(
                    f"S1 FAST->ROBUST at t={now:.2f}s "
                    f"reason={'side-sweep' if side_sweep else 'corner-danger'} "
                    f"phase={phase} turn={'L' if escape_left else 'R'} "
                    f"F/FL/FR={d_f*1000:.0f}/{d_fl*1000:.0f}/{d_fr*1000:.0f}mm"
                )
            elif blocked:

                open_left = 0.65 * d_l + 0.35 * d_fl
                open_right = 0.65 * d_r + 0.35 * d_fr
                if open_left >= open_right:
                    wall_side = "right"
                    turn_in_place(True)
                else:
                    wall_side = "left"
                    turn_in_place(False)
                wall_start_time = now
                wall_hit_goal_distance = s1_distance_to_goal(s1_x, s1_y)
                wall_hit_cross_track = s1_mline_cross_track(s1_x, s1_y)
                s1_loop_trace.clear()
                s1_loop_trace.append((s1_x, s1_y, wall_hit_goal_distance, s1_path_distance, now))
                s1_loop_last_sample_path = s1_path_distance
                state = "WALL_FOLLOW"
                progress_ref_time = now
                progress_ref_x = s1_x
                progress_ref_y = s1_y
            else:
                if abs(err) > math.radians(55):
                    turn_in_place(err > 0.0)
                else:
                    correction = clamp(S1_K_HEADING * err, -3.0, 3.0)
                    forward_clearance = min(d_f, d_fl, d_fr)
                    side_clearance = min(d_l, d_r)
                    if forward_clearance > 0.300 and side_clearance > 0.160:
                        requested_speed = S1_CRUISE_FAST
                    elif forward_clearance > 0.220 and side_clearance > 0.105:
                        requested_speed = S1_CRUISE_MEDIUM
                    else:
                        requested_speed = S1_CRUISE_SPEED
                    base_speed = steering_preserving_base(requested_speed, correction)
                    set_wheels(base_speed - correction, base_speed + correction)


        else:
            if (s1_clearance_danger(d_f, d_fl, d_fr, d_l, d_r)
                    or s1_goal_side_sweep_risk(d_l, d_r, err)):
                s1_robust_clear_start_time = None
                escape_left = s1_choose_escape_left(d_f, d_fl, d_fr, d_l, d_r)
                s1_escape_resume_wall_episode = False
                s1_loop_escape_active = False
                escape_start_time = now
                escape_phase_start_time = now
                escape_clear_steps = 0
                escape_cycles = 0
                escape_backoff_l = enc_l
                escape_backoff_r = enc_r
                progress_ref_time = now
                progress_ref_x = s1_x
                progress_ref_y = s1_y
                if d_b > S1_ESCAPE_REAR_START:
                    state = "CLEARANCE_BACKOFF"
                    set_wheels(-S1_ESCAPE_BACKOFF_SPEED, -S1_ESCAPE_BACKOFF_SPEED)
                    phase = "BACKOFF"
                else:
                    state = "CLEARANCE_PIVOT"
                    turn_in_place(escape_left, S1_ESCAPE_TURN_SPEED)
                    phase = "PIVOT"
                print(
                    f"S1 CLEARANCE-RECOVERY at t={now:.2f}s from=GOAL_SEEK "
                    f"phase={phase} turn={'L' if escape_left else 'R'} "
                    f"F/FL/FR/L/R/Bk={d_f*1000:.0f}/{d_fl*1000:.0f}/{d_fr*1000:.0f}/"
                    f"{d_l*1000:.0f}/{d_r*1000:.0f}/{d_b*1000:.0f}mm"
                )
            elif blocked:
                s1_robust_clear_start_time = None
                open_left = 0.65 * d_l + 0.35 * d_fl
                open_right = 0.65 * d_r + 0.35 * d_fr
                if open_left >= open_right:
                    wall_side = "right"
                    turn_in_place(True)
                else:
                    wall_side = "left"
                    turn_in_place(False)
                wall_start_time = now
                wall_hit_goal_distance = s1_distance_to_goal(s1_x, s1_y)
                wall_hit_cross_track = s1_mline_cross_track(s1_x, s1_y)
                s1_loop_trace.clear()
                s1_loop_trace.append((s1_x, s1_y, wall_hit_goal_distance, s1_path_distance, now))
                s1_loop_last_sample_path = s1_path_distance
                state = "WALL_FOLLOW"
                progress_ref_time = now
                progress_ref_x = s1_x
                progress_ref_y = s1_y
            else:
                if abs(err) > math.radians(55):
                    turn_in_place(err > 0.0)
                else:
                    correction = clamp(S1_K_HEADING * err, -3.0, 3.0)
                    forward_clearance = min(d_f, d_fl, d_fr)
                    side_clearance = min(d_l, d_r)
                    if forward_clearance > 0.300 and side_clearance > 0.160:
                        requested_speed = S1_CRUISE_FAST
                    elif forward_clearance > 0.220 and side_clearance > 0.105:
                        requested_speed = S1_CRUISE_MEDIUM
                    else:
                        requested_speed = S1_CRUISE_SPEED
                    base_speed = steering_preserving_base(requested_speed, correction)
                    set_wheels(base_speed - correction, base_speed + correction)


                s1_robust_clear_start_time = None

    elif state == "WALL_FOLLOW":
        elapsed = now - wall_start_time
        goal_distance = s1_distance_to_goal(s1_x, s1_y)
        made_progress = goal_distance < wall_hit_goal_distance - S1_PROGRESS_MARGIN

        if s1_nav_mode == "FAST":
            if (s1_fast_needs_robust(d_f, d_fl, d_fr)
                    or s1_wall_corner_sweep_risk(d_f, d_fl, d_fr, d_l, d_r)):
                s1_nav_mode = "ROBUST"
                s1_robust_clear_start_time = None

                s1_escape_resume_wall_episode = True
                s1_loop_escape_active = False
                escape_left = (wall_side == "right")
                escape_start_time = now
                escape_phase_start_time = now
                escape_clear_steps = 0
                escape_cycles = 0
                escape_backoff_l = enc_l
                escape_backoff_r = enc_r
                progress_ref_time = now
                progress_ref_x = s1_x
                progress_ref_y = s1_y
                if d_b > S1_ESCAPE_REAR_START:
                    state = "CLEARANCE_BACKOFF"
                    set_wheels(-S1_ESCAPE_BACKOFF_SPEED, -S1_ESCAPE_BACKOFF_SPEED)
                    phase = "BACKOFF"
                else:
                    state = "CLEARANCE_PIVOT"
                    turn_in_place(escape_left, S1_ESCAPE_TURN_SPEED)
                    phase = "PIVOT"
                print(
                    f"S1 FAST->ROBUST at t={now:.2f}s reason=corner-danger "
                    f"phase={phase} follow={wall_side} "
                    f"F/FL/FR={d_f*1000:.0f}/{d_fl*1000:.0f}/{d_fr*1000:.0f}mm"
                )
            else:

                if d_f < S1_FRONT_HARD or (d_fl < 0.050 and d_fr < 0.050):
                    turn_in_place(wall_side == "right")
                else:
                    if wall_side == "left":
                        side_distance = min(d_l, d_fl)
                        error = S1_SIDE_TARGET - side_distance
                        correction = clamp(-S1_K_SIDE * error, -2.0, 2.0)
                    else:
                        side_distance = min(d_r, d_fr)
                        error = S1_SIDE_TARGET - side_distance
                        correction = clamp(S1_K_SIDE * error, -2.0, 2.0)
                    speed = S1_WALL_SPEED if d_f >= 0.165 else 3.0
                    set_wheels(speed - correction, speed + correction)

                target_yaw = s1_goal_heading(s1_x, s1_y)
                goal_err = abs(wrap_pi(target_yaw - yaw))
                clear_ahead = (
                    d_f > S1_LEAVE_FRONT_CLEAR and
                    d_fl > S1_LEAVE_DIAG_CLEAR and
                    d_fr > S1_LEAVE_DIAG_CLEAR
                )

                if (
                    elapsed > S1_MIN_WALL_TIME and made_progress and clear_ahead and
                    goal_err < math.radians(40)
                ):
                    state = "GOAL_SEEK"
                    wall_side = None
                    progress_ref_time = now
                    progress_ref_x = s1_x
                    progress_ref_y = s1_y
                elif elapsed > 7.0 and clear_ahead:
                    state = "GOAL_SEEK"
                    wall_side = None
                    progress_ref_time = now
                    progress_ref_x = s1_x
                    progress_ref_y = s1_y
                elif (
                    elapsed > S1_FAST_WALL_ESCALATE_TIME and
                    goal_distance > wall_hit_goal_distance - S1_FAST_WALL_MIN_PROGRESS
                ):


                    s1_nav_mode = "ROBUST"
                    wall_start_time = now
                    wall_hit_goal_distance = goal_distance
                    wall_hit_cross_track = s1_mline_cross_track(s1_x, s1_y)
                    print(
                        f"S1 FAST->ROBUST at t={now:.2f}s reason=poor-wall-progress"
                    )

        else:


            if s1_path_distance - s1_loop_last_sample_path >= S1_LOOP_SAMPLE_DISTANCE:
                s1_loop_trace.append((s1_x, s1_y, goal_distance, s1_path_distance, now))
                s1_loop_last_sample_path = s1_path_distance

            loop_revisit = None
            if now >= s1_loop_cooldown_until:
                loop_revisit = s1_find_loop_revisit(
                    s1_loop_trace, s1_x, s1_y, goal_distance, s1_path_distance, now
                )

            if loop_revisit is not None:
                old_side = wall_side


                escape_left = (old_side == "right")
                wall_side = "left" if old_side == "right" else "right"
                escape_start_time = now
                escape_phase_start_time = now
                escape_clear_steps = 0
                escape_cycles = 0
                escape_backoff_l = enc_l
                escape_backoff_r = enc_r
                s1_loop_escape_active = True
                s1_escape_resume_wall_episode = False
                s1_loop_cooldown_until = now + S1_LOOP_COOLDOWN
                s1_loop_trace.clear()
                s1_loop_trace.append((s1_x, s1_y, goal_distance, s1_path_distance, now))
                s1_loop_last_sample_path = s1_path_distance
                progress_ref_time = now
                progress_ref_x = s1_x
                progress_ref_y = s1_y
                if d_b > S1_ESCAPE_REAR_START:
                    state = "CLEARANCE_BACKOFF"
                    set_wheels(-S1_ESCAPE_BACKOFF_SPEED, -S1_ESCAPE_BACKOFF_SPEED)
                    phase = "BACKOFF"
                else:
                    state = "CLEARANCE_PIVOT"
                    turn_in_place(escape_left, S1_ESCAPE_TURN_SPEED)
                    phase = "PIVOT"
                _, _, _, old_path, old_time, goal_gain = loop_revisit
                s1_scan_pending=True
                s1_scan_pending_at=now
                s1_scan_pending_origin=(s1_x,s1_y)
                s1_scan_pending_goal_distance=s1_distance_to_goal(s1_x,s1_y)
                s1_scan_pending_reason='loop-revisit'
                print(
                    f"S1 LOOP-BREAK at t={now:.2f}s side={old_side}->{wall_side} "
                    f"phase={phase} revisit={S1_LOOP_REVISIT_RADIUS*1000:.0f}mm "
                    f"travel={(s1_path_distance-old_path):.2f}m "
                    f"goalGain={goal_gain*1000:.0f}mm age={now-old_time:.1f}s"
                )

            elif (s1_clearance_danger(d_f, d_fl, d_fr, d_l, d_r)
                    or (now >= s1_recovery_soft_hold_until and
                        s1_wall_corner_sweep_risk(d_f, d_fl, d_fr, d_l, d_r))):
                s1_robust_clear_start_time = None
                s1_escape_resume_wall_episode = True
                s1_loop_escape_active = False
                escape_left = (wall_side == "right")
                escape_start_time = now
                escape_phase_start_time = now
                escape_clear_steps = 0
                escape_cycles = 0
                escape_backoff_l = enc_l
                escape_backoff_r = enc_r
                progress_ref_time = now
                progress_ref_x = s1_x
                progress_ref_y = s1_y
                if d_b > S1_ESCAPE_REAR_START:
                    state = "CLEARANCE_BACKOFF"
                    set_wheels(-S1_ESCAPE_BACKOFF_SPEED, -S1_ESCAPE_BACKOFF_SPEED)
                    phase = "BACKOFF"
                else:
                    state = "CLEARANCE_PIVOT"
                    turn_in_place(escape_left, S1_ESCAPE_TURN_SPEED)
                    phase = "PIVOT"
                print(
                    f"S1 CLEARANCE-RECOVERY at t={now:.2f}s from=WALL_FOLLOW "
                    f"phase={phase} follow={wall_side} turn={'L' if escape_left else 'R'} "
                    f"F/FL/FR/L/R/Bk={d_f*1000:.0f}/{d_fl*1000:.0f}/{d_fr*1000:.0f}/"
                    f"{d_l*1000:.0f}/{d_r*1000:.0f}/{d_b*1000:.0f}mm"
                )
            elif d_f < S1_FRONT_HARD or (d_fl < 0.050 and d_fr < 0.050):
                turn_in_place(wall_side == "right")
            else:
                if wall_side == "left":
                    side_distance = min(d_l, d_fl)
                    error = S1_SIDE_TARGET - side_distance
                    correction = clamp(-S1_K_SIDE * error, -2.0, 2.0)
                else:
                    side_distance = min(d_r, d_fr)
                    error = S1_SIDE_TARGET - side_distance
                    correction = clamp(S1_K_SIDE * error, -2.0, 2.0)

                near_front = min(d_f, d_fl, d_fr)
                if near_front < 0.100:
                    speed = 2.2
                elif near_front < 0.150:
                    speed = 3.0
                else:
                    speed = S1_WALL_SPEED
                if now < s1_recovery_soft_hold_until:
                    speed = min(speed, 2.8)
                set_wheels(speed - correction, speed + correction)

            target_yaw = s1_goal_heading(s1_x, s1_y)
            goal_err = abs(wrap_pi(target_yaw - yaw))
            mline_progress = goal_distance < wall_hit_goal_distance - S1_MLINE_PROGRESS
            cross_track = abs(s1_mline_cross_track(s1_x, s1_y))
            on_mline = cross_track <= S1_MLINE_BAND
            clear_ahead = (
                d_f > S1_LEAVE_FRONT_CLEAR and
                d_fl > S1_LEAVE_DIAG_CLEAR and
                d_fr > S1_LEAVE_DIAG_CLEAR
            )

            if state == "WALL_FOLLOW":


                mapped_heading = s1_map_navigation_heading(
                    s1_x, s1_y, yaw, now, d_f, d_fl, d_fr, d_l, d_r,
                    mode='WALL_FOLLOW')
                mapped_exit = (
                    s1_map_active and s1_map_waypoint is not None and
                    elapsed > max(0.75, S1_MIN_WALL_TIME) and
                    abs(wrap_pi(mapped_heading-yaw)) < S1_MAP_CORNER_LEAVE_HEADING and
                    d_f > 0.230 and d_fl > 0.165 and d_fr > 0.165 and
                    min(d_l,d_r) > 0.043
                )


                direct_goal_exit = (
                    elapsed > 1.1 and goal_err < math.radians(26) and
                    s1_map_recent_corner_count(s1_x,s1_y,now) < 2 and
                    not s1_map_ray_blocked(
                        (s1_x,s1_y),(GOAL_DX,GOAL_DY),s1_map_blocked()) and
                    s1_map_release_turn_and_corridor_clear(
                        s1_x,s1_y,yaw,target_yaw,d_f,d_fl,d_fr,d_l,d_r,
                        s1_map_blocked())
                )
                if mapped_exit:
                    state="GOAL_SEEK"
                    wall_side=None
                    s1_robust_clear_start_time=now
                    s1_robust_clear_x=s1_x
                    s1_robust_clear_y=s1_y
                    progress_ref_time=now
                    progress_ref_x=s1_x
                    progress_ref_y=s1_y
                    print(f"S1 MAP-LEAVE at t={now:.2f}s toward "
                          f"({s1_map_waypoint[0]:+.2f},{s1_map_waypoint[1]:+.2f})")
                elif direct_goal_exit:
                    state="GOAL_SEEK"
                    wall_side=None
                    s1_map_active=False
                    s1_map_route.clear()
                    s1_map_waypoint=None
                    s1_map_direct_clear_since=None
                    s1_robust_clear_start_time=now
                    s1_robust_clear_x=s1_x
                    s1_robust_clear_y=s1_y
                    progress_ref_time=now
                    progress_ref_x=s1_x
                    progress_ref_y=s1_y
                    print(f"S1 GOAL-SECTOR-LEAVE at t={now:.2f}s "
                          f"goalDist={goal_distance:.2f}m")
                elif elapsed > S1_MIN_WALL_TIME and on_mline and mline_progress and clear_ahead:
                    state = "GOAL_SEEK"
                    wall_side = None
                    s1_robust_clear_start_time = now
                    s1_robust_clear_x = s1_x
                    s1_robust_clear_y = s1_y
                    progress_ref_time = now
                    progress_ref_x = s1_x
                    progress_ref_y = s1_y
                    print(
                        f"S1 BUG2-LEAVE at t={now:.2f}s cross={cross_track*1000:.0f}mm "
                        f"gain={(wall_hit_goal_distance-goal_distance)*1000:.0f}mm"
                    )
                elif (
                    elapsed > 1.2 and made_progress and clear_ahead and
                    goal_err < math.radians(28)
                ):
                    state = "GOAL_SEEK"
                    wall_side = None
                    s1_robust_clear_start_time = now
                    s1_robust_clear_x = s1_x
                    s1_robust_clear_y = s1_y
                    progress_ref_time = now
                    progress_ref_x = s1_x
                    progress_ref_y = s1_y
                elif elapsed > S1_MAX_WALL_TIME and clear_ahead and not s1_map_active:
                    state = "GOAL_SEEK"
                    wall_side = None
                    s1_robust_clear_start_time = now
                    s1_robust_clear_x = s1_x
                    s1_robust_clear_y = s1_y
                    progress_ref_time = now
                    progress_ref_x = s1_x
                    progress_ref_y = s1_y

    elif state == "CLEARANCE_BACKOFF":
        backed = encoder_distance_from(
            escape_backoff_l, escape_backoff_r, enc_l, enc_r
        )
        can_reverse = d_b > S1_ESCAPE_REAR_HARD
        backoff_target = (
            S1_LOOP_BACKOFF_DISTANCE if s1_loop_escape_active
            else S1_ESCAPE_BACKOFF_DISTANCE
        )
        backoff_time_limit = (
            max(S1_ESCAPE_BACKOFF_MAX_TIME, 1.70) if s1_loop_escape_active
            else S1_ESCAPE_BACKOFF_MAX_TIME
        )
        if (
            can_reverse and
            backed < backoff_target and
            now - escape_phase_start_time < backoff_time_limit
        ):
            set_wheels(-S1_ESCAPE_BACKOFF_SPEED, -S1_ESCAPE_BACKOFF_SPEED)
        else:
            state = "CLEARANCE_PIVOT"
            escape_phase_start_time = now
            escape_clear_steps = 0
            turn_in_place(escape_left, S1_ESCAPE_TURN_SPEED)
            print(
                f"S1 ESCAPE-PIVOT at t={now:.2f}s "
                f"backed={backed*1000:.0f}mm turn={'L' if escape_left else 'R'} "
                f"Bk={d_b*1000:.0f}mm"
            )

    elif state == "CLEARANCE_PIVOT":
        turn_in_place(escape_left, S1_ESCAPE_TURN_SPEED)
        clear_now = s1_escape_front_clear(d_f, d_fl, d_fr)
        escape_clear_steps = escape_clear_steps + 1 if clear_now else 0
        pivot_elapsed = now - escape_phase_start_time

        pivot_min_time = (
            S1_LOOP_PIVOT_MIN_TIME if s1_loop_escape_active
            else S1_ESCAPE_PIVOT_MIN_TIME
        )
        required_clear_steps = (
            S1_LOOP_CLEAR_STEPS if s1_loop_escape_active
            else S1_ESCAPE_CLEAR_STEPS
        )
        if (
            pivot_elapsed >= pivot_min_time and
            escape_clear_steps >= required_clear_steps
        ):
            if wall_side is None:
                left_near = min(d_l, d_fl)
                right_near = min(d_r, d_fr)
                wall_side = "left" if left_near <= right_near else "right"
            if not s1_escape_resume_wall_episode:
                wall_start_time = now
                wall_hit_goal_distance = s1_distance_to_goal(s1_x, s1_y)
                wall_hit_cross_track = s1_mline_cross_track(s1_x, s1_y)
                if not s1_loop_trace:
                    s1_loop_trace.append((
                        s1_x, s1_y, wall_hit_goal_distance, s1_path_distance, now
                    ))
                    s1_loop_last_sample_path = s1_path_distance
            state = "WALL_FOLLOW"
            progress_ref_time = now
            progress_ref_x = s1_x
            progress_ref_y = s1_y
            s1_robust_clear_start_time = None
            resumed_episode = s1_escape_resume_wall_episode
            was_loop_escape = s1_loop_escape_active
            s1_escape_resume_wall_episode = False
            s1_loop_escape_active = False
            s1_recovery_soft_hold_until = now + S1_RECOVERY_SOFT_HOLD
            print(
                f"S1 CLEARANCE-RESTORED at t={now:.2f}s follow={wall_side} "
                f"F/FL/FR={d_f*1000:.0f}/{d_fl*1000:.0f}/{d_fr*1000:.0f}mm "
                f"resume={'yes' if resumed_episode else 'no'} "
                f"loopEscape={'yes' if was_loop_escape else 'no'}"
            )
        elif pivot_elapsed >= S1_ESCAPE_PIVOT_MAX_TIME:
            escape_cycles += 1
            if d_b > S1_ESCAPE_REAR_START and escape_cycles <= S1_ESCAPE_MAX_CYCLES:
                state = "CLEARANCE_BACKOFF"
                escape_phase_start_time = now
                escape_backoff_l = enc_l
                escape_backoff_r = enc_r
                set_wheels(-S1_ESCAPE_BACKOFF_SPEED, -S1_ESCAPE_BACKOFF_SPEED)
                print(
                    f"S1 ESCAPE-RETRY-BACKOFF at t={now:.2f}s cycle={escape_cycles} "
                    f"Bk={d_b*1000:.0f}mm"
                )
            else:
                escape_left = not escape_left
                escape_phase_start_time = now
                escape_clear_steps = 0
                turn_in_place(escape_left, S1_ESCAPE_TURN_SPEED)
                print(
                    f"S1 ESCAPE-REVERSE-PIVOT at t={now:.2f}s cycle={escape_cycles} "
                    f"turn={'L' if escape_left else 'R'} Bk={d_b*1000:.0f}mm"
                )

    elif state == "S1_SCAN_ROTATE":


        delta = wrap_pi(yaw-s1_scan_previous_yaw)
        s1_scan_total_angle += abs(delta)
        s1_scan_previous_yaw = yaw
        if abs(wrap_pi(yaw-s1_scan_sample_yaw)) >= S1_SCAN_SAMPLE_ANGLE:
            s1_scan_sample_yaw=yaw
            if s1_scan_candidate_safe(d_f,d_fl,d_fr,d_l,d_r):
                s1_scan_candidates.append((yaw,d_f,min(d_fl,d_fr)))


        pivot_danger = (d_f < S1_SCAN_PIVOT_HARD or
                        min(d_fl,d_fr) < S1_SCAN_PIVOT_HARD or
                        min(d_l,d_r) < 0.065 or d_b < 0.070)
        finished = (s1_scan_total_angle >= 2*math.pi-math.radians(14) or
                    now-s1_scan_start_time >= S1_SCAN_MAX_TIME)
        if pivot_danger:
            state="WALL_FOLLOW"
            wall_side="left" if min(d_l,d_fl)<min(d_r,d_fr) else "right"
            wall_start_time=now
            wall_hit_goal_distance=s1_distance_to_goal(s1_x,s1_y)
            progress_ref_time=now
            progress_ref_x=s1_x
            progress_ref_y=s1_y
            set_wheels(0,0)
            print(f"S1 JUNCTION-SCAN-ABORT at t={now:.2f}s tight-clearance")
        elif not finished:
            set_wheels(-S1_SCAN_SPEED,S1_SCAN_SPEED)
        else:
            choice=s1_scan_choose_heading(s1_scan_candidates,s1_x,s1_y,now)
            if choice is None:


                state="WALL_FOLLOW"
                wall_side="left" if min(d_l,d_fl)<min(d_r,d_fr) else "right"
                wall_start_time=now
                wall_hit_goal_distance=s1_distance_to_goal(s1_x,s1_y)
                set_wheels(0,0)
                print(f"S1 JUNCTION-SCAN-NO-EXIT at t={now:.2f}s "
                      f"candidates={len(s1_scan_candidates)}")
            else:
                bearing, route, graph_bearing, count=choice
                s1_scan_target_yaw=bearing
                s1_scan_align_stable=0


                s1_map_active=False
                s1_map_route.clear()
                s1_map_waypoint=None
                if route and abs(wrap_pi(bearing-graph_bearing)) < math.radians(52):
                    s1_map_active=True
                    s1_map_route=list(route)
                    s1_map_origin=(s1_x,s1_y)
                    s1_map_last_plan=now
                    s1_map_last_advance=now
                    s1_map_direct_clear_since=None
                state="S1_SCAN_ALIGN"
                set_wheels(0,0)
                print(f"S1 JUNCTION-SCAN-SELECT at t={now:.2f}s "
                      f"yaw={math.degrees(bearing):+.0f} "
                      f"goalYaw={math.degrees(s1_goal_heading(s1_x,s1_y)):+.0f} "
                      f"mapYaw={math.degrees(graph_bearing):+.0f} "
                      f"options={count} sweep={math.degrees(s1_scan_total_angle):.0f}deg")

    elif state == "S1_SCAN_ALIGN":
        err=wrap_pi(s1_scan_target_yaw-yaw)
        if abs(err)<S1_SCAN_ALIGN_TOL:
            set_wheels(0,0)
            s1_scan_align_stable+=1
            if s1_scan_align_stable>=2:
                s1_scan_advance_x=s1_x
                s1_scan_advance_y=s1_y
                state="S1_SCAN_ADVANCE"
        else:
            s1_scan_align_stable=0

            if (min(d_l,d_r) < 0.065 or
                    min(d_f,d_fl,d_fr,d_b) < 0.070):
                state="WALL_FOLLOW"
                wall_side="left" if min(d_l,d_fl)<min(d_r,d_fr) else "right"
                wall_start_time=now
                wall_hit_goal_distance=s1_distance_to_goal(s1_x,s1_y)
                set_wheels(0,0)
                print(f"S1 JUNCTION-SCAN-ALIGN-ABORT at t={now:.2f}s")
            else:
                turn_in_place(err>0,min(S1_SCAN_SPEED,max(2.0,2.5*abs(err))))

    elif state == "S1_SCAN_ADVANCE":


        moved=math.hypot(s1_x-s1_scan_advance_x,s1_y-s1_scan_advance_y)
        if moved >= S1_SCAN_ADVANCE_DISTANCE:
            state="GOAL_SEEK"
            progress_ref_time=now
            progress_ref_x=s1_x
            progress_ref_y=s1_y
            s1_scan_pending=False
            set_wheels(0,0)
            print(f"S1 JUNCTION-SCAN-COMMIT at t={now:.2f}s moved={moved:.2f}m")
        elif (d_f < 0.125 or min(d_fl,d_fr) < 0.078 or
              min(d_l,d_r) < 0.045):
            state="WALL_FOLLOW"
            wall_side="left" if min(d_l,d_fl)<min(d_r,d_fr) else "right"
            wall_start_time=now
            wall_hit_goal_distance=s1_distance_to_goal(s1_x,s1_y)
            progress_ref_time=now
            progress_ref_x=s1_x
            progress_ref_y=s1_y
            set_wheels(0,0)
            print(f"S1 JUNCTION-SCAN-BRANCH-BLOCKED at t={now:.2f}s")
        else:
            err=wrap_pi(s1_scan_target_yaw-yaw)
            speed=S1_SCAN_ADVANCE_SPEED
            adjust=clamp(2.0*err,-0.8,0.8)
            set_wheels(speed-adjust,speed+adjust)

    elif state == "RECOVERY":
        recovery_elapsed = now - recovery_start_time
        if recovery_elapsed < 0.38 and d_b > S1_ESCAPE_REAR_HARD:
            set_wheels(-2.3, -2.3)
        elif recovery_elapsed < S1_RECOVERY_TIME:
            turn_in_place(recovery_left, 3.0)
        else:
            wall_side = None
            state = "GOAL_SEEK"
            s1_robust_clear_start_time = now if s1_nav_mode == "ROBUST" else None
            s1_robust_clear_x = s1_x
            s1_robust_clear_y = s1_y
            progress_ref_time = now
            progress_ref_x = s1_x
            progress_ref_y = s1_y


    if state in ("GOAL_SEEK", "WALL_FOLLOW"):
        if now - progress_ref_time >= S1_STUCK_WINDOW:
            moved = math.hypot(s1_x - progress_ref_x, s1_y - progress_ref_y)
            if moved < S1_STUCK_DISTANCE:
                if s1_nav_mode == "FAST":
                    s1_nav_mode = "ROBUST"
                    s1_robust_clear_start_time = None
                    print(
                        f"S1 FAST->ROBUST at t={now:.2f}s reason=stuck "
                        f"progress={moved*1000:.1f}mm"
                    )
                recovery_left = (d_l + d_fl) >= (d_r + d_fr)
                recovery_start_time = now
                state = "RECOVERY"
                print(
                    f"S1 RECOVERY at t={now:.2f}s "
                    f"(progress {moved * 1000:.1f} mm)"
                )
            progress_ref_time = now
            progress_ref_x = s1_x
            progress_ref_y = s1_y


    if (state in ("CLEARANCE_BACKOFF", "CLEARANCE_PIVOT") and
            previous_control_state not in ("CLEARANCE_BACKOFF", "CLEARANCE_PIVOT") and
            left_start_tile):
        previous_nearby = s1_map_recent_corner_count(s1_x, s1_y, now)
        s1_map_recovery_points.append((now,s1_x,s1_y))
        s1_map_last_plan = -100.0
        if previous_nearby >= S1_REPEATED_CORNER_ESCALATE:


            s1_loop_escape_active = True
            s1_escape_resume_wall_episode = False
            s1_scan_pending=True
            s1_scan_pending_at=now
            s1_scan_pending_origin=(s1_x,s1_y)
            s1_scan_pending_goal_distance=s1_distance_to_goal(s1_x,s1_y)
            s1_scan_pending_reason='repeat-corner'
            print(f"S1 REPEAT-CORNER at t={now:.2f}s "
                  f"nearby={previous_nearby+1} "
                  f"pos=({s1_x:+.2f},{s1_y:+.2f}) extended-backoff")


    elif state == "S2_ALIGN_ENTRY":
        target = DIR_YAW[DIR_N]
        err = wrap_pi(target - yaw)
        if abs(err) <= MAZE_TURN_TOL:
            set_wheels(0.0, 0.0)
            entry_align_stable += 1
            if entry_align_stable >= MAZE_TURN_STABLE_STEPS:
                state = "S2_LEAVE_RED"
                entry_nonred_steps = 0
                print("Maze entry heading aligned. Driving off transition tile...")
        else:
            entry_align_stable = 0
            speed = clamp(MAZE_K_TURN * abs(err), MAZE_TURN_MIN, MAZE_TURN_MAX)
            turn_in_place(err > 0.0, speed)

    elif state == "S2_LEAVE_RED":

        err = wrap_pi(DIR_YAW[DIR_N] - yaw)
        correction = clamp(2.5 * err, -0.8, 0.8)
        set_wheels(ENTRY_LEAVE_RED_SPEED - correction, ENTRY_LEAVE_RED_SPEED + correction)

        if floor != "RED":
            entry_nonred_steps += 1
        else:
            entry_nonred_steps = 0

        if entry_nonred_steps >= 3:
            entry_edge_l = enc_l
            entry_edge_r = enc_r
            state = "S2_TO_FIRST_CENTER"
            print("Transition edge detected. Moving to first maze-cell centre...")

    elif state == "S2_TO_FIRST_CENTER":
        travelled = signed_forward_distance_from(
            entry_edge_l, entry_edge_r, enc_l, enc_r
        )
        remaining = ENTRY_TO_FIRST_CENTER - travelled
        if remaining <= 0.003:
            set_wheels(0.0, 0.0)
            current_cell = (0, 0)
            heading_dir = DIR_N
            dfs_stack = [current_cell]
            cell_settle_start = now
            state = "S2_CELL_SETTLE"
            print(f"Entered maze at {cardinal_name(current_cell)}.")
        else:
            err = wrap_pi(DIR_YAW[DIR_N] - yaw)
            correction = clamp(MAZE_K_HEADING * err, -1.0, 1.0)
            if remaining >= ENTRY_CENTER_BLEND_START:
                speed = ENTRY_CENTER_CRUISE_SPEED
            elif remaining <= ENTRY_CENTER_FINAL_ZONE:
                speed = ENTRY_CENTER_FINAL_SPEED
            else:
                blend = ((remaining - ENTRY_CENTER_FINAL_ZONE) /
                         (ENTRY_CENTER_BLEND_START - ENTRY_CENTER_FINAL_ZONE))
                speed = (ENTRY_CENTER_FINAL_SPEED +
                         blend * (ENTRY_CENTER_CRUISE_SPEED - ENTRY_CENTER_FINAL_SPEED))
            set_wheels(speed - correction, speed + correction)


    elif state == "S2_CELL_SETTLE":
        set_wheels(0.0, 0.0)
        if now - cell_settle_start >= CELL_SETTLE_TIME:

            scan_walls_at_cell(current_cell, heading_dir, d_f, d_l, d_r, d_b)

            first_visit = current_cell not in visited
            if first_visit:
                visited.add(current_cell)


                if floor in ("BLUE", "GREEN", "RED"):
                    tile_by_cell[current_cell] = floor
                    if floor == "BLUE":
                        blue_count += 1
                    elif floor == "GREEN":
                        green_count += 1
                    elif floor == "RED":
                        end_cell = current_cell

                print(
                    f"VISIT {cardinal_name(current_cell)} "
                    f"heading={DIR_NAMES[heading_dir]} floor={floor} "
                    f"walls(F/L/R/B)="
                    f"{int(d_f < MAZE_FRONT_WALL_THRESHOLD)}/"
                    f"{int(d_l < MAZE_SIDE_WALL_THRESHOLD)}/"
                    f"{int(d_r < MAZE_SIDE_WALL_THRESHOLD)}/"
                    f"{int(d_b < MAZE_REAR_WALL_THRESHOLD)} "
                    f"visited={len(visited)}/36 B={blue_count} G={green_count}"
                )

            sync_frontier_births()


            if len(visited) >= MAZE_COLS * MAZE_ROWS:
                finish_maze_exploration()
            else:
                plan_after_known_arrival(arrival_dir_for_decision)

    elif state == "S2_BOUNCE_BRAKE":


        next_l = approach_zero(last_cmd_left, MAZE_BOUNCE_BRAKE_STEP)
        next_r = approach_zero(last_cmd_right, MAZE_BOUNCE_BRAKE_STEP)
        set_wheels(next_l, next_r)

        stopped_cmd = abs(next_l) < 0.05 and abs(next_r) < 0.05
        if stopped_cmd:
            launch_early_bounce_return(now, enc_l, enc_r, pitch)

    elif state == "S2_BOUNCE_RETURN":


        signed = signed_forward_distance_from(
            bounce_return_start_l, bounce_return_start_r, enc_l, enc_r
        )
        travelled = -signed if bounce_return_reverse else signed
        remaining = bounce_return_distance - travelled
        next_action = bounce_parent_action()

        bounce_corner_started = False
        if next_action is not None:
            nxt_dir, nxt_target, _ = next_action
            if (
                nxt_target == neighbor(bounce_source_cell, nxt_dir) and
                can_start_corner_to(
                    nxt_dir, bounce_source_cell, remaining, bounce_return_direction
                )
            ):
                begin_bounce_parent_corner(next_action, remaining)
                bounce_corner_started = True

        if bounce_corner_started:
            pass
        elif remaining <= MAZE_MOVE_TOL:
            overshoot = max(0.0, travelled - bounce_return_distance)
            dead = current_cell
            parent = bounce_source_cell
            return_dir = bounce_return_direction
            saved = max(0.0, 2.0 * (CELL_PITCH - bounce_return_distance))


            if next_action is not None and next_action[0] == return_dir:
                print(
                    f"EARLY-BOUNCE-COMPLETE {cardinal_name(dead)} -> "
                    f"{cardinal_name(parent)} saved~{saved*1000:.0f}mm"
                )
                complete_bounce_parent_straight(
                    next_action, enc_l, enc_r, overshoot
                )
            else:
                maze_path_distance += bounce_return_distance
                set_wall(dead, return_dir, False)
                current_cell = parent
                arrival_dir_for_decision = return_dir
                if len(dfs_stack) > 1 and dfs_stack[-1] == dead:
                    dfs_stack.pop()

                set_wheels(0.0, 0.0)
                print(
                    f"EARLY-BOUNCE-COMPLETE {cardinal_name(dead)} -> "
                    f"{cardinal_name(parent)} saved~{saved*1000:.0f}mm"
                )
                clear_bounce_state()
                plan_after_known_arrival(return_dir)
        else:


            heading_error = wrap_pi(DIR_YAW[heading_dir] - yaw)
            heading_corr = clamp(MAZE_K_HEADING * heading_error, -1.1, 1.1)

            left_wall_near = d_l < MAZE_SIDE_WALL_THRESHOLD
            right_wall_near = d_r < MAZE_SIDE_WALL_THRESHOLD
            center_corr = 0.0
            if left_wall_near and right_wall_near:
                center_corr = MAZE_K_CENTER * (d_l - d_r)
            elif left_wall_near:
                center_corr = MAZE_K_CENTER * (d_l - MAZE_SIDE_TARGET)
            elif right_wall_near:
                center_corr = MAZE_K_CENTER * (MAZE_SIDE_TARGET - d_r)
            center_corr = clamp(center_corr, -0.65, 0.65)

            straight_through = (
                next_action is not None and
                next_action[0] == bounce_return_direction
            )
            quarter_corner_pending = (
                next_action is not None and
                quarter_turn(bounce_return_direction, next_action[0])
            )


            if straight_through or quarter_corner_pending:
                speed = MAZE_BOUNCE_RETURN_MAX
            elif remaining >= MAZE_BOUNCE_RETURN_SLOW_DIST:
                speed = MAZE_BOUNCE_RETURN_MAX
            else:
                span = max(1e-6, MAZE_BOUNCE_RETURN_SLOW_DIST - MAZE_MOVE_TOL)
                alpha = clamp((remaining - MAZE_MOVE_TOL) / span, 0.0, 1.0)
                speed = MAZE_SLOW_SPEED + alpha * (MAZE_BOUNCE_RETURN_MAX - MAZE_SLOW_SPEED)

            ramp = clamp(
                (now - bounce_return_launch_time) / MAZE_BOUNCE_RETURN_RAMP_TIME,
                0.0, 1.0
            )
            launch_cap = MAZE_REVERSE_LAUNCH_SPEED + ramp * (
                MAZE_BOUNCE_RETURN_MAX - MAZE_REVERSE_LAUNCH_SPEED
            )
            speed = min(speed, launch_cap)
            speed = maze_pitch_stability_cap(speed, pitch, maze_pitch_rate)

            if bounce_return_reverse:
                total_corr = clamp(heading_corr - center_corr, -1.25, 1.25)
                if d_b < MAZE_REAR_BRAKE_THRESHOLD:
                    wall_alpha = clamp(
                        (d_b - MAZE_REAR_HARD_STOP) /
                        (MAZE_REAR_BRAKE_THRESHOLD - MAZE_REAR_HARD_STOP),
                        0.0, 1.0
                    )
                    rear_safe = 1.8 + wall_alpha * (MAZE_BOUNCE_RETURN_MAX - 1.8)
                    speed = min(speed, rear_safe)
                if d_b < MAZE_REAR_HARD_STOP:
                    speed = min(speed, 0.8)
                speed = maze_safe_speed_cap(speed, heading_error, d_l, d_r, d_b)
                base = steering_preserving_base(speed, total_corr)
                set_wheels(-base - total_corr, -base + total_corr)
            else:
                total_corr = clamp(heading_corr + center_corr, -1.3, 1.3)
                speed = maze_safe_speed_cap(speed, heading_error, d_l, d_r, d_f)
                base = steering_preserving_base(speed, total_corr)
                set_wheels(base - total_corr, base + total_corr)

    elif state == "S2_FORWARD_HANDOVER":


        next_l = approach_zero(last_cmd_left, MAZE_REVERSAL_BRAKE_STEP)
        next_r = approach_zero(last_cmd_right, MAZE_REVERSAL_BRAKE_STEP)
        set_wheels(next_l, next_r)

        stopped_cmd = abs(next_l) < 0.05 and abs(next_r) < 0.05
        pitch_ready = abs(pitch) <= MAZE_REVERSAL_PITCH_READY
        if stopped_cmd and pitch_ready:
            planned_direction = pending_forward_direction
            planned_target = pending_forward_target
            move_kind = pending_forward_kind
            move_start_l = enc_l
            move_start_r = enc_r
            forward_launch_start = now
            forward_launch_duration = MAZE_FORWARD_HIGH_RAMP
            state = "S2_MOVE"
            set_wheels(MAZE_HANDOVER_QUICK_SPEED, MAZE_HANDOVER_QUICK_SPEED)
            print(
                f"FORWARD-LAUNCH {cardinal_name(current_cell)} -> "
                f"{cardinal_name(planned_target)} pitch={math.degrees(pitch):+.1f}deg"
            )

    elif state == "S2_REVERSAL":


        next_l = approach_zero(last_cmd_left, MAZE_REVERSAL_BRAKE_STEP)
        next_r = approach_zero(last_cmd_right, MAZE_REVERSAL_BRAKE_STEP)
        set_wheels(next_l, next_r)

        stopped_cmd = abs(next_l) < 0.05 and abs(next_r) < 0.05
        pitch_ready = abs(pitch) <= MAZE_REVERSAL_PITCH_READY

        if stopped_cmd and pitch_ready:
            reverse_target = pending_reverse_target
            reverse_direction = pending_reverse_direction
            reverse_kind = pending_reverse_kind
            reverse_start_l = enc_l
            reverse_start_r = enc_r
            reverse_launch_start = now
            reverse_launch_duration = MAZE_REVERSE_RAMP_TIME_KNOWN
            state = "S2_REVERSE"
            print(
                f"REVERSE-LAUNCH {cardinal_name(current_cell)} -> "
                f"{cardinal_name(reverse_target)} pitch={math.degrees(pitch):+.1f}deg"
            )

    elif state == "S2_REVERSE":


        travelled = -signed_forward_distance_from(
            reverse_start_l, reverse_start_r, enc_l, enc_r
        )
        remaining = CELL_PITCH - travelled
        known_action = reverse_known_arrival_action()
        pass_plan = reverse_pass_through_plan()


        reverse_contradiction = (
            d_b < MAZE_REAR_CONTRADICTION_HARD and
            remaining > 0.070 and
            abs(wrap_pi(DIR_YAW[heading_dir] - yaw)) < math.radians(10.0)
        )
        if reverse_contradiction:
            bad_target = reverse_target
            set_wall(current_cell, reverse_direction, True)
            set_wheels(0.0, 0.0)
            reset_roll_scan(None)
            print(
                f"REAR-WALL-CONTRADICTION {cardinal_name(current_cell)} -> "
                f"{cardinal_name(bad_target)} d={d_b*1000:.0f}mm; edge rejected"
            )
            plan_after_known_arrival(arrival_dir_for_decision)
            continue

        rolling_action = None
        rolling_continue = False
        if reverse_kind == "DESCEND" and roll_scan_target == reverse_target:
            rolling_action = update_rolling_scan(
                reverse_target, reverse_direction, remaining, floor,
                d_f, d_l, d_r, d_b
            )
            rolling_continue = (
                rolling_action is not None and
                rolling_action[0] == "MOVE" and
                rolling_action[1] == reverse_direction
            )

        early_bounce_started = False
        if (
            reverse_kind == "DESCEND" and roll_scan_done and
            roll_scan_target == reverse_target and
            can_start_early_deadend_bounce(
                rolling_action, reverse_direction, remaining
            )
        ):
            begin_early_deadend_bounce(
                reverse_target, reverse_direction, incoming_reverse=True
            )
            early_bounce_started = True

        reverse_corner_started = False
        if (
            not early_bounce_started and
            reverse_kind == "DESCEND" and roll_scan_done and
            roll_scan_target == reverse_target and
            rolling_action is not None and rolling_action[0] == "MOVE"
        ):
            _, cdir, ctgt, _ = rolling_action
            if (ctgt == neighbor(reverse_target, cdir) and
                can_start_corner_to(cdir, reverse_target, remaining, reverse_direction)):
                begin_reverse_corner(rolling_action, remaining, True)
                reverse_corner_started = True
        elif (
            not early_bounce_started and
            reverse_kind in ("BACKTRACK", "ROUTE") and known_action is not None
        ):
            cdir, ctgt, _ = known_action
            if (ctgt == neighbor(reverse_target, cdir) and
                can_start_corner_to(cdir, reverse_target, remaining, reverse_direction)):
                begin_reverse_corner(known_action, remaining, False)
                reverse_corner_started = True

        if early_bounce_started:
            pass
        elif reverse_corner_started:
            pass
        elif remaining <= MAZE_MOVE_TOL:
            overshoot = max(0.0, travelled - CELL_PITCH)
            maze_path_distance += CELL_PITCH
            source = current_cell
            current_cell = reverse_target
            arrival_dir_for_decision = reverse_direction


            set_wall(source, reverse_direction, False)

            if reverse_kind == "DESCEND":
                dfs_stack.append(current_cell)

                if roll_scan_done and roll_scan_target == current_cell:
                    action = roll_scan_action
                    if action is not None and action[0] == "FINISH":
                        reset_roll_scan(None)
                        set_wheels(0.0, 0.0)
                        finish_maze_exploration()
                    elif action is not None and action[0] == "MOVE":
                        _, nxt_dir, nxt_target, nxt_kind = action
                        if nxt_dir == reverse_direction:
                            print(
                                f"ROLL-THROUGH-REV {cardinal_name(current_cell)} -> "
                                f"{cardinal_name(nxt_target)} kind={nxt_kind}"
                            )
                            reverse_direction = nxt_dir
                            reverse_target = nxt_target
                            reverse_kind = nxt_kind
                            reverse_start_l, reverse_start_r = carry_reverse_overshoot(
                                enc_l, enc_r, overshoot
                            )
                            reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
                            state = "S2_REVERSE"
                        else:


                            reset_roll_scan(None)
                            start_maze_move(nxt_dir, nxt_target, nxt_kind)
                    else:


                        reset_roll_scan(None)
                        plan_after_known_arrival(reverse_direction)
                else:


                    set_wheels(0.0, 0.0)
                    cell_settle_start = now
                    state = "S2_CELL_SETTLE"

            elif reverse_kind == "BACKTRACK":
                if len(dfs_stack) > 1:
                    dfs_stack.pop()

                if pass_plan is not None:
                    action = materialize_flow_action(current_cell, pass_plan)
                    if action is None:
                        plan_after_known_arrival(reverse_direction)
                    else:
                        nxt_dir, nxt_target, nxt_kind = action
                        print(
                            f"PASS-THROUGH-REV {cardinal_name(current_cell)} -> "
                            f"{cardinal_name(nxt_target)} kind={nxt_kind}"
                        )
                        reverse_direction = nxt_dir
                        reverse_target = nxt_target
                        reverse_kind = nxt_kind
                        reverse_start_l, reverse_start_r = carry_reverse_overshoot(
                            enc_l, enc_r, overshoot
                        )
                        reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
                        state = "S2_REVERSE"
                else:
                    plan_after_known_arrival(reverse_direction)

            elif reverse_kind == "ROUTE":
                if route_mode == "END" and exploration_finished and current_cell == KNOWN_END_CELL:
                    set_wheels(0.0, 0.0)
                    state = "S2_FINISH"
                elif pass_plan is not None:
                    action = materialize_flow_action(current_cell, pass_plan)
                    if action is None:
                        finish_route_arrival()
                    else:
                        nxt_dir, nxt_target, nxt_kind = action
                        if nxt_kind == "ROUTE" and route_queue and route_queue[0] == nxt_target:
                            route_queue.popleft()
                        print(
                            f"PASS-THROUGH-REV {cardinal_name(current_cell)} -> "
                            f"{cardinal_name(nxt_target)} kind={nxt_kind}"
                        )
                        reverse_direction = nxt_dir
                        reverse_target = nxt_target
                        reverse_kind = nxt_kind
                        reverse_start_l, reverse_start_r = carry_reverse_overshoot(
                            enc_l, enc_r, overshoot
                        )
                        reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
                        state = "S2_REVERSE"
                elif route_queue:
                    nxt = route_queue.popleft()
                    start_maze_move(
                        direction_between(current_cell, nxt), nxt, "ROUTE"
                    )
                else:
                    finish_route_arrival()

        else:


            heading_error = wrap_pi(DIR_YAW[heading_dir] - yaw)
            heading_corr = clamp(MAZE_K_HEADING * heading_error, -1.1, 1.1)

            left_wall_near = d_l < MAZE_SIDE_WALL_THRESHOLD
            right_wall_near = d_r < MAZE_SIDE_WALL_THRESHOLD
            center_corr = 0.0
            if left_wall_near and right_wall_near:
                center_corr = MAZE_K_CENTER * (d_l - d_r)
            elif left_wall_near:
                center_corr = MAZE_K_CENTER * (d_l - MAZE_SIDE_TARGET)
            elif right_wall_near:
                center_corr = MAZE_K_CENTER * (MAZE_SIDE_TARGET - d_r)
            center_corr = clamp(center_corr, -0.65, 0.65)

            total_corr = clamp(heading_corr - center_corr, -1.25, 1.25)

            if reverse_kind == "DESCEND":
                if rolling_continue:


                    speed = MAZE_SPEED_PASS_DISCOVERY
                elif roll_scan_done and action_is_translation_reversal(
                    roll_scan_action, reverse_direction
                ):
                    speed = anticipatory_reversal_speed(remaining)
                elif roll_scan_done:
                    span = max(1e-6, MAZE_ROLL_SCAN_COMMIT - MAZE_MOVE_TOL)
                    alpha = clamp((remaining - MAZE_MOVE_TOL) / span, 0.0, 1.0)
                    speed = MAZE_ROLL_BRAKE_SPEED + alpha * (
                        MAZE_SPEED_REVERSE_DISCOVERY - MAZE_ROLL_BRAKE_SPEED
                    )
                else:

                    speed = adaptive_discovery_speed(remaining, heading_error, d_l, d_r, d_b)
            elif pass_plan is not None:
                speed = MAZE_SPEED_PASS_DISCOVERY if reverse_kind == "DESCEND" else MAZE_SPEED_PASS_KNOWN
            elif remaining >= MAZE_FINAL_SLOW_DIST:
                speed = MAZE_SPEED_REVERSE_KNOWN
            else:
                span = max(1e-6, MAZE_FINAL_SLOW_DIST - MAZE_MOVE_TOL)
                alpha = clamp((remaining - MAZE_MOVE_TOL) / span, 0.0, 1.0)
                speed = MAZE_SLOW_SPEED + alpha * (MAZE_SPEED_REVERSE_KNOWN - MAZE_SLOW_SPEED)


            if reverse_launch_start >= 0.0:
                reverse_cruise_cap = (
                    adaptive_discovery_speed(remaining, heading_error, d_l, d_r, d_b) if reverse_kind == "DESCEND"
                    else MAZE_SPEED_REVERSE_KNOWN
                )
                ramp_time = max(0.05, reverse_launch_duration)
                ramp = clamp((now - reverse_launch_start) / ramp_time, 0.0, 1.0)
                launch_cap = MAZE_REVERSE_LAUNCH_SPEED + ramp * (
                    reverse_cruise_cap - MAZE_REVERSE_LAUNCH_SPEED
                )
                speed = min(speed, launch_cap)

            abs_pitch = abs(pitch)
            if abs_pitch >= MAZE_TIP_HARD:
                speed = min(speed, 1.0)
            elif abs_pitch >= MAZE_TIP_MED:
                speed = min(speed, 3.0)
            elif abs_pitch >= MAZE_TIP_SOFT:
                speed = min(speed, 6.0)


            if d_b < MAZE_REAR_BRAKE_THRESHOLD:
                wall_alpha = clamp(
                    (d_b - MAZE_REAR_HARD_STOP) /
                    (MAZE_REAR_BRAKE_THRESHOLD - MAZE_REAR_HARD_STOP),
                    0.0, 1.0
                )
                reverse_wall_ceiling = (
                    MAZE_SPEED_REVERSE_DISCOVERY if reverse_kind == "DESCEND"
                    else MAZE_SPEED_REVERSE_KNOWN
                )
                rear_safe_speed = 1.8 + wall_alpha * (reverse_wall_ceiling - 1.8)
                speed = min(speed, rear_safe_speed)

            if d_b < MAZE_REAR_HARD_STOP:
                speed = min(speed, 0.8)

            speed = maze_pitch_stability_cap(speed, pitch, maze_pitch_rate)
            speed = maze_safe_speed_cap(speed, heading_error, d_l, d_r, d_b)
            base_speed = steering_preserving_base(speed, total_corr)
            set_wheels(-base_speed - total_corr, -base_speed + total_corr)

    elif state == "S2_CORNER":
        corner_heading = (corner_next_direction + 2) % 4 if corner_reverse else corner_next_direction
        target_yaw = DIR_YAW[corner_heading]
        err = wrap_pi(target_yaw - yaw)

        crossed_target = False
        if corner_prev_err is not None:
            crossed_target = (
                corner_prev_err * err < 0.0
                and max(abs(corner_prev_err), abs(err)) <= MAZE_CORNER_CROSS_WINDOW
            )

        if abs(err) <= MAZE_CORNER_TOL or crossed_target:
            if crossed_target and abs(err) > MAZE_CORNER_TOL:
                print(
                    f"CORNER-CROSS target={math.degrees(target_yaw):+.1f}deg "
                    f"prevErr={math.degrees(corner_prev_err):+.1f}deg "
                    f"err={math.degrees(err):+.1f}deg"
                )
            corner_prev_err = None
            finish_rolling_corner(enc_l, enc_r)
        else:
            corner_outer_max = (
                MAZE_CORNER_OUTER_MAX_KNOWN if corner_known_flow
                else MAZE_CORNER_OUTER_MAX
            )
            slow_angle = (
                MAZE_CORNER_SLOW_ANGLE_FAST
                if corner_outer_max > 18.0
                else MAZE_CORNER_SLOW_ANGLE
            )
            if abs(err) >= slow_angle:
                outer_speed = corner_outer_max
            else:
                span = max(1e-6, slow_angle - MAZE_CORNER_TOL)
                alpha = clamp((abs(err) - MAZE_CORNER_TOL) / span, 0.0, 1.0)
                outer_speed = MAZE_CORNER_OUTER_MIN + alpha * (
                    corner_outer_max - MAZE_CORNER_OUTER_MIN
                )

            corner_ahead = d_b if corner_reverse else d_f
            corner_clear = min(corner_ahead, d_l, d_r)
            if corner_clear < 0.060:
                outer_speed = min(outer_speed, 7.5)
            elif corner_clear < 0.078:
                outer_speed = min(outer_speed, 9.2)

            corner_prev_err = err
            command_rolling_corner(corner_left, corner_radius, outer_speed, reverse=corner_reverse)

    elif state == "S2_TURN":
        target_yaw = DIR_YAW[planned_direction]
        err = wrap_pi(target_yaw - yaw)

        if abs(err) <= MAZE_TURN_TOL:
            set_wheels(0.0, 0.0)
            turn_stable_steps += 1
            if turn_stable_steps >= MAZE_TURN_STABLE_STEPS:
                heading_dir = planned_direction
                move_start_l = enc_l
                move_start_r = enc_r
                state = "S2_MOVE"
        else:
            turn_stable_steps = 0
            speed = clamp(MAZE_K_TURN * abs(err), MAZE_TURN_MIN, MAZE_TURN_MAX)
            turn_in_place(err > 0.0, speed)

    elif state == "S2_MOVE":
        travelled = signed_forward_distance_from(
            move_start_l, move_start_r, enc_l, enc_r
        )
        remaining = CELL_PITCH - travelled
        known_action = forward_known_arrival_action()
        pass_plan = forward_pass_through_plan()


        forward_contradiction = (
            d_f < MAZE_FRONT_CONTRADICTION_HARD and
            remaining > 0.070 and
            abs(wrap_pi(DIR_YAW[heading_dir] - yaw)) < math.radians(10.0)
        )
        if forward_contradiction:
            bad_target = planned_target
            set_wall(current_cell, planned_direction, True)
            set_wheels(0.0, 0.0)
            reset_roll_scan(None)
            print(
                f"FRONT-WALL-CONTRADICTION {cardinal_name(current_cell)} -> "
                f"{cardinal_name(bad_target)} d={d_f*1000:.0f}mm; edge rejected"
            )
            plan_after_known_arrival(arrival_dir_for_decision)
            continue

        rolling_action = None
        rolling_continue = False
        if move_kind == "DESCEND" and roll_scan_target == planned_target:
            rolling_action = update_rolling_scan(
                planned_target, planned_direction, remaining, floor,
                d_f, d_l, d_r, d_b
            )
            rolling_continue = (
                rolling_action is not None and
                rolling_action[0] == "MOVE" and
                rolling_action[1] == planned_direction
            )


        early_bounce_started = False
        if (
            move_kind == "DESCEND" and roll_scan_done and
            roll_scan_target == planned_target and
            can_start_early_deadend_bounce(
                rolling_action, planned_direction, remaining
            )
        ):
            begin_early_deadend_bounce(
                planned_target, planned_direction, incoming_reverse=False
            )
            early_bounce_started = True


        corner_started = False
        if (
            not early_bounce_started and
            move_kind == "DESCEND" and roll_scan_done and
            roll_scan_target == planned_target and
            can_start_rolling_corner(rolling_action, planned_direction, remaining)
        ):
            begin_rolling_corner(rolling_action, remaining, enc_l, enc_r)
            corner_started = True
        elif (
            not early_bounce_started and
            move_kind in ("BACKTRACK", "ROUTE") and known_action is not None
        ):
            cdir, ctgt, _ = known_action
            if (ctgt == neighbor(planned_target, cdir) and
                can_start_corner_to(cdir, planned_target, remaining, planned_direction)):
                begin_known_forward_corner(known_action, remaining)
                corner_started = True

        if early_bounce_started:
            pass
        elif corner_started:
            pass
        elif remaining <= MAZE_MOVE_TOL:
            overshoot = max(0.0, travelled - CELL_PITCH)
            maze_path_distance += CELL_PITCH
            source = current_cell
            current_cell = planned_target
            arrival_dir_for_decision = planned_direction


            set_wall(source, planned_direction, False)

            if move_kind == "DESCEND":
                dfs_stack.append(current_cell)

                if roll_scan_done and roll_scan_target == current_cell:
                    action = roll_scan_action
                    if action is not None and action[0] == "FINISH":
                        reset_roll_scan(None)
                        set_wheels(0.0, 0.0)
                        finish_maze_exploration()
                    elif action is not None and action[0] == "MOVE":
                        _, nxt_dir, nxt_target, nxt_kind = action
                        if nxt_dir == planned_direction:
                            print(
                                f"ROLL-THROUGH-FWD {cardinal_name(current_cell)} -> "
                                f"{cardinal_name(nxt_target)} kind={nxt_kind}"
                            )
                            planned_direction = nxt_dir
                            planned_target = nxt_target
                            move_kind = nxt_kind
                            move_start_l, move_start_r = carry_forward_overshoot(
                                enc_l, enc_r, overshoot
                            )
                            reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
                            state = "S2_MOVE"
                        else:
                            exact_reversal = (
                                nxt_dir == ((planned_direction + 2) % 4)
                            )
                            reset_roll_scan(None)
                            if exact_reversal:
                                launch_reverse_from_prebraked_center(
                                    nxt_dir, nxt_target, nxt_kind, now, enc_l, enc_r, pitch
                                )
                            else:
                                start_maze_move(nxt_dir, nxt_target, nxt_kind)
                    else:
                        reset_roll_scan(None)
                        plan_after_known_arrival(planned_direction)
                else:


                    set_wheels(0.0, 0.0)
                    cell_settle_start = now
                    state = "S2_CELL_SETTLE"

            elif move_kind == "BACKTRACK":
                if len(dfs_stack) > 1:
                    dfs_stack.pop()

                if pass_plan is not None:
                    action = materialize_flow_action(current_cell, pass_plan)
                    if action is None:
                        plan_after_known_arrival(planned_direction)
                    else:
                        nxt_dir, nxt_target, nxt_kind = action
                        print(
                            f"PASS-THROUGH-FWD {cardinal_name(current_cell)} -> "
                            f"{cardinal_name(nxt_target)} kind={nxt_kind}"
                        )
                        planned_direction = nxt_dir
                        planned_target = nxt_target
                        move_kind = nxt_kind
                        move_start_l, move_start_r = carry_forward_overshoot(
                            enc_l, enc_r, overshoot
                        )
                        reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
                        state = "S2_MOVE"
                else:
                    plan_after_known_arrival(planned_direction)

            elif move_kind == "ROUTE":
                if route_mode == "END" and exploration_finished and current_cell == KNOWN_END_CELL:
                    set_wheels(0.0, 0.0)
                    state = "S2_FINISH"
                elif pass_plan is not None:
                    action = materialize_flow_action(current_cell, pass_plan)
                    if action is None:
                        finish_route_arrival()
                    else:
                        nxt_dir, nxt_target, nxt_kind = action
                        if nxt_kind == "ROUTE" and route_queue and route_queue[0] == nxt_target:
                            route_queue.popleft()
                        print(
                            f"PASS-THROUGH-FWD {cardinal_name(current_cell)} -> "
                            f"{cardinal_name(nxt_target)} kind={nxt_kind}"
                        )
                        planned_direction = nxt_dir
                        planned_target = nxt_target
                        move_kind = nxt_kind
                        move_start_l, move_start_r = carry_forward_overshoot(
                            enc_l, enc_r, overshoot
                        )
                        reset_roll_scan(nxt_target if nxt_kind == "DESCEND" else None)
                        state = "S2_MOVE"
                elif route_queue:
                    nxt = route_queue.popleft()
                    start_maze_move(
                        direction_between(current_cell, nxt), nxt, "ROUTE"
                    )
                else:
                    finish_route_arrival()
        else:

            heading_error = wrap_pi(DIR_YAW[heading_dir] - yaw)
            correction = clamp(MAZE_K_HEADING * heading_error, -1.1, 1.1)

            left_wall_near = d_l < MAZE_SIDE_WALL_THRESHOLD
            right_wall_near = d_r < MAZE_SIDE_WALL_THRESHOLD
            center_corr = 0.0
            if left_wall_near and right_wall_near:
                center_corr = MAZE_K_CENTER * (d_l - d_r)
            elif left_wall_near:
                center_corr = MAZE_K_CENTER * (d_l - MAZE_SIDE_TARGET)
            elif right_wall_near:
                center_corr = MAZE_K_CENTER * (MAZE_SIDE_TARGET - d_r)
            center_corr = clamp(center_corr, -0.75, 0.75)

            total_corr = clamp(correction + center_corr, -1.3, 1.3)

            if move_kind == "DESCEND":
                cruise_speed = MAZE_SPEED_DESCEND
            elif move_kind == "BACKTRACK":
                cruise_speed = MAZE_SPEED_BACKTRACK
            else:
                cruise_speed = MAZE_SPEED_ROUTE

            if move_kind == "DESCEND":
                if rolling_continue:


                    speed = MAZE_SPEED_PASS_DISCOVERY
                elif roll_scan_done and action_is_translation_reversal(
                    roll_scan_action, planned_direction
                ):


                    speed = anticipatory_reversal_speed(remaining)
                elif roll_scan_done:
                    span = max(1e-6, MAZE_ROLL_SCAN_COMMIT - MAZE_MOVE_TOL)
                    alpha = clamp((remaining - MAZE_MOVE_TOL) / span, 0.0, 1.0)
                    speed = MAZE_ROLL_BRAKE_SPEED + alpha * (
                        MAZE_SPEED_DESCEND - MAZE_ROLL_BRAKE_SPEED
                    )
                else:


                    speed = adaptive_discovery_speed(remaining, heading_error, d_l, d_r, d_f)
            elif pass_plan is not None:
                speed = MAZE_SPEED_PASS_DISCOVERY if move_kind == "DESCEND" else MAZE_SPEED_PASS_KNOWN
            elif remaining >= MAZE_FINAL_SLOW_DIST:
                speed = cruise_speed
            else:
                span = max(1e-6, MAZE_FINAL_SLOW_DIST - MAZE_MOVE_TOL)
                alpha = clamp((remaining - MAZE_MOVE_TOL) / span, 0.0, 1.0)
                speed = MAZE_SLOW_SPEED + alpha * (cruise_speed - MAZE_SLOW_SPEED)

            if forward_launch_start >= 0.0:
                ramp_time = max(0.05, forward_launch_duration)
                ramp = clamp((now - forward_launch_start) / ramp_time, 0.0, 1.0)
                launch_cap = MAZE_HANDOVER_QUICK_SPEED + ramp * (
                    MAX_WHEEL_SPEED - MAZE_HANDOVER_QUICK_SPEED
                )
                speed = min(speed, launch_cap)
                if ramp >= 1.0:
                    forward_launch_start = -1.0

            speed = maze_pitch_stability_cap(speed, pitch, maze_pitch_rate)
            speed = maze_safe_speed_cap(speed, heading_error, d_l, d_r, d_f)
            base_speed = steering_preserving_base(speed, total_corr)
            set_wheels(base_speed - total_corr, base_speed + total_corr)

    elif state == "S2_FINISH":
        set_wheels(0.0, 0.0)
        if blue_count > green_count:
            led_blue.set(1)
            led_green.set(0)
            majority = "BLUE"
        elif green_count > blue_count:
            led_blue.set(0)
            led_green.set(1)
            majority = "GREEN"
        else:


            led_blue.set(0)
            led_green.set(0)
            majority = "TIE/UNKNOWN"

        print(
            f"\nSECTION 2 COMPLETE at t={now:.2f}s | "
            f"cell={cardinal_name(current_cell)} | "
            f"B={blue_count} G={green_count} majority={majority} | "
            f"maze travel={maze_path_distance:.2f} m"
        )
        print("Required LED set. Robot stopped.\n")
        state = "DONE"

    elif state in ("DONE", "ERROR"):
        set_wheels(0.0, 0.0)


    if now - last_print >= 1.0:
        last_print = now
        if state.startswith("S2") or state in ("DONE", "ERROR"):
            cell_text = "--" if current_cell is None else cardinal_name(current_cell)
            print(
                f"t={now:5.1f} {state:18s} cell={cell_text:5s} "
                f"head={DIR_NAMES[heading_dir]} yaw={math.degrees(yaw):+6.1f} "
                f"pitch={math.degrees(pitch):+5.1f} "
                f"F={d_f*1000:4.0f} L={d_l*1000:4.0f} R={d_r*1000:4.0f} Bk={d_b*1000:4.0f} "
                f"floor={floor:5s} visited={len(visited):2d} "
                f"B={blue_count} G={green_count}"
            )
        else:
            print(
                f"t={now:5.1f} {state:11s} "
                f"xy=({s1_x:+.2f},{s1_y:+.2f}) "
                f"yaw={math.degrees(yaw):+6.1f} pitch={math.degrees(pitch):+5.1f} "
                f"F={d_f*1000:5.0f} FL={d_fl*1000:5.0f} FR={d_fr*1000:5.0f} "
                f"L={d_l*1000:5.0f} R={d_r*1000:5.0f} Bk={d_b*1000:5.0f} floor={floor}"
            )
