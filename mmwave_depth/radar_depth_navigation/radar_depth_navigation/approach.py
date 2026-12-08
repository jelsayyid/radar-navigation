"""Approach and stop, optionally then go around: drive straight ahead slowly, stop before the
nearest obstacle, and (avoid) turn toward the free side and drive on. No ROS imports.

One run: the operator presses (and holds) the enable lease, the robot drives straight at a constant,
slow speed, and stops at the first of
- obstacle:   the nearest obstacle in the corridor ahead is within stop_gap of the robot's front,
              allowing for the distance covered while the stop takes effect (speed * reaction);
- max_travel: the robot has covered max_travel metres since the start (odometry): the backstop for
              an obstacle the model misses;
- base_not_moving: while it commands motion, odometry shows less than stall_travel (0.01 m) of
              progress for stall_time (3 s): the base is not obeying (motor power off, battery
              flat, dry run). Without this a run whose base has no power stays "driving" and lurches
              off whenever the power comes on, long after the announced start (2026-11-17);
- stale perception or odometry, or the enable lease released.
With avoid, an obstacle stop is not the end: the robot settles (frames at rest, which the model
gets right), picks the smallest turn whose corridor is clear for avoid_clear (choose_heading,
refusing if anything is within rotate_clearance of the turning centre), turns in place by
odometry, settles again, checks with the new view that the corridor ahead is clear, and drives
avoid_distance in verified hops ("escaping"): each hop of escape_hop metres starts only after the
view at rest shows the corridor clear for the hop plus stop_gap, and during a hop moving detections
are ignored, because right beside a strong obstacle the moving view fills the corridor with phantom
returns at the nearest visible distance (floor run 8, 2026-11-16) while the view at rest is right.
Any failure stops it for good.
Every stop is latched. A new run needs a new press: the enable lease expired for at least `rearm`
s, then present again. Holding the enable through a stop never restarts the robot. A press starts a
run only if perception and odometry are fresh and the corridor is clear beyond start_gap;
otherwise it is refused (also latched until the next press).

Geometry is in base_footprint: +x out of the radar's antennas (the robot's driving direction),
+y left, yaw counter-clockwise, z = 0 on the floor. The caller supplies the gap at the robot's
current pose, the pose (x, y[, yaw]) in the odometry frame and, for planning, the obstacle points.
"""
import math
import statistics

import numpy as np

IDLE, DRIVING, STOPPED, REFUSED, MONITORING = 'idle', 'driving', 'stopped', 'refused', 'monitoring'
SETTLING, TURNING, ESCAPING = 'settling', 'turning', 'escaping'
ACTIVE = (DRIVING, SETTLING, TURNING, ESCAPING)    # a run is in progress: the operator holds the lease


def corridor_gap(points, front, half_width, min_points=1):
    """Nearest obstacle ahead of the robot, within the corridor it is about to drive through.

    Args:
        points: (N, 2+) obstacle points in base_footprint (x forward, y left).
        front: x of the robot's front edge in base_footprint.
        half_width: corridor half-width: the robot's half-width plus a lateral margin.
        min_points: fewer corridor points than this count as a clear corridor.

    Returns:
        (gap, nearest, count): distance from the front to the nearest corridor point (inf if the
        corridor is clear), that point's (x, y) or None, and the number of corridor points.
    """
    p = np.asarray(points, dtype=np.float64)
    if p.size == 0:
        return math.inf, None, 0
    p = p.reshape(len(p), -1)
    x, y = p[:, 0], p[:, 1]
    with np.errstate(invalid='ignore'):
        inside = np.isfinite(x) & np.isfinite(y) & (x >= front) & (np.abs(y) <= half_width)
    count = int(inside.sum())
    if count < max(min_points, 1):
        return math.inf, None, count
    i = np.flatnonzero(inside)[np.argmin(x[inside])]
    return float(x[i] - front), (float(x[i]), float(y[i])), count


def beyond(points, min_depth):
    """Points of an (N, 3) cloud in the radar's own frame at least min_depth from the radar.

    While the robot moves, the model fills its two shortest depth steps (0.26 and 0.43 m) with
    hundreds to over a thousand false returns per frame; at rest it puts nothing there (2026-11-16
    floor runs). Beyond them (step 3, 0.61 m, and on) it tracked a reflector correctly while moving.
    """
    p = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return p[np.linalg.norm(p, axis=1) >= min_depth]


def confirmed_gap(gaps, confirm=2):
    """The gap at least `confirm` of the recent frames agree on.

    gaps: one corridor gap per recent obstacle frame, each already moved to the robot's current
    pose (inf: that frame's corridor was clear). An obstacle counts only once `confirm` frames show
    something at or within a distance, so the result is the confirm-th smallest gap. This rejects
    the model's single-frame bursts of false near returns while the robot moves (2026-11-16 floor
    runs: hundreds of rays at its shortest depth in isolated frames), and with confirm < len(gaps)
    still tolerates a frame that misses a real obstacle. Fewer than `confirm` frames: NaN (unknown).
    """
    values = sorted(g for g in gaps if not math.isnan(g))
    return values[confirm - 1] if confirm >= 1 and len(values) >= confirm else math.nan


def choose_heading(points, angles_deg, half_width, front, need, sides=(1, -1)):
    """The smallest turn in place after which the corridor ahead is clear for `need` metres.

    Args:
        points: (N, 2+) obstacle points in base_footprint now (x forward, y left).
        angles_deg: candidate turn sizes in degrees; each is tried to the left (+) and right (-).
        half_width, front: the corridor (as for corridor_gap).
        need: free distance required along the new heading.
        sides: which sides to consider: (1, -1) both, (1,) left only, (-1,) right only.

    Returns:
        (psi, table): the turn in radians (+ = left, counter-clockwise), None if no candidate is
        clear; table lists (signed angle in degrees, corridor gap after that turn) per candidate.
        Points the radar cannot see count as free: the caller must check again after turning.
        When both sides are clear at the smallest angle, it turns away from where the obstacle
        mass ahead sits (mean y of the points up to 1.5 m ahead).
    """
    p = np.asarray(points, dtype=np.float64)
    p = p.reshape(len(p), -1)[:, :2] if p.size else np.zeros((0, 2))
    x, y = p[:, 0], p[:, 1]
    ahead = (x >= front) & (x <= front + 1.5) & (np.abs(y) <= 1.0)
    lean = float(np.mean(y[ahead])) if ahead.any() else 0.0
    table = []
    for a in sorted(set(abs(float(v)) for v in angles_deg)):
        for sign in sides:
            psi = math.radians(sign * a)
            c, s = math.cos(psi), math.sin(psi)
            rotated = np.stack([c * x + s * y, -s * x + c * y], axis=1)     # the frame after turning
            table.append((sign * a, corridor_gap(rotated, front, half_width)[0]))
    feasible = [(a, g) for a, g in table if g >= need]
    if not feasible:
        return None, table
    smallest = min(abs(a) for a, _ in feasible)
    best = [(a, g) for a, g in feasible if abs(a) == smallest]
    if len(best) == 2 and best[0][1] == best[1][1]:
        chosen = smallest if lean <= 0 else -smallest      # obstacle on the right: go left
    else:
        chosen = max(best, key=lambda t: t[1])[0]
    return math.radians(chosen), table


def wrap(angle):
    """Angle in radians wrapped to [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


class Approach:
    """State machine of approach-and-stop (and optionally avoid) runs. Times are seconds on one clock.

    Feed it every enable message with enable(), then call step() at a fixed rate; step() returns
    the (linear, angular) command. `summary` describes the current or last run. After the final
    stop the run is measured once more at rest (settled_gap, overshoot), then its summary is
    appended to `finished` (settled False if no frame arrived at rest, or a new run began first).
    """

    def __init__(self, speed=0.05, stop_gap=0.50, start_gap=0.80, max_travel=1.0,
                 perception_timeout=0.8, odom_timeout=0.3, enable_timeout=0.3, rearm=1.0,
                 reaction=0.25, settle=0.5, settle_window=1.5, drive=True, avoid=False,
                 avoid_angles=(15, 20, 30, 40, 50, 60), avoid_clear=1.0, avoid_distance=0.6,
                 turn_rate=0.2, settle_time=1.5, rotate_clearance=0.40, turn_timeout=4.0,
                 front=0.11, half_width=0.26, avoid_half_width=0.36, escape_hop=0.3, avoid_side='auto',
                 stall_time=3.0, stall_travel=0.01):
        values = dict(speed=speed, stop_gap=stop_gap, start_gap=start_gap, max_travel=max_travel,
                      perception_timeout=perception_timeout, odom_timeout=odom_timeout,
                      enable_timeout=enable_timeout, rearm=rearm, reaction=reaction,
                      stall_time=stall_time, stall_travel=stall_travel)
        if not all(math.isfinite(v) and v > 0 for v in values.values()):
            raise ValueError(f'approach settings must be finite and positive: {values}')
        if speed > 0.10:
            raise ValueError('speed above 0.10 m/s, the absolute cap of radar_navigation\'s base')
        if start_gap < stop_gap:
            raise ValueError('start_gap must be at least stop_gap')
        avoid_values = dict(avoid_clear=avoid_clear, avoid_distance=avoid_distance, turn_rate=turn_rate,
                            settle_time=settle_time, rotate_clearance=rotate_clearance,
                            turn_timeout=turn_timeout, half_width=half_width, avoid_half_width=avoid_half_width,
                            escape_hop=escape_hop)
        if avoid and not all(math.isfinite(v) and v > 0 for v in avoid_values.values()):
            raise ValueError(f'avoid settings must be finite and positive: {avoid_values}')
        if avoid and turn_rate > 0.35:
            raise ValueError('turn_rate above 0.35 rad/s, the absolute cap of radar_navigation\'s base')
        if avoid and avoid_clear < stop_gap:
            raise ValueError('avoid_clear must be at least stop_gap')
        if avoid and avoid_half_width < half_width:
            raise ValueError('avoid_half_width must be at least half_width')
        if avoid and not avoid_angles:
            raise ValueError('avoid_angles is empty')
        if avoid_side not in ('auto', 'left', 'right'):
            raise ValueError("avoid_side must be 'auto', 'left' or 'right'")
        self.avoid_side = avoid_side
        self.sides = {'auto': (1, -1), 'left': (1,), 'right': (-1,)}[avoid_side]
        if avoid_side != 'auto':     # a forced side may need to turn further: beyond the radar's view
            avoid_angles = tuple(sorted(set(avoid_angles) | {70, 80, 90}))
        self.__dict__.update(values)
        self.__dict__.update(avoid_values)
        self.avoid, self.avoid_angles, self.front = bool(avoid), tuple(avoid_angles), front
        self.settle, self.settle_window = settle, settle_window
        self.enable_at = -math.inf      # receipt time of the last enable=true message
        self._absent_since = None       # since when the enable has been absent (None: present)
        self.state = IDLE if drive else MONITORING
        self.reason = 'waiting_for_enable' if drive else 'monitoring_only'
        self.summary = None
        self.finished = []              # summaries of completed runs, for the caller to collect
        self.runs = 0
        self._leg_start = None          # (x, y) where the current straight leg began
        self._settled = []
        self._phase = self._phase_start = self._turn_target = self._turn_dir = self._yaw0 = None
        self._escape_start = None       # (x, y) where the escape began (hops add up from there)
        self._progress = None           # (time, (x, y)) of the last stall_travel of progress while driving

    def enable(self, now, value):
        """An enable message: True refreshes the lease, False releases it at once."""
        self.enable_at = now if value else -math.inf

    def enabled(self, now):
        return 0 <= now - self.enable_at <= self.enable_timeout

    def travel(self, pose):
        """Distance covered on the current straight leg (approach, or escape after a turn)."""
        if self._leg_start is None or pose is None:
            return 0.0
        return math.hypot(pose[0] - self._leg_start[0], pose[1] - self._leg_start[1])

    def step(self, now, gap, perception_age, odom_age, pose, points=None):
        """One control tick.

        Args:
            now: current time.
            gap: distance from the robot's front to the nearest corridor obstacle at the robot's
                current pose and heading: inf if the corridor is clear, NaN if unknown.
            perception_age: now minus the capture time of the newest obstacle cloud (inf if none).
            odom_age: now minus the stamp of the newest odometry pose (inf if none).
            pose: (x, y) or, with avoid, (x, y, yaw) of the robot in the odometry frame, or None.
            points: with avoid, the obstacle points (N, 2+) in base_footprint now, for planning.

        Returns:
            (linear m/s, angular rad/s).
        """
        enabled, press = self.enabled(now), False
        if enabled:
            press = self._absent_since is not None and now - self._absent_since >= self.rearm
            self._absent_since = None
        elif self._absent_since is None:
            self._absent_since = now
        problem = self._problem(gap, perception_age, odom_age, pose)

        if self.state == MONITORING:
            return 0.0, 0.0
        self._settle(now, gap, perception_age, pose)
        if self.state in (STOPPED, REFUSED):
            if not enabled and now - self._absent_since >= self.rearm:
                self.state, self.reason = IDLE, 'waiting_for_enable'
            return 0.0, 0.0

        if self.state == IDLE:
            if not press:
                if enabled:
                    self.reason = 'enable held since before: release it, then press again'
                else:
                    self.reason = 'waiting_for_enable' if problem is None else f'not_ready: {problem}'
                return 0.0, 0.0
            near_start = problem is None and not gap > self.start_gap
            if near_start and not self.avoid:
                problem = f'obstacle_within_start_gap ({gap:.2f} m <= {self.start_gap:.2f} m)'
            if problem is None and self.avoid and len(pose) < 3:
                problem = 'no_heading_in_pose'
            if problem is not None:
                self.state, self.reason = REFUSED, problem
                return 0.0, 0.0
            if self.summary is not None and 'settled' not in self.summary:
                self._finish(settled=False)    # the previous run's rest measurement was cut short
            self.runs += 1
            self._leg_start = tuple(pose[:2])
            self._settled = []
            self.summary = dict(run=self.runs, started=now, start_gap=_round(gap), state=DRIVING)
            if near_start:
                # avoid from here: already near an obstacle, go around it without driving closer.
                # (Nothing within ~0.6 m of the front is visible at all: the ignored near zone.)
                self.summary['approach'] = 'skipped: started within start_gap'
                return self._begin_settling(now, 'plan')
            self.state, self.reason = DRIVING, 'driving'
            self._progress = (now, tuple(pose[:2]))

        if not enabled:
            return self._stop(now, 'enable_released', gap, pose)
        if self.state == DRIVING:
            return self._drive(now, gap, problem, pose)
        if self.state == ESCAPING:
            return self._escape(now, gap, problem, pose)
        if self.state == SETTLING:
            return self._settling(now, gap, problem, pose, points)
        return self._turning(now, gap, problem, pose)

    def _stalled(self, now, pose):
        """True once odometry has shown less than stall_travel of progress for stall_time."""
        t0, p0 = self._progress
        if math.hypot(pose[0] - p0[0], pose[1] - p0[1]) >= self.stall_travel:
            self._progress = (now, tuple(pose[:2]))
            return False
        return now - t0 >= self.stall_time

    def _drive(self, now, gap, problem, pose):
        travel = self.travel(pose)
        if problem is not None:
            return self._stop(now, problem, gap, pose)
        if self._stalled(now, pose):
            return self._stop(now, 'base_not_moving', gap, pose)
        if gap - self.speed * self.reaction <= self.stop_gap:
            if self.state == DRIVING and self.avoid:
                self.summary['approach'] = dict(gap_at_stop=_round(gap), travel=round(travel, 4),
                                                duration=round(now - self.summary['started'], 3))
                return self._begin_settling(now, 'plan')
            return self._stop(now, 'obstacle', gap, pose)
        if self.state == DRIVING and travel >= self.max_travel:
            return self._stop(now, 'max_travel', gap, pose)
        return self.speed, 0.0

    def _escape(self, now, gap, problem, pose):
        """One verified hop: moving detections are ignored, the at-rest check before it covers it."""
        if problem is not None and problem != 'no_obstacle_estimate':
            return self._stop(now, problem, gap, pose)
        if self._stalled(now, pose):
            return self._stop(now, 'base_not_moving', gap, pose)
        escaped = math.hypot(pose[0] - self._escape_start[0], pose[1] - self._escape_start[1])
        if escaped >= self.avoid_distance - 1e-9:
            self.summary['escaped'] = round(escaped, 4)
            return self._stop(now, 'avoided', gap, pose)
        if self.travel(pose) >= self.escape_hop:
            self.summary['escaped'] = round(escaped, 4)
            return self._begin_settling(now, 'recheck')
        return self.speed, 0.0

    def _begin_settling(self, now, phase):
        self.state, self._phase, self._phase_start = SETTLING, phase, now
        self.reason = {'plan': 'settling before planning the turn', 'check': 'settling before checking the new heading',
                       'recheck': 'settling before the next escape hop'}[phase]
        return 0.0, 0.0

    def _settling(self, now, gap, problem, pose, points):
        if problem is not None:
            return self._stop(now, problem, gap, pose)
        if now - self._phase_start < self.settle_time:
            return 0.0, 0.0
        if self._phase == 'plan':
            p = np.zeros((0, 2)) if points is None else np.asarray(points, dtype=np.float64)
            p = p.reshape(len(p), -1)[:, :2] if p.size else np.zeros((0, 2))
            nearest = float(np.min(np.hypot(p[:, 0], p[:, 1]))) if len(p) else math.inf
            # a wider corridor than for stopping: going around, the robot passes beside the obstacle
            psi, table = choose_heading(p, self.avoid_angles, self.avoid_half_width, self.front, self.avoid_clear,
                                        sides=self.sides)
            self.summary['plan'] = dict(candidates=[[a, _round(g)] for a, g in table],
                                        chosen_deg=None if psi is None else round(math.degrees(psi), 1),
                                        nearest_point=_round(nearest), gap=_round(gap))
            if nearest < self.rotate_clearance:
                return self._stop(now, 'too_close_to_turn', gap, pose)
            if psi is None:
                return self._stop(now, 'no_free_side', gap, pose)
            self._yaw0, self._turn_target = pose[2], pose[2] + psi
            self._turn_dir, self._phase_start = (1 if psi > 0 else -1), now
            self._turn_deadline = now + abs(psi) / self.turn_rate + self.turn_timeout   # time to turn + margin
            self.state, self.reason = TURNING, f'turning {math.degrees(psi):+.0f} deg'
            return 0.0, 0.0
        if self._phase == 'check':
            # the radar now looks along the new heading, from frames captured at rest
            self.summary['turned_deg'] = round(math.degrees(wrap(pose[2] - self._yaw0)), 1)
            self.summary['check_gap'] = _round(gap)
            if not gap > self.avoid_clear:
                return self._stop(now, 'blocked_after_turn', gap, pose)
            self._escape_start = tuple(pose[:2])
        else:
            # recheck between hops, at rest: clear for the next hop and the stop distance after it
            self.summary.setdefault('rechecks', []).append(_round(gap))
            escaped = math.hypot(pose[0] - self._escape_start[0], pose[1] - self._escape_start[1])
            hop = min(self.escape_hop, self.avoid_distance - escaped)
            if not gap > hop + self.stop_gap:
                return self._stop(now, 'obstacle', gap, pose)
        self._leg_start = tuple(pose[:2])
        self._progress = (now, tuple(pose[:2]))
        self.state, self.reason = ESCAPING, 'escaping'
        return self.speed, 0.0

    def _turning(self, now, gap, problem, pose):
        if problem is not None and problem != 'no_obstacle_estimate':
            return self._stop(now, problem, gap, pose)
        remaining = wrap(self._turn_target - pose[2]) * self._turn_dir
        if remaining <= self.turn_rate * self.reaction:      # what still turns while the stop takes effect
            return self._begin_settling(now, 'check')
        if now > self._turn_deadline:
            return self._stop(now, 'turn_timeout', gap, pose)
        return 0.0, self._turn_dir * self.turn_rate

    def _stop(self, now, reason, gap, pose):
        travel = self.travel(pose)
        self.state, self.reason = STOPPED, reason
        self.summary.update(state=STOPPED, reason=reason, stopped=now,
                            duration=round(now - self.summary['started'], 3),
                            gap_at_stop=_round(gap), travel_at_stop=round(travel, 4))
        return 0.0, 0.0

    def _problem(self, gap, perception_age, odom_age, pose):
        if not perception_age <= self.perception_timeout:
            return 'stale_perception'
        if not odom_age <= self.odom_timeout or pose is None:
            return 'stale_odometry'
        if math.isnan(gap):
            return 'no_obstacle_estimate'
        return None

    def _settle(self, now, gap, perception_age, pose):
        """After a stop: the gap the model measures once the robot is at rest, and the overshoot.

        Uses frames captured from `settle` s after the stop decision, over `settle_window` s; waits
        up to 2 s longer for a first one. Runs in every state until done, since the operator
        usually releases the enable right after the stop.
        """
        s = self.summary
        if s is None or s['state'] != STOPPED or 'settled' in s:
            return
        rest = s['stopped'] + self.settle
        if now - perception_age >= rest and math.isfinite(gap):
            self._settled.append(gap)          # frames captured after the robot came to rest
        if now >= rest + self.settle_window and (self._settled or now >= rest + self.settle_window + 2):
            travel = self.travel(pose)
            s.update(travel=round(travel, 4), overshoot=round(travel - s['travel_at_stop'], 4))
            if self._settled:
                s.update(settled_gap=round(statistics.median(self._settled), 4),
                         settled_samples=len(self._settled))
            self._finish(settled=bool(self._settled))

    def _finish(self, settled):
        self.summary['settled'] = settled
        self.finished.append(dict(self.summary))


def _round(value):
    """For JSON: a rounded number, 'inf' (corridor clear) or None (NaN, unknown)."""
    return round(value, 4) if math.isfinite(value) else None if math.isnan(value) else 'inf'
