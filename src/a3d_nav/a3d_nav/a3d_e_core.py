"""A3D-E: deadlock detection + virtual-target + simulated-annealing escape.

This module is deliberately a *post-processing layer* over an A3DResult.  It
does not modify A3D's SS-Map, DBSCAN, SVD, TFSH or TFSF code.  The base A3D
node is unchanged except for a single `evaluate_planning` hook used by the
subclass in `a3d_e_node.py`.

State machine: NAVIGATE -> ESCAPE -> NAVIGATE / ABORT / ARRIVED.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math

import numpy as np

from .a3d_core import A3DParams, A3DResult, steering_weights


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class EscapeParams:
    enabled: bool = True
    # ablation: 'sa' | 'greedy' | 'random' | 'off'
    selector: str = 'sa'
    # Arrival radius in the planner frame; the node's goal_tolerance is kept
    # in sync so A3D and A3D-E agree.
    goal_tolerance: float = 1.0

    # D1 force collapse
    d1_v_ratio: float = 0.05
    d1_time: float = 3.0
    # D2 position stagnation
    d2_enabled: bool = False
    d2_window: float = 10.0
    d2_displacement: float = 0.5
    # D3 heading oscillation
    d3_window: float = 10.0
    d3_angle_deg: float = 90.0
    d3_count: int = 3
    # D3 must also see a lack of progress: on the rough base the selected
    # sector can flip while the robot is still closing on the goal.  A
    # deadlock has to stop improving best_dist, not merely be steering-noisy.
    d3_stall_time: float = 15.0
    # D4 forward free-space collapse
    d4_forward_h: float = 0.25
    d4_time: float = 1.0
    # D4 must not fire while best_dist is still improving (S-curves, corridor
    # turns).  Only a genuinely stalled robot may declare forward collapse.
    d4_stall_time: float = 30.0
    # D4 now needs the forward free-space collapse (h_fwd, v_R) AND the
    # frame/odometry progress gate.  The h/v must hold for d4_frames.
    d4_frames: int = 40
    # short post-ESCAPE grace: let A3D resume the original goal before the
    # detectors may fire again (frames @20 Hz).
    post_escape_frames: int = 100
    # Control-frame progress window (odometry checkpoint).  A checkpoint is
    # placed at the current pose; the robot must get progress_radius away from
    # it within progress_frames control frames.  If it never does, the robot is
    # genuinely stuck and ESCAPE is allowed.  Frames (20 Hz) instead of seconds.
    # All deadlock windows are counted in control frames (20 Hz), not seconds.
    d1_frames: int = 60
    d2_window_frames: int = 200
    d3_window_frames: int = 200
    progress_radius: float = 2.0
    progress_frames: int = 300
    detect_grace_frames: int = 1200
    # D4 must also see the force collapse: on rough ground h_forward can dip
    # transiently while the robot is still making progress.  A3D-E must not
    # abandon a corridor it can still traverse.
    d4_v_ratio: float = 0.10
    detect_grace: float = 3.0

    # virtual-target selection
    h_min: float = 0.20
    h_free: float = 0.30
    exit_time: float = 2.0
    min_escape_time: float = 3.0
    min_escape_progress: float = 0.2
    max_escape_time: float = 120.0
    replan_interval: float = 5.0
    fail_max: int = 3
    # Random rear-side virtual point (world x, y), sampled from the 15 m SSLAM.
    # The robot drives to the point, then resumes the original goal; it does not
    # keep escaping until the goal sector happens to be free.
    rear_point: bool = True
    vp_dist_min: float = 2.5
    vp_dist_max: float = 12.0
    vp_angle_lo: float = 100.0    # body-frame rear-left lobe  [lo, hi]
    vp_angle_hi: float = 170.0
    vp_angle_lo2: float = 190.0   # body-frame rear-right lobe [lo2, hi2]
    vp_angle_hi2: float = 260.0
    # lateral offset from the body axis: keeps the sample in the two rear
    # SIDES instead of the rear corridor (which just walks the robot back/forth)
    vp_lateral_min: float = 3.0
    vp_arrive: float = 0.8
    # P0.5 goal-side bypass: when the goal sector is blocked by a ridge, sample
    # the first escape point on the GOAL side (35-100 deg off the goal bearing,
    # closer to the goal) instead of the rear hemisphere.
    goal_side_point: bool = True
    goal_side_dist: float = 20.0
    goal_side_angle_lo: float = 35.0
    goal_side_angle_hi: float = 100.0
    goal_side_dist_min: float = 4.0
    goal_side_dist_max: float = 12.0
    goal_side_slope: float = 18.0
    # Do not pick a point on the ridge top: a locally flat 4 m-high patch is
    # free but the path crosses the ridge.  Keep the bypass near the current
    # elevation (small descent allowed).
    goal_side_dz_min: float = -0.8
    goal_side_dz_max: float = 0.6
    # Debug/reproduction only: force the first escape point to the +1/-1
    # side of the goal-anchor line.  0 = let the map choose (default).
    force_side: int = 0
    # When the A3D field has no traversable cell at all (a steep trap), the
    # escape still has to move.  The virtual point / rear sector is driven at
    # this floor instead of h_i (which is 0).  The point itself is sampled on
    # M2 with a slope limit, so the destination is locally sane.
    escape_min_v_ratio: float = 0.25
    # Side waypoint chain: after ESCAPE is triggered at A, keep chaining points
    # on the same side of the goal until the phase of the current point B around
    # the goal G differs from A by phase_stop_deg; then resume the original goal.
    phase_stop_deg: float = 30.0
    chain_step_deg: float = 2.0
    chain_max_points: int = 20

    # --- nested escape (V1.3) -------------------------------------------
    # The gate that starts an escape is re-used *inside* the escape.  When it
    # fires again (virtual point stops getting closer, or the field collapses
    # with no progress) the escape is escalated instead of being abandoned:
    #   level 1 -> level 2 : drop the current point, flip the chain side and
    #                        push the next point further out;
    #   level 2 -> restart : drop every escape level and start a brand-new
    #                        escape from the current pose (fail memory kept).
    # max_escape_resets bounds the restart loop so a dead robot still aborts.
    nested_escape: bool = True
    max_escape_level: int = 2
    max_escape_resets: int = 3
    vp_progress_radius: float = 0.5     # [m] the VP distance must improve by
    vp_progress_frames: int = 200       # [frames @20 Hz = 10 s]
    l2_side_flip: bool = True
    l2_dist_scale: float = 1.5
    w_h: float = 1.0
    w_goal: float = 2.0
    # Rear-hemisphere bias.  The escape must back out of the concave first;
    # continuing to pull toward the real goal is exactly what drives A3D into
    # the back wall.  +1 at 180 deg from the goal, -1 toward the goal.
    w_rear: float = 2.5
    # Close to the goal, the rear bias hurts: it sends the robot away from the
    # last 10 m (seen at (20,-8) choosing west).  Use a weaker rear term and
    # exit ESCAPE early when the goal sector is free.
    close_goal_dist: float = 15.0
    close_goal_w_rear: float = 1.0
    close_goal_exit_dist: float = 12.0
    w_fail: float = 0.5
    w_stability: float = 0.5

    sa_iterations: int = 40
    sa_gamma: float = 0.90
    sa_p0: float = 0.80
    sa_seed: int = 7


@dataclass
class EscapeDebug:
    mode: str = 'NAVIGATE'
    reason: str = ''
    virtual_sector: int = -1
    real_goal_sector: int = -1
    escape_time: float = 0.0
    h_forward: float = 0.0
    z: float = 0.0
    field_blind: bool = False
    events: list = field(default_factory=list)


class A3DEscape:
    """Small, deterministic A3D-E layer (pure NumPy/scalar; ms-level)."""

    def __init__(self, a3d: A3DParams, ep: EscapeParams):
        self.a3d = a3d
        self.p = ep
        n = a3d.n_sectors
        self.n = n
        self.mode = 'NAVIGATE'
        self.reason = ''
        self.virtual_sector = -1
        self.virtual_point = None      # (x, y) world frame, rear-side escape point
        self._last_pose = None
        self.goal = None               # (x, y) real goal, set by the node
        self.escape_anchor = None      # A: pose at ESCAPE entry
        self.escape_phase0 = 0.0       # phase of A around the goal G
        self.chain_side = 0            # +1/-1, side of the GA line kept by the chain
        self.chain_count = 0
        self.real_goal_sector = -1
        self.escape_start = None
        self.escape_start_dist = None
        self.last_plan_time = None
        self.exit_since = None
        self.d1_since = None
        self.d1_count = 0
        self.d4_count = 0
        self._grace_until = -1
        self.d4_since = None
        self._frame = 0
        self._cp = None
        self._cp_frame = 0
        self.progress_stalled = False
        self.pose_hist = deque()
        self.theta_hist = deque()
        self.last_progress_time = None
        self.fail_counts = np.zeros(n, dtype=int)
        self.last_escape_sector = None
        self.best_dist = float('inf')
        self.first_update = None
        self.escape_count = 0
        # nested-escape state (V1.3)
        self.escape_level = 0          # 0 = not escaping, 1/2 = escape level
        self.escape_resets = 0         # hard restarts of the whole stack
        self.forced_side = 0           # +1/-1: side forced for the next point
        self.vp_dist_scale = 1.0       # >=1: pushes the next point further out
        self.vp_best_dist = float('inf')
        self.vp_cp_frame = 0
        self._gate_reason = ''
        self.field_blind = False
        self.rng = np.random.default_rng(ep.sa_seed)
        self.events = []
        self.debug = EscapeDebug()

    # ------------------------------------------------------------------ utils
    def _event(self, text: str) -> None:
        self.reason = text
        self.events.append(text)
        if len(self.events) > 100:
            self.events.pop(0)

    @staticmethod
    def _idx_window(n: int, center: int, half: int) -> np.ndarray:
        return np.array([(center + d) % n for d in range(-half, half + 1)])

    def _stability_margin(self, result: A3DResult, i: int) -> float:
        valid = result.counts[i] >= self.a3d.min_points
        if not np.any(valid):
            return 0.0
        p = result.pa[i, valid]
        r = result.ra[i, valid]
        good = np.isfinite(p) & np.isfinite(r)
        if not np.any(good):
            return 0.0
        rp_up = math.radians(self.a3d.r_pitch_up_deg)
        rp_down = math.radians(self.a3d.r_pitch_down_deg)
        rr = math.radians(self.a3d.r_roll_deg)
        pp = p[good]
        mp = np.where(pp >= 0.0,
                      1.0 - pp / max(rp_up, 1e-6),
                      1.0 - (-pp) / max(rp_down, 1e-6))
        mr = 1.0 - np.abs(r[good]) / max(rr, 1e-6)
        return float(np.clip(np.minimum(mp, mr).min(), 0.0, 1.0))

    def _energy(self, result: A3DResult, i: int) -> float:
        h = float(np.clip(result.h[i], 0.0, 1.0))
        delta = wrap_angle(result.angles[i] - result.goal_bearing)
        c = 1.0 - min(1.0, self.fail_counts[i] / max(1, self.p.fail_max))
        m = self._stability_margin(result, i)
        # Lower is better.  h appears once (paper Eq. 14); A3D's TFSF already
        # uses h^2, so no double square here.  The rear term is +1 opposite the
        # goal and -1 toward it: A3D-E prefers to back out of the concave.
        w_rear = float(getattr(self, '_w_rear_eff', self.p.w_rear))
        return -(self.p.w_h * h + self.p.w_goal * math.cos(delta)
                 - w_rear * math.cos(delta)
                 + self.p.w_fail * c + self.p.w_stability * m)

    def _select(self, result: A3DResult, allowed: np.ndarray) -> int:
        cand = np.where(allowed)[0]
        if len(cand) == 0:
            return -1
        energies = np.array([self._energy(result, int(i)) for i in cand])
        if self.p.selector == 'greedy':
            return int(cand[int(np.argmin(energies))])
        if self.p.selector == 'random':
            return int(self.rng.choice(cand))
        # SA: start from the best-energy candidate (normally the rear
        # hemisphere); the old real-goal start kept re-entering the wall.
        start = int(cand[np.argmin(energies)])
        # adaptive initial temperature from random neighbour energy jumps
        jumps = []
        for _ in range(8):
            j = int(self.rng.choice(cand))
            if j != start:
                jumps.append(abs(self._energy(result, j) - self._energy(result, start)))
        mean_jump = float(np.mean(jumps)) if jumps else 0.05
        T = max(1e-3, -mean_jump / math.log(max(self.p.sa_p0, 1e-6)))
        cur = start
        best = cur
        best_e = float(self._energy(result, cur))
        cur_e = best_e
        pos = int(np.where(cand == cur)[0][0])
        for _ in range(max(1, self.p.sa_iterations)):
            step = int(self.rng.choice([-3, -2, -1, 1, 2, 3]))
            npos = int(np.clip(pos + step, 0, len(cand) - 1))
            nxt = int(cand[npos])
            nxt_e = float(self._energy(result, nxt))
            d_e = nxt_e - cur_e
            if d_e <= 0.0 or self.rng.random() < math.exp(-d_e / max(T, 1e-9)):
                cur, cur_e, pos = nxt, nxt_e, npos
            if cur_e < best_e:
                best, best_e = cur, cur_e
            T *= self.p.sa_gamma
        return int(best)

    # ------------------------------------------------------------- detectors
    def _detectors(self, result: A3DResult, pose: np.ndarray, dist: float,
                   now: float):
        x, y = float(pose[0]), float(pose[1])
        if self._frame < self._grace_until:
            return ''
        # D4: the 0-deg (straight-ahead) path candidacy, not a +-34/+-90
        # aggregate.  "Forward collapse" = the 0-deg path is not a candidate
        # or its TFSH is below d4_forward_h.
        h_fwd = float(result.h[0])
        fwd_ok = bool(result.candidates[0]) and h_fwd >= self.p.d4_forward_h
        self.debug.h_forward = h_fwd
        if (self.progress_stalled and (not fwd_ok)
                and result.v_ratio < self.p.d4_v_ratio):
            self.d4_count += 1
            if self.d4_count >= self.p.d4_frames:
                return 'D4'
        else:
            self.d4_count = 0
        # D1: force collapse (v_R low), sustained
        if result.v_ratio < self.p.d1_v_ratio:
            self.d1_count += 1
            if self.d1_count >= self.p.d1_frames:
                return 'D1'
        else:
            self.d1_count = 0

        # D2: position stagnation in a sliding window (off by default in the
        # slow Gazebo/GUI path; enable for a real chassis with current feedback)
        if self.p.d2_enabled:
            self.pose_hist.append((self._frame, x, y))
            while (self.pose_hist
                   and self._frame - self.pose_hist[0][0] > self.p.d2_window_frames):
                self.pose_hist.popleft()
            if (self.pose_hist
                    and self._frame - self.pose_hist[0][0] >= self.p.d2_window_frames * 0.9):
                dx = x - self.pose_hist[0][1]
                dy = y - self.pose_hist[0][2]
                if math.hypot(dx, dy) < self.p.d2_displacement:
                    return 'D2'

        # D3: heading oscillation (adjacent selected path flips > 90 deg),
        # only while the robot is spatially stuck.
        # stagnation for D3 is the same frame/odometry progress gate
        self.theta_hist.append((self._frame, float(result.theta)))
        while (self.theta_hist
               and self._frame - self.theta_hist[0][0] > self.p.d3_window_frames):
            self.theta_hist.popleft()
        flips = 0
        prev = None
        for _, th in self.theta_hist:
            if prev is not None and abs(wrap_angle(th - prev)) > math.radians(self.p.d3_angle_deg):
                flips += 1
            prev = th
        if flips >= self.p.d3_count and self.progress_stalled:
            return 'D3'

        return ''

    # ---------------------------------------------------------------- escape
    def _escape_gate(self, result: A3DResult) -> str:
        """Re-use the escape-start gate *inside* ESCAPE.

        Two signals, both "am I still making progress":
          * D1 (force collapse) -- same normalised v_ratio detector as
            NAVIGATE, but additionally gated by the frame/odometry progress
            checkpoint, otherwise a single blind frame would escalate;
          * VP stall -- the distance to the active virtual point has not
            improved by ``vp_progress_radius`` within ``vp_progress_frames``.
        Returns '' while the escape is working, else a short reason string.
        """
        if result.v_ratio < self.p.d1_v_ratio:
            self.d1_count += 1
        else:
            self.d1_count = 0
        if self.d1_count >= self.p.d1_frames and self.progress_stalled:
            return 'D1'

        if self.virtual_point is None or self._last_pose is None:
            return ''
        d = self.point_distance(self._last_pose)
        if d < self.vp_best_dist - self.p.vp_progress_radius:
            self.vp_best_dist = d
            self.vp_cp_frame = self._frame
            return ''
        if self._frame - self.vp_cp_frame >= self.p.vp_progress_frames:
            return f'VP-stall({d:.1f}m)'
        return ''

    def _escalate(self, result: A3DResult, now: float, reason: str) -> None:
        """Go from escape level 1 to level 2: same gate, different point."""
        self.escape_level += 1
        if self.p.l2_side_flip:
            self.forced_side = -self.chain_side if self.chain_side else -1
        self.chain_side = 0
        self.chain_count = 0
        self.vp_dist_scale *= self.p.l2_dist_scale
        self.virtual_point = None
        self.virtual_sector = -1
        self.vp_best_dist = float('inf')
        self.vp_cp_frame = self._frame
        self.d1_count = 0
        self.exit_since = None
        self.last_plan_time = now
        self._event(f'ESCAPE L{self.escape_level}: {reason} -> resample '
                    f'(side {self.forced_side:+d}, dist x{self.vp_dist_scale:.2f})')

    def note_scan(self, duration: float) -> None:
        """A turn-in-place scan must not count as "no progress".

        Shifts the escape clocks by the scan duration and re-bases every stall
        detector, so the robot is not immediately escalated after the scan.
        """
        d = max(0.0, float(duration))
        if self.escape_start is not None:
            self.escape_start += d
        if self.last_plan_time is not None:
            self.last_plan_time += d
        if self._last_pose is not None:
            self._cp = (float(self._last_pose[0]), float(self._last_pose[1]))
        self._cp_frame = self._frame
        self.progress_stalled = False
        self.vp_best_dist = float('inf')
        self.vp_cp_frame = self._frame
        self.d1_count = 0
        self.d4_count = 0
        self.theta_hist.clear()

    def exit_all_escapes(self) -> None:
        """Drop every escape level (used when the whole escape is useless).

        The fail memory of the sector that just failed is kept, and is charged
        by the next ``_enter_escape``.
        """
        if self.virtual_sector >= 0:
            self.last_escape_sector = self.virtual_sector
        self.mode = 'NAVIGATE'
        self.virtual_point = None
        self.virtual_sector = -1
        self.escape_anchor = None
        self.escape_phase0 = 0.0
        self.chain_side = 0
        self.chain_count = 0
        self.forced_side = 0
        self.vp_dist_scale = 1.0
        self.vp_best_dist = float('inf')
        self.vp_cp_frame = self._frame
        self.escape_start = None
        self.escape_start_dist = None
        self.last_plan_time = None
        self.exit_since = None
        self.d1_count = 0
        self.d4_count = 0
        self.d1_since = None
        self.d4_since = None
        self.escape_level = 0
        self.field_blind = False
        self.escape_resets += 1

    def _restart_escape(self, result: A3DResult, now: float, reason: str) -> None:
        """Level 2 also failed: wipe the stack and start a brand-new escape."""
        self._event(f'ESCAPE L{self.escape_level} failed ({reason}); '
                    f'reset all levels, restart escape #{self.escape_resets + 1}')
        self.exit_all_escapes()
        if self.escape_resets > self.p.max_escape_resets:
            self.mode = 'ABORT'
            self._event(f'ABORT: {self.escape_resets} escape restarts exhausted')
            result.v_ratio = 0.0
            result.theta = 0.0
            return
        # a fresh anchor at the current pose, level 1 again
        self._enter_escape(result, now, 'restart', dist=float('nan'))

    def reset_after_escape(self, now: float) -> None:
        """Clear all deadlock/progress residue when ESCAPE hands control back.

        Without this, the checkpoint placed during the escape and the D1/D4
        counters otherwise re-trigger immediately on the (legitimately slow)
        goal navigation.
        """
        if self._last_pose is not None:
            self._cp = (float(self._last_pose[0]), float(self._last_pose[1]))
        self._cp_frame = self._frame
        self.progress_stalled = False
        self.field_blind = False
        self.theta_hist.clear()
        self.d1_count = 0
        self.d4_count = 0
        self.d1_since = None
        self.d4_since = None
        self.exit_since = None
        self.last_escape_sector = None
        self.chain_side = 0
        self.chain_count = 0
        self.last_progress_time = now
        self._grace_until = self._frame + self.p.post_escape_frames

    def _select_for_dist(self, result: A3DResult,
                         allowed: np.ndarray, dist: float) -> int:
        self._w_rear_eff = (self.p.close_goal_w_rear
                            if dist is not None and dist < self.p.close_goal_dist
                            else self.p.w_rear)
        return self._select(result, allowed)

    def _enter_escape(self, result: A3DResult, now: float, reason: str,
                     dist: float = float('nan')) -> None:
        # The goal sector must come from the bearing, not from result.i_goal:
        # inside an escape i_goal has already been rewritten to the virtual
        # sector, so a restart would otherwise record the wrong sector.
        ang = wrap_angle(float(result.goal_bearing))
        self.real_goal_sector = int(
            round(ang / (2.0 * math.pi / self.n))) % self.n
        self.virtual_point = None
        if self._last_pose is not None and self.goal is not None:
            self.escape_anchor = (float(self._last_pose[0]), float(self._last_pose[1]))
            self.escape_phase0 = self.phase_of(self._last_pose)
        else:
            self.escape_anchor = None
            self.escape_phase0 = 0.0
        self.chain_side = 0
        self.chain_count = 0
        # every entry is a fresh level-1 escape
        self.escape_level = 1
        self.d1_count = 0
        self.vp_best_dist = float('inf')
        self.vp_cp_frame = self._frame
        self._gate_reason = ''
        if self.last_escape_sector is not None:
            self.fail_counts[self.last_escape_sector] += 1
        allowed = np.asarray(result.candidates, dtype=bool) & (result.h >= self.p.h_min)
        if not np.any(allowed):
            # conservative fallback: any observed free sector above h_min
            allowed = result.h >= self.p.h_min
        if not np.any(allowed):
            # No traversable cell at all: still enter ESCAPE.  The full
            # A3D-E stack (rear-sector selection, virtual point, chain,
            # nested levels) runs on M2; the motion floor below lets the
            # robot back out of the steep trap instead of holding forever.
            allowed = np.ones(self.n, dtype=bool)
            self.field_blind = True
            self._event(f'{reason}: no traversable cell -> blind ESCAPE')
        else:
            self.field_blind = False
        self.virtual_sector = self._select_for_dist(result, allowed, dist)
        self.escape_start = now
        self.escape_start_dist = float(dist) if np.isfinite(dist) else None
        self.last_plan_time = now
        self.escape_count += 1
        self.mode = 'ESCAPE'
        self.exit_since = None
        self._event(f'{reason} -> ESCAPE sector {self.virtual_sector} '
                    f'({self.p.selector})')
        if self.field_blind:
            self._blind_aim(result, self.virtual_sector)
        else:
            self._apply_virtual(result, allowed)

    def _blind_aim(self, result: A3DResult, sector: int) -> None:
        """Aim at a sector when the A3D field has no traversable cell.

        This is the only place that intentionally bypasses A3D's stability
        gate: the robot is already inside a trap, and the escape point was
        sampled on M2.  Speed is a fixed floor, not h_i (which is 0 here).
        """
        if sector < 0:
            sector = 0
        lv = int(sector) % self.n
        self.field_blind = True
        result.lam = steering_weights(
            self.n, lv, self.a3d.steering_mode, self.a3d.lambda_min,
            self.a3d.lambda_max, self.a3d.sigmoid_k,
            self.a3d.sigmoid_center_frac)
        result.attraction = np.zeros(self.n)
        result.best_path = lv
        result.theta = float(result.angles[lv])
        result.v_ratio = max(float(result.h[lv]), self.p.escape_min_v_ratio)
        result.i_goal = lv
        result.force = np.zeros(2)

    def _apply_virtual(self, result: A3DResult, allowed: np.ndarray | None = None) -> None:
        if self.virtual_sector < 0:
            return
        if allowed is None:
            allowed = np.asarray(result.candidates, dtype=bool)
        if not np.any(allowed):
            allowed = result.h >= self.p.h_min
        if not np.any(allowed):
            self._blind_aim(result, self.virtual_sector)
            return
        self.field_blind = False
        lv = self.virtual_sector
        lam = steering_weights(self.n, lv, self.a3d.steering_mode,
                               self.a3d.lambda_min, self.a3d.lambda_max,
                               self.a3d.sigmoid_k, self.a3d.sigmoid_center_frac)
        alignment = np.maximum(0.0, np.cos(result.angles - result.angles[lv]))
        att = lam * result.h ** 2 * alignment ** 2
        masked = np.where(allowed, att, -np.inf)
        best = int(np.argmax(masked))
        result.lam = lam
        result.attraction = att
        result.best_path = best
        result.theta = float(result.angles[best])
        result.v_ratio = float(np.clip(result.h[best], 0.0, 1.0))
        unit = np.stack([np.cos(result.angles), np.sin(result.angles)], axis=1)
        result.force = (att * allowed) @ unit
        result.i_goal = lv

    # ------------------------------------------------------- virtual point API
    def phase_of(self, pose) -> float:
        """Phase of a point around the real goal: atan2(y-Gy, x-Gx)."""
        if self.goal is None:
            return 0.0
        return math.atan2(float(pose[1]) - self.goal[1],
                          float(pose[0]) - self.goal[0])

    def phase_progress(self, pose) -> float:
        """Absolute phase change from the ESCAPE anchor A to this pose."""
        if self.escape_anchor is None or self.goal is None:
            return 0.0
        return abs(wrap_angle(self.phase_of(pose) - self.escape_phase0))

    def current_goal_sector(self, result: A3DResult) -> int:
        """Goal sector in the CURRENT body frame (the stored index goes stale
        once the robot turns while escaping)."""
        ang = wrap_angle(float(result.goal_bearing))
        return int(round(ang / (2.0 * math.pi / self.n))) % self.n

    def goal_sector_free(self, result: A3DResult) -> bool:
        """True when the current real-goal sector +/-1 is locally free."""
        i = self.current_goal_sector(result)
        idx = self._idx_window(self.n, i, 1)
        return bool(np.all(result.h[idx] > self.p.h_free))

    def set_virtual_point(self, point, result: A3DResult | None = None,
                          pose: np.ndarray | None = None) -> None:
        """Set a world-frame escape point; recompute its sector each tick."""
        self.virtual_point = (float(point[0]), float(point[1]))
        self.mode = 'ESCAPE'
        # a new point is a new approach attempt: restart the VP progress gate
        self.vp_best_dist = float('inf')
        self.vp_cp_frame = self._frame
        self.d1_count = 0
        if result is not None:
            self.apply_point(result, pose)

    def apply_point(self, result: A3DResult,
                    pose: np.ndarray | None = None) -> None:
        """Aim the A3D steering weights at the current virtual point."""
        if self.virtual_point is None:
            return
        pose = self._last_pose if pose is None else pose
        if pose is None:
            return
        vx, vy = self.virtual_point
        bearing = wrap_angle(math.atan2(vy - pose[1], vx - pose[0]) - pose[3])
        sector = int(round(bearing / (2.0 * math.pi / self.n))) % self.n
        self.virtual_sector = sector
        allowed = np.asarray(result.candidates, dtype=bool) & (result.h >= self.p.h_min)
        if not np.any(allowed):
            allowed = result.h >= self.p.h_min
        if np.any(allowed):
            self.field_blind = False
            self._apply_virtual(result, allowed)
        else:
            # The point is still valid even if no A3D cell is: drive to it.
            self._blind_aim(result, sector)

    def point_distance(self, pose: np.ndarray) -> float:
        if self.virtual_point is None:
            return float('inf')
        return math.hypot(pose[0] - self.virtual_point[0],
                          pose[1] - self.virtual_point[1])

    def _exit_escape(self, result: A3DResult, dist: float, now: float):
        # Close to the goal and the goal sector is free: stop escaping now and
        # let A3D navigate the last metres (post_escape_frames keeps D2 quiet).
        if dist <= self.p.close_goal_exit_dist and self.goal_sector_free(result):
            self.mode = 'NAVIGATE'
            self.field_blind = False
            self.escape_level = 0
            self.forced_side = 0
            self.vp_dist_scale = 1.0
            self._event('ESCAPE exit (close-goal)')
            self.d1_since = None
            self.d4_since = None
            self.exit_since = None
            self.last_escape_sector = self.virtual_sector
            self.virtual_sector = -1
            self.virtual_point = None
            return True
        # real goal sector +/-1 must be free, sustained t2; or distance record
        free = self.goal_sector_free(result)
        if free:
            if self.exit_since is None:
                self.exit_since = now
        else:
            self.exit_since = None
        new_low = bool(getattr(self, '_new_low', False))
        elapsed = 0.0 if self.escape_start is None else now - self.escape_start
        progress = (self.escape_start_dist is not None
                    and dist < self.escape_start_dist - self.p.min_escape_progress)
        if (self.exit_since is not None and elapsed >= self.p.min_escape_time
                and progress
                and now - self.exit_since >= self.p.exit_time) or new_low:
            self.mode = 'NAVIGATE'
            self.field_blind = False
            self.escape_level = 0
            self.forced_side = 0
            self.vp_dist_scale = 1.0
            why = 'goal-free' if free else 'new-low'
            self._event(f'ESCAPE exit ({why})')
            self.d1_since = None
            self.d4_since = None

            self.exit_since = None
            self.last_escape_sector = self.virtual_sector
            self.virtual_sector = -1
            self.virtual_point = None
            return True
        return False

    # ------------------------------------------------------------------ API
    def update(self, result: A3DResult, pose: np.ndarray, dist: float,
               now: float) -> A3DResult:
        if not self.p.enabled or self.p.selector == 'off':
            self.mode = 'NAVIGATE'
            self.debug = self._make_debug(result, dist)
            return result
        self._now_for_debug = float(now)
        self._last_pose = np.asarray(pose, dtype=float).copy()
        if self.first_update is None:
            self.first_update = now
        self._frame += 1
        _x, _y = float(pose[0]), float(pose[1])
        if self._cp is None:
            self._cp = (_x, _y)
            self._cp_frame = self._frame
        elif math.hypot(_x - self._cp[0], _y - self._cp[1]) >= self.p.progress_radius:
            self._cp = (_x, _y)
            self._cp_frame = self._frame
            self.progress_stalled = False
        elif self._frame - self._cp_frame >= self.p.progress_frames:
            self.progress_stalled = True
        prev_best = self.best_dist
        if dist < self.best_dist:
            self.best_dist = dist
        self._new_low = dist < (prev_best - 0.05)
        if self._new_low or self.last_progress_time is None:
            self.last_progress_time = now
        if dist <= self.p.goal_tolerance:
            self.mode = 'ARRIVED'
            self.field_blind = False
            self.escape_level = 0
            self.debug = self._make_debug(result, dist)
            return result
        if self.mode == 'ABORT':
            result.v_ratio = 0.0
            result.theta = 0.0
            self.debug = self._make_debug(result, dist)
            return result
        if self.mode == 'ESCAPE':
            if self.escape_start is not None and now - self.escape_start > self.p.max_escape_time:
                self.mode = 'ABORT'
                self._event('ABORT escape timeout')
                self.escape_level = 0
                result.v_ratio = 0.0
                result.theta = 0.0
                self.debug = self._make_debug(result, dist)
                return result
            self.real_goal_sector = int(result.i_goal) if self.real_goal_sector < 0 else self.real_goal_sector

            # Nested escape gate: the same kind of detector that started the
            # escape is re-applied inside it.  First trigger escalates the
            # level (new point, flipped side, further out); a second trigger
            # wipes every escape level and starts a brand-new escape.
            if self.p.nested_escape:
                why = self._escape_gate(result)
                if why:
                    if self.escape_level < self.p.max_escape_level:
                        self._escalate(result, now, why)
                    else:
                        self._restart_escape(result, now, why)
                    self.debug = self._make_debug(result, dist)
                    return result

            if self.virtual_point is not None:
                # Point-based escape: drive to the sampled rear-side point,
                # then hand control back to the original goal.  The goal-free
                # exit is intentionally skipped while the point is active.
                if self.point_distance(self._last_pose) <= self.p.vp_arrive:
                    dphi = math.degrees(self.phase_progress(self._last_pose))
                    goal_free = self.goal_sector_free(result)
                    phase_ok = dphi >= self.p.phase_stop_deg
                    if ((phase_ok and goal_free)
                            or self.chain_count >= self.p.chain_max_points):
                        self.mode = 'NAVIGATE'
                        self.virtual_point = None
                        self.virtual_sector = -1
                        self._event(f'chain phase {dphi:.1f} deg (>= '
                                    f'{self.p.phase_stop_deg}) and goal sector '
                                    f'free; resume original goal')
                        self.d1_since = None
                        self.d4_since = None

                        self.exit_since = None
                        self.last_escape_sector = None
                        self.chain_side = 0
                        self.chain_count = 0
                        self.escape_level = 0
                        self.forced_side = 0
                        self.vp_dist_scale = 1.0
                        self.debug = self._make_debug(result, dist)
                        return result
                    # Phase still too close to the trap: keep the chain on the
                    # same side and let the node sample the next point.
                    self.virtual_point = None
                    self.chain_count += 1
                    why = ('goal sector still blocked' if phase_ok
                           else f'phase {dphi:.1f} < {self.p.phase_stop_deg}')
                    self._event(f'chain point reached ({why}); next same-side point')
                    self.debug = self._make_debug(result, dist)
                    return result
                self.apply_point(result)
                self.debug = self._make_debug(result, dist)
                return result
            if self._exit_escape(result, dist, now):
                self.debug = self._make_debug(result, dist)
                return result
            if (self.last_plan_time is not None
                    and now - self.last_plan_time >= self.p.replan_interval):
                allowed = (np.asarray(result.candidates, dtype=bool)
                           & (result.h >= self.p.h_min))
                if not np.any(allowed):
                    allowed = result.h >= self.p.h_min
                if np.any(allowed):
                    new = self._select_for_dist(result, allowed, dist)
                    if new != self.virtual_sector:
                        self._event(f'replan ESCAPE sector {new}')
                    self.virtual_sector = new
                self.last_plan_time = now
            self._apply_virtual(result)
            self.debug = self._make_debug(result, dist)
            return result

        # NAVIGATE
        self.real_goal_sector = int(result.i_goal)
        if self._frame < self.p.detect_grace_frames:
            self.debug = self._make_debug(result, dist)
            return result
        reason = self._detectors(result, pose, dist, now)
        if reason:
            self._enter_escape(result, now, reason, dist)
        self.debug = self._make_debug(result, dist)
        return result

    def _make_debug(self, result: A3DResult, dist: float) -> EscapeDebug:
        return EscapeDebug(
            mode=self.mode, reason=self.reason,
            virtual_sector=int(self.virtual_sector),
            real_goal_sector=int(self.real_goal_sector),
            escape_time=(0.0 if self.escape_start is None else
                         max(0.0, self._now_for_debug - self.escape_start)),
            h_forward=self.debug.h_forward, z=0.0,
            field_blind=bool(self.field_blind),
            events=list(self.events))

    # The node sets this each tick so EscapeDebug can report escape duration
    # without introducing a wall-clock dependency in the core.
    _now_for_debug: float = 0.0

    def tick_debug_time(self, now: float) -> None:
        self._now_for_debug = now
