import math

import numpy as np

from a3d_nav.a3d_core import A3DParams, evaluate
from a3d_nav.a3d_e_core import A3DEscape, EscapeParams


def flat_disk(radius=6.0, n=1500):
    r = np.linspace(1.1, radius, n)
    th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
    r, th = np.meshgrid(r, th)
    return np.stack([r.ravel() * np.cos(th.ravel()),
                     r.ravel() * np.sin(th.ravel()),
                     np.zeros(r.size)], axis=1)


def make_result(**over):
    p = A3DParams()
    res = evaluate(flat_disk(), p, 0.0)
    res.v_ratio = 0.8
    for k, v in over.items():
        setattr(res, k, v)
    return p, res


def test_d1_enters_escape_and_selects_candidate():
    p, res = make_result()
    res.v_ratio = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='greedy', d1_frames=2))
    esc.update(res, np.zeros(4), 10.0, 0.0)
    esc.update(res, np.zeros(4), 10.0, 0.2)
    assert esc.mode == 'ESCAPE'
    assert esc.virtual_sector >= 0
    assert res.candidates[esc.virtual_sector]


def test_escape_virtual_target_prefers_rear_hemisphere():
    """A3D-E must back out of the concave, not keep pulling toward the wall."""
    p, res = make_result()
    res.v_ratio = 0.0
    res.goal_bearing = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='greedy',
                                    d1_frames=2, w_goal=2.0, w_rear=2.5))
    # Outside the close-goal band: the rear bias must dominate.
    esc.update(res, np.zeros(4), 20.0, 0.0)
    esc.update(res, np.zeros(4), 20.0, 0.2)
    assert esc.mode == 'ESCAPE'
    delta = abs(math.atan2(math.sin(res.angles[esc.virtual_sector]),
                           math.cos(res.angles[esc.virtual_sector])))
    assert delta > math.pi / 2.0


def test_virtual_point_sets_rear_sector():
    p, res = make_result()
    res.v_ratio = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='greedy', d1_frames=2))
    esc.update(res, np.zeros(4), 10.0, 0.0)
    esc.update(res, np.zeros(4), 10.0, 0.2)
    assert esc.mode == 'ESCAPE'
    esc.set_virtual_point((-3.0, 0.0), res, np.zeros(4))   # 180 deg behind
    assert esc.virtual_sector == p.n_sectors // 2


def test_virtual_point_arrival_with_phase_shift_resumes_goal():
    p, res = make_result()
    res.v_ratio = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='greedy',
                                    d1_frames=2, vp_arrive=0.8,
                                    phase_stop_deg=2.0))
    esc.goal = (0.0, 0.0)
    res.h[0:3] = 1.0
    res.h[-2:] = 1.0
    a = np.array([10.0, 0.0, 0.0, 0.0])
    esc.update(res, a, 10.0, 0.0)
    esc.update(res, a, 10.0, 0.2)
    # point B is 5.7 deg around the goal from A -> phase stop reached
    b = np.array([10.0, 1.0, 0.0, 0.0])
    esc.set_virtual_point((10.0, 1.0), res, a)
    esc.update(res, b, 10.0, 0.4)
    assert esc.mode == 'NAVIGATE'
    assert esc.virtual_point is None


def test_progress_gate_fires_without_3m():
    p, res = make_result()
    res.v_ratio = 0.05
    fwd = np.abs(np.array([math.atan2(math.sin(a), math.cos(a))
                           for a in res.angles])) <= math.pi / 2
    res.h[fwd] = 0.0   # D4 also requires the forward free-space collapse
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, selector='greedy',
                                    progress_radius=3.0, progress_frames=3,
                                    d4_frames=2))
    for k in range(5):
        esc.update(res, np.zeros(4), 10.0, 0.1 * k)
    assert esc.mode == 'ESCAPE'


def test_progress_gate_passes_when_moving_3m():
    """A robot that keeps making 3 m of progress must never escape."""
    p, res = make_result()
    res.v_ratio = 0.5
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, selector='greedy',
                                    progress_radius=3.0, progress_frames=3,
                                    d4_frames=2))
    for k in range(6):
        pose = np.array([3.1 * k, 0.0, 0.0, 0.0])
        esc.update(res, pose, 10.0, 0.1 * k)
    assert esc.mode == 'NAVIGATE'


def test_selector_off_is_identity():
    p, res = make_result()
    res.v_ratio = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='off'))
    out = esc.update(res, np.zeros(4), 10.0, 0.0)
    assert out is res
    assert esc.mode == 'NAVIGATE'


def test_sa_virtual_sector_is_a_candidate():
    p, res = make_result()
    res.v_ratio = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='sa', d1_frames=2))
    esc.update(res, np.zeros(4), 10.0, 0.0)
    esc.update(res, np.zeros(4), 10.0, 0.1)
    assert esc.mode == 'ESCAPE'
    assert res.candidates[esc.virtual_sector]


def test_escape_exits_on_new_distance_record():
    p, res = make_result()
    res.v_ratio = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='greedy', d1_frames=2))
    esc.update(res, np.zeros(4), 10.0, 0.0)
    esc.update(res, np.zeros(4), 10.0, 0.1)
    assert esc.mode == 'ESCAPE'
    esc.update(res, np.zeros(4), 9.8, 0.2)
    assert esc.mode == 'NAVIGATE'


def test_escape_timeout_aborts():
    p, res = make_result()
    res.v_ratio = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='greedy', d1_frames=2,
                                    max_escape_time=0.1))
    esc.update(res, np.zeros(4), 10.0, 0.0)
    esc.update(res, np.zeros(4), 10.0, 0.1)
    assert esc.mode == 'ESCAPE'
    esc.update(res, np.zeros(4), 10.0, 0.3)
    assert esc.mode == 'ABORT'
    assert res.v_ratio == 0.0


def test_phase_chain_requires_phase_shift_around_goal():
    p, res = make_result()
    res.v_ratio = 0.0
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0, selector='greedy',
                                    d1_frames=2, phase_stop_deg=2.0,
                                    vp_arrive=0.8))
    esc.goal = (26.0, 0.0)
    res.h[0:3] = 1.0
    res.h[-2:] = 1.0
    pose = np.array([11.0, 0.0, 0.0, 0.0])       # A: phase = pi around G
    esc.update(res, pose, 15.0, 0.0)
    esc.update(res, pose, 15.0, 0.2)
    assert esc.mode == 'ESCAPE'
    assert abs(esc.escape_phase0 - math.pi) < 1e-6
    # point at the same phase (straight back): chain must continue
    esc.set_virtual_point((11.0, 0.0), res, pose)
    esc.update(res, pose, 15.0, 0.4)
    assert esc.mode == 'ESCAPE'
    assert esc.chain_count == 1
    # point 3 deg around G at r=15: phase moved enough -> resume goal
    b = (26.0 + 15.0 * math.cos(math.pi - math.radians(3.0)),
         15.0 * math.sin(math.pi - math.radians(3.0)))
    esc.set_virtual_point(b, res, pose)
    esc.update(res, np.array([b[0], b[1], 0.0, 0.0]), 15.0, 0.6)
    assert esc.mode == 'NAVIGATE'


# ---------------------------------------------------------------- nested escape
def _enter_escape(esc, res, pose, dist=20.0, t=0.0):
    res.v_ratio = 0.0
    esc.update(res, pose, dist, t)
    esc.update(res, pose, dist, t + 0.1)
    assert esc.mode == 'ESCAPE'
    assert esc.escape_level == 1


def test_nested_escape_escalates_when_virtual_point_stalls():
    """The escape-start gate is re-used inside ESCAPE (level 1 -> 2)."""
    p, res = make_result()
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0,
                                    selector='greedy', d1_frames=2,
                                    vp_progress_frames=5, vp_progress_radius=0.5))
    esc.goal = (26.0, 0.0)
    pose = np.array([10.0, 0.0, 0.0, 0.0])
    _enter_escape(esc, res, pose)
    res.v_ratio = 0.8                     # field healthy: only the VP gate can fire
    esc.set_virtual_point((14.0, 0.0), res, pose)     # 4 m ahead, never reached
    for k in range(6):
        esc.update(res, pose, 20.0, 0.2 + 0.1 * k)
    assert esc.escape_level == 2
    assert esc.virtual_point is None      # point dropped -> the node resamples
    assert esc.forced_side != 0           # side flipped
    assert esc.vp_dist_scale > 1.0        # pushed further out


def test_nested_escape_second_trigger_restarts_the_whole_stack():
    """Level 2 failing again wipes every level and starts a new escape."""
    p, res = make_result()
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0,
                                    selector='greedy', d1_frames=2,
                                    vp_progress_frames=4))
    esc.goal = (26.0, 0.0)
    pose = np.array([10.0, 0.0, 0.0, 0.0])
    _enter_escape(esc, res, pose)
    res.v_ratio = 0.8
    for _ in range(2):
        esc.set_virtual_point((14.0, 0.0), res, pose)
        for k in range(5):
            esc.update(res, pose, 20.0, 0.2 + 0.1 * k)
    assert esc.escape_resets == 1
    assert esc.mode == 'ESCAPE'
    assert esc.escape_level == 1          # brand-new escape, level 1
    assert esc.escape_anchor is not None
    assert esc.vp_dist_scale == 1.0


def test_nested_escape_aborts_after_max_restarts():
    p, res = make_result()
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0,
                                    selector='greedy', d1_frames=2,
                                    vp_progress_frames=3, max_escape_resets=0))
    esc.goal = (26.0, 0.0)
    pose = np.array([10.0, 0.0, 0.0, 0.0])
    _enter_escape(esc, res, pose)
    res.v_ratio = 0.8
    for _ in range(2):
        esc.set_virtual_point((14.0, 0.0), res, pose)
        for k in range(4):
            esc.update(res, pose, 20.0, 0.2 + 0.1 * k)
        if esc.mode == 'ABORT':
            break
    assert esc.mode == 'ABORT'
    assert esc.escape_resets >= 1


def test_escape_gate_stays_quiet_while_approaching_the_point():
    p, res = make_result()
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0,
                                    selector='greedy', d1_frames=2,
                                    vp_progress_frames=4, vp_progress_radius=0.5))
    esc.goal = (26.0, 0.0)
    pose = np.array([10.0, 0.0, 0.0, 0.0])
    _enter_escape(esc, res, pose)
    res.v_ratio = 0.8
    esc.set_virtual_point((20.0, 0.0), res, pose)     # 10 m away
    for k in range(10):
        pose = np.array([10.0 + 0.7 * k, 0.0, 0.0, 0.0])   # closing 0.7 m / frame
        esc.update(res, pose, 20.0, 0.2 + 0.1 * k)
    assert esc.escape_level == 1
    assert esc.virtual_point is not None


def test_note_scan_rebases_the_escape_clocks():
    p, res = make_result()
    esc = A3DEscape(p, EscapeParams(detect_grace_frames=0, detect_grace=0.0,
                                    selector='greedy', d1_frames=2))
    esc.goal = (26.0, 0.0)
    pose = np.array([10.0, 0.0, 0.0, 0.0])
    _enter_escape(esc, res, pose)
    esc.set_virtual_point((14.0, 0.0), res, pose)
    res.v_ratio = 0.8
    esc.update(res, pose, 20.0, 1.0)
    start = esc.escape_start
    esc.note_scan(10.0)
    assert abs(esc.escape_start - (start + 10.0)) < 1e-9
    assert esc.vp_best_dist == float('inf')
    assert esc.d1_count == 0
    assert esc.progress_stalled is False


def test_blind_escape_when_no_field_candidate():
    """All 144 cells blocked: the full A3D-E stack must still start and move."""
    p, res = make_result()
    res.h[:] = 0.0
    res.ti[:] = 0.0
    res.candidates[:] = False
    res.v_ratio = 0.0
    res.n_valid_cells = 0
    esc = A3DEscape(p, EscapeParams(
        detect_grace_frames=0, detect_grace=0.0, selector='greedy',
        d1_frames=2, escape_min_v_ratio=0.25))
    esc.goal = (20.0, 0.0)
    esc.update(res, np.zeros(4), 15.0, 0.0)
    esc.update(res, np.zeros(4), 15.0, 0.2)
    assert esc.mode == 'ESCAPE'
    assert esc.field_blind
    assert esc.virtual_sector >= 0
    assert res.v_ratio >= 0.25          # speed floor, not h_i=0
    # rear sector is preferred (the way back out)
    delta = abs(math.atan2(math.sin(res.angles[esc.virtual_sector]),
                           math.cos(res.angles[esc.virtual_sector])))
    assert delta > math.pi / 2.0

    # a M2-sampled rear point still aims the blind escape
    esc.set_virtual_point((-3.0, 0.0), res, np.zeros(4))
    assert res.v_ratio >= 0.25
    assert abs(abs(math.atan2(math.sin(res.theta), math.cos(res.theta)))
               - math.pi) < 0.3


def test_close_goal_escape_prefers_goal_side():
    """Inside 15 m the rear bias is weakened; do not run away from the goal."""
    p, res = make_result()
    res.v_ratio = 0.0
    res.goal_bearing = 0.0
    esc = A3DEscape(p, EscapeParams(
        detect_grace_frames=0, detect_grace=0.0, selector='greedy',
        d1_frames=2))
    esc.update(res, np.zeros(4), 10.0, 0.0)
    esc.update(res, np.zeros(4), 10.0, 0.2)
    assert esc.mode == 'ESCAPE'
    delta = abs(math.atan2(math.sin(res.angles[esc.virtual_sector]),
                           math.cos(res.angles[esc.virtual_sector])))
    assert delta < math.pi / 2.0
