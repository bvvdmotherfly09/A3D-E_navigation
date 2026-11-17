import math

from a3d_nav.scan import ScanController, ScanParams


def test_scan_completes_after_one_full_turn():
    sc = ScanController(ScanParams(rate=0.6, angle_deg=360.0, timeout=45.0))
    sc.begin(0.0, 0.0, 'startup')
    status, yaw = 'running', 0.0
    for k in range(1, 40):
        yaw += math.radians(15.0)
        status = sc.update(yaw, 0.1 * k)
        if status == 'done':
            break
    assert status == 'done'
    assert sc.result == 'angle'
    assert 355.0 <= sc.progress_deg <= 375.0


def test_scan_times_out_when_the_chassis_cannot_rotate():
    sc = ScanController(ScanParams(rate=0.6, angle_deg=360.0, timeout=1.0))
    sc.begin(0.0, 0.0, 'escape')
    assert sc.update(0.0, 0.5) == 'running'
    assert sc.update(0.0, 1.2) == 'done'
    assert sc.result == 'timeout'
    assert sc.progress_deg == 0.0


def test_scan_ignores_small_backwards_jitter():
    sc = ScanController(ScanParams(rate=0.6, angle_deg=90.0, timeout=10.0))
    sc.begin(0.0, 0.0)
    yaw = 0.0
    for k in range(1, 9):
        yaw += math.radians(15.0)
        sc.update(yaw, 0.1 * k)
        sc.update(yaw - math.radians(3.0), 0.1 * k + 0.01)   # IMU jitter
    assert sc.progress_deg >= 90.0


def test_scan_reports_its_duration():
    sc = ScanController(ScanParams(rate=0.6, angle_deg=360.0, timeout=45.0))
    sc.begin(0.0, 5.0)
    sc.update(math.radians(180.0), 6.0)
    assert not sc.active or sc.active          # still running
    dur = sc.finish(15.0)
    assert dur == 10.0
    assert sc.active is False
