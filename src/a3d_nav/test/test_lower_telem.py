"""Encoder telemetry parsing (``T`` -> ``TELEM``).

The exact reply format is fixed by the firmware (``Hiwonder/System/app.c``):

    printf("TELEM l=%+.3f r=%+.3f sl=%+.3f sr=%+.3f lp=%d rp=%d\\r\\n", ...)

with ``l/r`` = measured track rps (left already negated), ``sl/sr`` = the PID
setpoint and ``lp/rp`` = the raw encoder counters.
"""
from a3d_nav.lower_bridge import LowerBridge

parse = LowerBridge._parse_telem


def test_parses_the_firmware_format():
    f = parse('TELEM l=+0.512 r=-0.498 sl=+0.500 sr=-0.500 lp=1234 rp=-567')
    assert f['l'] == 0.512
    assert f['r'] == -0.498
    assert f['sl'] == 0.5
    assert f['sr'] == -0.5
    assert f['lp'] == 1234.0
    assert f['rp'] == -567.0


def test_tolerates_extra_whitespace_and_cr():
    f = parse('TELEM  l=0.000   r=0.000\r')
    assert f['l'] == 0.0 and f['r'] == 0.0


def test_ignores_junk_tokens():
    f = parse('TELEM l=1.000 bad r=2.000 x=y lp=')
    assert f['l'] == 1.0 and f['r'] == 2.0
    assert 'bad' not in f and 'x' not in f and 'lp' not in f


def test_missing_keys_detected():
    assert 'l' not in parse('TELEM sl=+0.500 sr=+0.500')
    assert 'l' in parse('TELEM l=+0.100 r=+0.100')
