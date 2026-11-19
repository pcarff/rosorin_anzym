import math

from peripherals.imu_bias_relay import BiasEstimator
from peripherals.scan_normalizer import normalize_ranges


def test_variable_point_counts_give_fixed_output():
    for n in (501, 502, 503, 504, 505):
        inc = 2 * math.pi / n
        out, _ = normalize_ranges([1.0] * n, 0.0, inc, 0.02, 25.0, 0.0, 500)
        assert len(out) == 500
        assert all(math.isfinite(r) for r in out)


def test_point_lands_in_bin_for_its_angle():
    n = 503
    inc = 2 * math.pi / n
    ranges = [math.inf] * n
    idx = 126  # ~90 degrees
    ranges[idx] = 0.75
    out, _ = normalize_ranges(ranges, 0.0, inc, 0.02, 25.0, 0.0, 500)
    k = out.index(0.75)
    assert abs(k * 2 * math.pi / 500 - idx * inc) <= 2 * math.pi / 500


def test_nearest_return_wins_and_invalid_dropped():
    out, _ = normalize_ranges([2.0, 1.0, 0.0, float('nan')], 0.0, 1e-4, 0.02, 25.0, 0.0, 500)
    assert out[0] == 1.0
    assert sum(1 for r in out if math.isfinite(r)) == 1


def test_bias_learned_only_when_still():
    est = BiasEstimator(window=10, still_std=0.01)
    for _ in range(10):
        est.add((0.15, 0.0, 0.003), stationary=False)
    assert not est.initialised
    for _ in range(10):
        est.add((0.15, 0.0, 0.003), stationary=True)
    assert est.initialised
    assert abs(est.correct((0.15, 0.0, 0.003))[2]) < 1e-9


def test_bias_not_learned_from_motion_noise():
    est = BiasEstimator(window=10, still_std=0.01)
    for i in range(10):
        est.add((0.0, 0.0, 0.5 if i % 2 else -0.5), stationary=True)
    assert not est.initialised
