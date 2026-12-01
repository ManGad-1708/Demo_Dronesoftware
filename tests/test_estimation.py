from dataclasses import dataclass

import numpy as np

from sar_autonomy.estimation import HandoverEstimator


@dataclass
class Odom:
    t: float
    p: np.ndarray


@dataclass
class Fix:
    t: float
    p: np.ndarray
    sats: int
    hdop: float
    valid: bool


def test_walk_through_doorway_no_jump_and_bounded_error():
    """Fly 40 m east: outdoors 0-15 m, indoors 15-30 m (no GNSS), outdoors again."""
    rng = np.random.default_rng(0)
    est = HandoverEstimator()
    dt, v = 0.05, 1.0
    drift = np.zeros(3)
    prev, max_step, errs_in, errs_out = None, 0.0, [], []
    anchor_step = None
    for k in range(int(40 / v / dt)):
        t = k * dt
        truth = np.array([v * t, 0.0, 1.5])
        drift += np.array([0.02, 0.015, 0.0]) * v * dt          # 2.5 % odometry drift
        st = est.update_odom(Odom(t, truth + drift + np.array([5.0, -3.0, 0.0])))   # odom frame offset
        indoors = 15.0 <= truth[0] <= 30.0
        if k % 4 == 0:
            p = np.full(3, np.nan) if indoors else truth + 0.5 * rng.standard_normal(3)
            est.update_gnss(Fix(t, p, 3 if indoors else 14, 25.0 if indoors else 0.8, not indoors))
        if prev is not None:
            step = float(np.linalg.norm(st.p - prev))
            if anchor_step is None:
                anchor_step = step                # the one-off anchoring to GNSS at start-up
            else:
                max_step = max(max_step, step)
        prev = st.p
        err = float(np.linalg.norm(st.p[:2] - truth[:2]))
        (errs_in if indoors else errs_out).append(err)
        if 15.3 <= truth[0] <= 30.0:              # after the first fix indoors has arrived
            assert not st.gnss_used
    # never jumps: at most the flown step plus the slew-limited slide (0.3 m/s x 0.2 s)
    assert max_step < v * dt + 0.3 * 0.2 + 1e-6
    assert np.mean(errs_out[-40:]) < 1.0      # re-anchored after coming back out
    assert max(errs_in) < 1.5                 # indoors: only odometry drift accumulates
