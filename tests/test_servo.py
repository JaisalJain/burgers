"""M1 gate: the servo step test still passes with the collision model and mass allowance."""
from burgers.servo_check import step_response


def test_step_response() -> None:
    for r in step_response():
        print(r)
        assert r.overshoot_pct <= 2.0, r
        assert r.peak_speed < r.noload_speed, r
        assert abs(r.final_err_deg) < 0.1, r
