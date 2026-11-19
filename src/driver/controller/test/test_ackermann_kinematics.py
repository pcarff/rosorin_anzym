import math

from controller.ackermann import AckermannChassis, steering_for

L = 0.17706
MAX = math.radians(45)


def test_round_trip_steering_angle():
    for v in (0.1, 0.5, -0.3):
        for delta in (-0.6, -0.2, 0.3, 0.7):
            w = v * math.tan(delta) / L
            steer, achieved = steering_for(v, w, L, MAX)
            assert math.isclose(steer, delta, abs_tol=1e-9)
            assert math.isclose(achieved, w, rel_tol=1e-9)


def test_stopped_robot_does_not_turn_but_steering_prepositions():
    w = 0.3 * math.tan(0.4) / L  # what the joystick sends at standstill for 0.4 rad
    steer, achieved = steering_for(0.0, w, L, MAX)
    assert math.isclose(steer, 0.4) and achieved == 0.0
    assert steering_for(0.0, 1.0, L, MAX, standstill_ref_speed=0.0) == (0.0, 0.0)
    assert steering_for(0.0, 0.0, L, MAX) == (0.0, 0.0)


def test_steering_clamped_and_yaw_rate_matches_clamp():
    steer, achieved = steering_for(0.2, 10.0, L, MAX)
    assert math.isclose(steer, MAX)
    assert math.isclose(achieved, 0.2 * math.tan(MAX) / L)


def test_rear_wheels_never_counter_rotate_when_driving_forward():
    chassis = AckermannChassis()
    for v in (0.02, 0.05, 0.1):
        _, motors, _ = chassis.set_velocity(v, 50.0)  # far beyond full lock
        left = motors.data[1].rps
        right = -motors.data[3].rps  # motor 4 is mounted mirrored
        assert left > 0 and right > 0


def test_stopped_steers_servo_with_zero_motors():
    chassis = AckermannChassis()
    servo, motors, yaw = chassis.set_velocity(0.0, 0.5)
    assert servo < 1500 and yaw == 0.0  # left steer = PWM below centre
    assert all(m.rps == 0.0 for m in motors.data)


def test_zero_command_centres_servo():
    servo, motors, yaw = AckermannChassis().set_velocity(0.0, 0.0)
    assert servo == 1500 and yaw == 0.0
    assert all(m.rps == 0.0 for m in motors.data)
