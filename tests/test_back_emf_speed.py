import math

from gridsim_ros.back_emf_speed import BackEmfSpeedEstimator, BoundedSpeedPid


def test_back_emf_estimator_converts_motor_speed_to_gearbox_output_speed():
    estimator = BackEmfSpeedEstimator(filter_time_constant_s=0.0, minimum_emf_v=0.0)
    # 1000 rpm at the motor, plus the 2.14 V resistive drop at 1 A.
    motor_rad_s = 1000.0 * 2.0 * math.pi / 60.0
    emf_v = 0.02562 * motor_rad_s
    measured_emf, motor_rpm, output_rpm = estimator.update(emf_v + 2.14, 1.0, 0.02)

    assert math.isclose(measured_emf, emf_v, abs_tol=1e-9)
    assert math.isclose(motor_rpm, 1000.0, rel_tol=1e-9)
    assert math.isclose(output_rpm, 1000.0 / (421875 / 6859), rel_tol=1e-9)


def test_pid_is_current_limited_and_slew_limited():
    pid = BoundedSpeedPid(
        kp_a_per_rpm=1.0,
        ki_a_per_rpm_s=0.0,
        kd_a_s_per_rpm=0.0,
        max_current_a=0.1,
        current_slew_a_per_s=0.2,
    )

    assert math.isclose(pid.update(10.0, 0.0, 0.02), 0.004)
    for _ in range(100):
        current = pid.update(10.0, 0.0, 0.02)
    assert math.isclose(current, 0.1)
    assert abs(pid.update(-10.0, 0.0, 0.02) - 0.096) < 1e-12
