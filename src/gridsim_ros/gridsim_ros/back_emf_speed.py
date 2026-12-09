"""Back-EMF speed estimation and a bounded speed-to-current PID."""

from __future__ import annotations

import math


class BackEmfSpeedEstimator:
    """Estimate brushed-DC motor speed from measured voltage and current.

    Inputs are volts and amperes. Output is motor and geared-output speed in
    rpm. A low-pass filter is applied to the back-EMF estimate because the
    drive variables are sampled over the host communication link.
    """

    def __init__(
        self,
        *,
        resistance_ohm: float = 2.14,
        inductance_h: float = 0.000278,
        ke_v_per_rad_s: float = 0.02562,
        gear_ratio: float = 421875 / 6859,
        filter_time_constant_s: float = 0.04,
        minimum_emf_v: float = 0.08,
    ) -> None:
        if resistance_ohm <= 0 or inductance_h < 0 or ke_v_per_rad_s <= 0:
            raise ValueError("Motor electrical constants must be positive (inductance may be zero).")
        if gear_ratio <= 0 or filter_time_constant_s < 0 or minimum_emf_v < 0:
            raise ValueError("Gear ratio, filter time constant, and EMF threshold are invalid.")
        self.resistance_ohm = resistance_ohm
        self.inductance_h = inductance_h
        self.ke_v_per_rad_s = ke_v_per_rad_s
        self.gear_ratio = gear_ratio
        self.filter_time_constant_s = filter_time_constant_s
        self.minimum_emf_v = minimum_emf_v
        self._previous_current_a: float | None = None
        self._filtered_emf_v: float | None = None

    def update(self, voltage_v: float, current_a: float, dt_s: float) -> tuple[float, float, float]:
        if not all(math.isfinite(value) for value in (voltage_v, current_a, dt_s)) or dt_s <= 0:
            raise ValueError("Voltage/current must be finite and dt must be positive.")

        current_derivative_a_s = 0.0
        if self._previous_current_a is not None:
            current_derivative_a_s = (current_a - self._previous_current_a) / dt_s
        self._previous_current_a = current_a

        emf_v = voltage_v - self.resistance_ohm * current_a - self.inductance_h * current_derivative_a_s
        if self._filtered_emf_v is None or self.filter_time_constant_s == 0:
            self._filtered_emf_v = emf_v
        else:
            alpha = dt_s / (self.filter_time_constant_s + dt_s)
            self._filtered_emf_v += alpha * (emf_v - self._filtered_emf_v)

        filtered_emf_v = self._filtered_emf_v
        if abs(filtered_emf_v) < self.minimum_emf_v:
            motor_rpm = 0.0
        else:
            motor_rpm = filtered_emf_v / self.ke_v_per_rad_s * (60.0 / (2.0 * math.pi))
        return filtered_emf_v, motor_rpm, motor_rpm / self.gear_ratio


class BoundedSpeedPid:
    """PID with anti-windup, current saturation, and output slew limiting."""

    def __init__(
        self,
        *,
        kp_a_per_rpm: float,
        ki_a_per_rpm_s: float,
        kd_a_s_per_rpm: float,
        max_current_a: float,
        current_slew_a_per_s: float,
    ) -> None:
        if min(kp_a_per_rpm, ki_a_per_rpm_s, kd_a_s_per_rpm) < 0:
            raise ValueError("PID gains must be non-negative.")
        if max_current_a <= 0 or current_slew_a_per_s <= 0:
            raise ValueError("Current limit and current slew rate must be positive.")
        self.kp = kp_a_per_rpm
        self.ki = ki_a_per_rpm_s
        self.kd = kd_a_s_per_rpm
        self.max_current_a = max_current_a
        self.current_slew_a_per_s = current_slew_a_per_s
        self._integral_a = 0.0
        self._previous_measurement_rpm: float | None = None
        self._current_command_a = 0.0

    def reset(self) -> None:
        self._integral_a = 0.0
        self._previous_measurement_rpm = None
        self._current_command_a = 0.0

    def update(self, target_rpm: float, measured_rpm: float, dt_s: float) -> float:
        if not all(math.isfinite(value) for value in (target_rpm, measured_rpm, dt_s)) or dt_s <= 0:
            raise ValueError("PID inputs must be finite and dt must be positive.")

        error_rpm = target_rpm - measured_rpm
        derivative_rpm_s = 0.0
        if self._previous_measurement_rpm is not None:
            derivative_rpm_s = (measured_rpm - self._previous_measurement_rpm) / dt_s
        self._previous_measurement_rpm = measured_rpm

        proportional_a = self.kp * error_rpm
        derivative_a = -self.kd * derivative_rpm_s
        candidate_integral = self._integral_a + self.ki * error_rpm * dt_s
        unconstrained_a = proportional_a + candidate_integral + derivative_a
        saturated_a = max(-self.max_current_a, min(self.max_current_a, unconstrained_a))
        # Only integrate when the output is unsaturated or the error unwinds it.
        if unconstrained_a == saturated_a or (unconstrained_a > saturated_a and error_rpm < 0) or (
            unconstrained_a < saturated_a and error_rpm > 0
        ):
            self._integral_a = candidate_integral

        max_step_a = self.current_slew_a_per_s * dt_s
        delta_a = max(-max_step_a, min(max_step_a, saturated_a - self._current_command_a))
        self._current_command_a = max(
            -self.max_current_a,
            min(self.max_current_a, self._current_command_a + delta_a),
        )
        return self._current_command_a
