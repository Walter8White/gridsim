"""ROS 2 bridge to a Technosoft drive through TML_LIB."""

from __future__ import annotations

import ctypes
import ctypes.util
import math
from pathlib import Path
import time
from typing import Any

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from std_msgs.msg import Float64, Int32
from std_srvs.srv import SetBool, Trigger

from gridsim_ros.back_emf_speed import BackEmfSpeedEstimator, BoundedSpeedPid


CHANNEL_SOCKET_CAN = 11
CHANNEL_RS232 = 0
PROTOCOL_TMLCAN = 0x00
UPDATE_IMMEDIATE = 1
FROM_REFERENCE = 1
REFERENCE_TORQUE = 2


class TMLLibrary:
    """Small typed wrapper around the vendor's C API."""

    def __init__(self, library_path: str) -> None:
        try:
            # This vendor build leaves zlib symbols unresolved until load time.
            zlib_path = ctypes.util.find_library("z") or "libz.so.1"
            self._zlib = ctypes.CDLL(zlib_path, mode=ctypes.RTLD_GLOBAL)
            self._lib = ctypes.CDLL(library_path)
        except OSError as exc:
            raise RuntimeError(f"Cannot load TML_LIB '{library_path}': {exc}") from exc

        self._bind("TS_OpenChannel", ctypes.c_int, ctypes.c_char_p, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint32)
        self._bind("TS_CloseChannel", None, ctypes.c_int)
        self._bind("TS_LoadSetup", ctypes.c_int, ctypes.c_char_p)
        self._bind("TS_SetupAxis", ctypes.c_int, ctypes.c_uint8, ctypes.c_int)
        self._bind("TS_SelectAxis", ctypes.c_int, ctypes.c_uint8)
        self._bind("TS_DriveInitialisation", ctypes.c_int)
        self._bind("TS_Power", ctypes.c_int, ctypes.c_int)
        self._bind("TS_ResetFault", ctypes.c_int)
        self._bind(
            "TS_MoveAbsolute",
            ctypes.c_int,
            ctypes.c_int32,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_int16,
            ctypes.c_int16,
        )
        self._bind("TS_Stop", ctypes.c_int)
        self._bind("TS_DownloadSwFile", ctypes.c_int, ctypes.c_char_p)
        self._bind("TS_GetLastErrorText", ctypes.c_char_p)
        self._bind("TS_GetIntVariable", ctypes.c_int, ctypes.c_char_p, ctypes.POINTER(ctypes.c_int16))
        self._bind("TS_SetIntVariable", ctypes.c_int, ctypes.c_char_p, ctypes.c_int16)
        self._bind(
            "TS_SetOnlineMoveExternal",
            ctypes.c_int,
            ctypes.c_int16,
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_int16,
        )
        self._bind("TS_GetCurrentScalingFactor", ctypes.c_int, ctypes.POINTER(ctypes.c_double))

    def _bind(self, name: str, result: Any, *arguments: Any) -> None:
        try:
            function = getattr(self._lib, name)
        except AttributeError as exc:
            raise RuntimeError(f"TML_LIB is missing required function {name}") from exc
        function.restype = result
        function.argtypes = list(arguments)

    def error_text(self) -> str:
        error = self._lib.TS_GetLastErrorText()
        return error.decode(errors="replace") if error else "unknown TML_LIB error"

    def require_ok(self, name: str, result: int) -> None:
        if not result:
            raise RuntimeError(f"{name} failed: {self.error_text()}")

    def get_int_variable(self, name: str) -> int:
        value = ctypes.c_int16()
        self.require_ok("TS_GetIntVariable(" + name + ")", self._lib.TS_GetIntVariable(name.encode(), ctypes.byref(value)))
        return int(value.value)

    def set_int_variable(self, name: str, value: int) -> None:
        if not -32768 <= value <= 32767:
            raise ValueError(f"{name}={value} does not fit a TML INT variable.")
        self.require_ok("TS_SetIntVariable(" + name + ")", self._lib.TS_SetIntVariable(name.encode(), value))

    def current_iu_per_amp(self) -> float:
        factor = ctypes.c_double()
        self.require_ok("TS_GetCurrentScalingFactor", self._lib.TS_GetCurrentScalingFactor(ctypes.byref(factor)))
        return factor.value


class TMLControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("tml_controller_node")
        package_config = Path(get_package_share_directory("gridsim_ros")) / "config" / "tml"
        self.declare_parameter("library_path", "libTML_lib.so")
        self.declare_parameter("setup_file", str(package_config / "without_sensor.t.zip"))
        self.declare_parameter("software_file", str(package_config / "without_sensor.sw"))
        self.declare_parameter("transport", "serial")
        self.declare_parameter("communication_device", "/dev/serial/by-id/usb-Infineon_IFX_CDC-if00")
        self.declare_parameter("serial_baudrate", 115200)
        self.declare_parameter("can_interface", "can0")
        self.declare_parameter("can_bitrate", 500000)
        self.declare_parameter("host_id", 0)
        self.declare_parameter("axis_id", 127)
        self.declare_parameter("speed_iu_per_second", 0.0)
        self.declare_parameter("acceleration_iu_per_second_squared", 0.0)
        self.declare_parameter("control_period_s", 0.05)
        self.declare_parameter("motor_resistance_ohm", 2.14)
        self.declare_parameter("motor_inductance_h", 0.000278)
        self.declare_parameter("motor_ke_v_per_rad_s", 0.02562)
        self.declare_parameter("gear_ratio", 421875.0 / 6859.0)
        # For brushed DC, voltage command IU maps to Vdc * IU / 32767.
        # Require the measured drive bus voltage before enabling motion.
        self.declare_parameter("drive_supply_voltage_v", 0.0)
        self.declare_parameter("speed_pid_kp_a_per_rpm", 0.02)
        self.declare_parameter("speed_pid_ki_a_per_rpm_s", 0.001)
        self.declare_parameter("speed_pid_kd_a_s_per_rpm", 0.00002)
        self.declare_parameter("max_current_a", 0.1)
        self.declare_parameter("current_slew_a_per_s", 0.2)
        self.declare_parameter("max_target_speed_rpm", 5.0)
        self.declare_parameter("allow_comm_error_test", False)

        self._axis_id = int(self.get_parameter("axis_id").value)
        if not 1 <= self._axis_id <= 255:
            raise RuntimeError("Set parameter axis_id to the drive's configured Axis ID (1-255).")

        setup_file = Path(str(self.get_parameter("setup_file").value)).expanduser().resolve()
        software_file = Path(str(self.get_parameter("software_file").value)).expanduser().resolve()
        if not setup_file.is_file():
            raise RuntimeError(f"TML setup archive not found: {setup_file}")
        if not software_file.is_file():
            raise RuntimeError(f"TML software file not found: {software_file}")
        self._software_file = software_file
        self._speed = float(self.get_parameter("speed_iu_per_second").value)
        self._acceleration = float(self.get_parameter("acceleration_iu_per_second_squared").value)

        control_period_s = float(self.get_parameter("control_period_s").value)
        max_current_a = float(self.get_parameter("max_current_a").value)
        if control_period_s < 0.01:
            raise RuntimeError("control_period_s must be at least 0.01 s for USB/TML online control.")
        if not 0 < max_current_a <= 1.08:
            raise RuntimeError("max_current_a must be positive and no higher than the motor's 1.08 A continuous rating.")
        self._control_period_s = control_period_s
        self._drive_supply_voltage_v = float(self.get_parameter("drive_supply_voltage_v").value)
        self._voltage_scale = self._drive_supply_voltage_v / 32767.0
        if not math.isfinite(self._drive_supply_voltage_v) or self._drive_supply_voltage_v < 0:
            raise RuntimeError("drive_supply_voltage_v must be zero (unverified) or positive.")
        self._max_target_speed_rpm = float(self.get_parameter("max_target_speed_rpm").value)
        self._allow_comm_error_test = bool(self.get_parameter("allow_comm_error_test").value)
        if self._max_target_speed_rpm <= 0:
            raise RuntimeError("max_target_speed_rpm must be positive.")
        self._estimator = BackEmfSpeedEstimator(
            resistance_ohm=float(self.get_parameter("motor_resistance_ohm").value),
            inductance_h=float(self.get_parameter("motor_inductance_h").value),
            ke_v_per_rad_s=float(self.get_parameter("motor_ke_v_per_rad_s").value),
            gear_ratio=float(self.get_parameter("gear_ratio").value),
        )
        self._pid = BoundedSpeedPid(
            kp_a_per_rpm=float(self.get_parameter("speed_pid_kp_a_per_rpm").value),
            ki_a_per_rpm_s=float(self.get_parameter("speed_pid_ki_a_per_rpm_s").value),
            kd_a_s_per_rpm=float(self.get_parameter("speed_pid_kd_a_s_per_rpm").value),
            max_current_a=max_current_a,
            current_slew_a_per_s=float(self.get_parameter("current_slew_a_per_s").value),
        )

        self._tml = TMLLibrary(str(self.get_parameter("library_path").value))
        transport = str(self.get_parameter("transport").value).lower()
        device = str(self.get_parameter("communication_device").value)
        bitrate = int(self.get_parameter("serial_baudrate").value)
        host_id = int(self.get_parameter("host_id").value)
        if host_id == 0:
            # With a direct USB/serial link the attached drive is also the host.
            host_id = self._axis_id
        if not 1 <= host_id <= 255:
            raise RuntimeError("host_id must be between 1 and 255.")
        if transport == "serial":
            channel_type = CHANNEL_RS232
        elif transport == "socketcan":
            channel_type = CHANNEL_SOCKET_CAN
            device = str(self.get_parameter("can_interface").value)
            bitrate = int(self.get_parameter("can_bitrate").value)
        else:
            raise RuntimeError("transport must be 'serial' or 'socketcan'.")

        channel = self._tml._lib.TS_OpenChannel(
            device.encode(), channel_type | PROTOCOL_TMLCAN, host_id, bitrate
        )
        if channel < 0:
            raise RuntimeError(f"TS_OpenChannel failed for {transport} device {device}: {self._tml.error_text()}")
        self._channel = channel

        try:
            setup_index = self._tml._lib.TS_LoadSetup(str(setup_file).encode())
            if setup_index < 0:
                raise RuntimeError(f"TS_LoadSetup failed: {self._tml.error_text()}")
            self._tml.require_ok("TS_SetupAxis", self._tml._lib.TS_SetupAxis(self._axis_id, setup_index))
            self._tml.require_ok("TS_SelectAxis", self._tml._lib.TS_SelectAxis(self._axis_id))
            self._tml.require_ok("TS_DriveInitialisation", self._tml._lib.TS_DriveInitialisation())
        except Exception:
            self._tml._lib.TS_CloseChannel(self._channel)
            raise

        self._powered = False
        self._speed_control_active = False
        self._consecutive_telemetry_failures = 0
        self._target_speed_rpm = 0.0
        self._current_iu_per_a = self._tml.current_iu_per_amp()
        if not math.isfinite(self._current_iu_per_a) or self._current_iu_per_a <= 0:
            self._tml._lib.TS_CloseChannel(self._channel)
            raise RuntimeError(f"Invalid TML current scaling factor: {self._current_iu_per_a}")
        self._last_control_time = time.monotonic()
        self._next_telemetry_warning = 0.0
        self.create_subscription(Int32, "~/move_absolute_iu", self._move_absolute, 10)
        self.create_subscription(Float64, "~/speed_target_rpm", self._set_speed_target, 10)
        self.create_service(SetBool, "~/power", self._set_power)
        self.create_service(SetBool, "~/speed_control", self._set_speed_control)
        self.create_service(Trigger, "~/reset_fault", self._reset_fault)
        self.create_service(Trigger, "~/stop", self._stop)
        self.create_service(Trigger, "~/download_software", self._download_software)
        self._speed_pub = self.create_publisher(Float64, "~/estimated_speed_rpm", 10)
        self._motor_speed_pub = self.create_publisher(Float64, "~/estimated_motor_speed_rpm", 10)
        self._emf_pub = self.create_publisher(Float64, "~/estimated_back_emf_v", 10)
        self._current_pub = self.create_publisher(Float64, "~/motor_current_a", 10)
        self._voltage_pub = self.create_publisher(Float64, "~/motor_voltage_v", 10)
        self._voltage_raw_pub = self.create_publisher(Float64, "~/voltage_reference_raw", 10)
        self._command_pub = self.create_publisher(Float64, "~/current_command_a", 10)
        self.create_timer(self._control_period_s, self._control_tick)
        self.get_logger().info(
            f"TML_LIB connected via {transport} device {device}; host {host_id}, axis {self._axis_id}. "
            f"Current scaling is {self._current_iu_per_a:.3f} TML IU/A. Motor power remains disabled. "
            f"Back-EMF speed control is capped at {max_current_a:.3f} A and "
            f"{self._max_target_speed_rpm:.1f} output rpm; "
            f"drive supply is {self._drive_supply_voltage_v:g} V; use ~/speed_control to enable it."
        )

    def _move_absolute(self, message: Int32) -> None:
        if not self._powered:
            self.get_logger().warning("Ignoring target: enable motor power with ~/power first.")
            return
        try:
            self._tml.require_ok(
                "TS_MoveAbsolute",
                self._tml._lib.TS_MoveAbsolute(
                    message.data,
                    self._speed,
                    self._acceleration,
                    UPDATE_IMMEDIATE,
                    FROM_REFERENCE,
                ),
            )
        except RuntimeError as exc:
            self.get_logger().error(str(exc))

    def _set_power(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        if not request.data and self._speed_control_active:
            self._disable_speed_control()
        try:
            self._tml.require_ok("TS_Power", self._tml._lib.TS_Power(int(request.data)))
            self._powered = bool(request.data)
            response.success = True
            response.message = "Motor power enabled." if self._powered else "Motor power disabled."
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _set_speed_target(self, message: Float64) -> None:
        target = float(message.data)
        if not math.isfinite(target) or abs(target) > self._max_target_speed_rpm:
            self.get_logger().warning(
                f"Ignoring speed target {target}: allowed range is +/-{self._max_target_speed_rpm} rpm."
            )
            return
        self._target_speed_rpm = target

    def _set_speed_control(self, request: SetBool.Request, response: SetBool.Response) -> SetBool.Response:
        try:
            if request.data:
                if self._speed_control_active:
                    response.success = True
                    response.message = "Back-EMF speed control is already active."
                    return response
                if self._voltage_scale <= 0:
                    raise RuntimeError(
                        "Drive supply voltage is unverified; set drive_supply_voltage_v to the measured "
                        "bus voltage before enabling motor power."
                    )
                status_high = self._tml.get_int_variable("SRH") & 0xFFFF
                error_register = self._tml.get_int_variable("MER") & 0xFFFF
                comm_error_bits = error_register & 0x0011  # MER.4 serial and MER.0 CAN bus
                other_error_bits = error_register & ~0x0011
                if status_high & 0x8000 or other_error_bits or (comm_error_bits and not self._allow_comm_error_test):
                    raise RuntimeError(
                        f"Drive reports an active fault (SRH=0x{status_high:04X}, "
                        f"MER=0x{error_register:04X}); clear/check it in ESM2 before enabling power."
                    )
                if comm_error_bits:
                    self.get_logger().warning(
                        f"Proceeding with explicitly enabled low-current test despite latched communication "
                        f"errors MER=0x{comm_error_bits:04X}; current remains limited to "
                        f"+/-{self._pid.max_current_a:.3f} A."
                    )
                if abs(self._target_speed_rpm) < 0.05:
                    raise RuntimeError("Set a non-zero speed target first; zero-speed back-EMF is not observable.")
                self._pid.reset()
                self._tml.set_int_variable("EREFT", 0)
                self._tml.require_ok(
                    "TS_SetOnlineMoveExternal(torque)",
                    self._tml._lib.TS_SetOnlineMoveExternal(
                        REFERENCE_TORQUE, 0.0, 0.0, UPDATE_IMMEDIATE
                    ),
                )
                self._tml.require_ok("TS_Power", self._tml._lib.TS_Power(1))
                self._powered = True
                self._speed_control_active = True
                self._last_control_time = time.monotonic()
                response.message = (
                    f"Back-EMF speed PID enabled at {self._target_speed_rpm:.2f} output rpm; "
                    f"current limited to +/-{self._pid.max_current_a:.3f} A."
                )
            else:
                self._disable_speed_control()
                response.message = "Back-EMF speed PID stopped and motor power disabled."
            response.success = True
        except (RuntimeError, ValueError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _reset_fault(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._powered or self._speed_control_active:
            response.success = False
            response.message = "Disable motor power before resetting a drive fault."
            return response
        try:
            self._tml.require_ok("TS_ResetFault", self._tml._lib.TS_ResetFault())
            status_high = self._tml.get_int_variable("SRH") & 0xFFFF
            error_register = self._tml.get_int_variable("MER") & 0xFFFF
            response.success = not (status_high & 0x8000 or error_register)
            response.message = (
                f"Fault reset requested; SRH=0x{status_high:04X}, MER=0x{error_register:04X}. "
                + ("Drive is clear." if response.success else "Faults remain; motor power was not enabled.")
            )
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _disable_speed_control(self) -> None:
        if self._speed_control_active:
            try:
                self._tml.set_int_variable("EREFT", 0)
                self._tml._lib.TS_Stop()
                self._tml.require_ok("TS_Power", self._tml._lib.TS_Power(0))
            finally:
                self._powered = False
                self._speed_control_active = False
                self._pid.reset()

    def _control_tick(self) -> None:
        now = time.monotonic()
        dt_s = max(1e-4, now - self._last_control_time)
        try:
            voltage_raw = self._read_int_variable_with_retry("Voltage_Reference")
            current_raw = self._read_int_variable_with_retry("Motor_Current")
        except RuntimeError as exc:
            self._consecutive_telemetry_failures += 1
            if not self._speed_control_active:
                self._last_control_time = now
            if self._speed_control_active and self._consecutive_telemetry_failures >= 5:
                self.get_logger().error(
                    "TML telemetry failed five consecutive samples; disabling motor power: " + str(exc)
                )
                try:
                    self._disable_speed_control()
                except RuntimeError as stop_exc:
                    self.get_logger().error(f"Failed to disable motor after telemetry loss: {stop_exc}")
            elif now >= self._next_telemetry_warning:
                self._next_telemetry_warning = now + 5.0
                self.get_logger().warning(
                    f"TML telemetry sample missed ({self._consecutive_telemetry_failures} consecutive): {exc}"
                )
            return

        self._consecutive_telemetry_failures = 0
        self._last_control_time = now
        try:
            current_a = current_raw / self._current_iu_per_a
            self._publish_float(self._voltage_raw_pub, voltage_raw)
            self._publish_float(self._current_pub, current_a)
            if self._voltage_scale > 0:
                voltage_v = voltage_raw * self._voltage_scale
                emf_v, motor_rpm, output_rpm = self._estimator.update(voltage_v, current_a, dt_s)
                self._publish_float(self._voltage_pub, voltage_v)
                self._publish_float(self._emf_pub, emf_v)
                self._publish_float(self._motor_speed_pub, motor_rpm)
                self._publish_float(self._speed_pub, output_rpm)

            if self._speed_control_active:
                if abs(motor_rpm) > 11000.0:
                    raise RuntimeError(f"Estimated motor speed {motor_rpm:.0f} rpm exceeds motor limit.")
                current_command_a = self._pid.update(self._target_speed_rpm, output_rpm, dt_s)
                current_iu = round(current_command_a * self._current_iu_per_a)
                self._tml.set_int_variable("EREFT", current_iu)
                self._publish_float(self._command_pub, current_command_a)
        except (RuntimeError, ValueError) as exc:
            if self._speed_control_active:
                self.get_logger().error(f"Speed control fault; disabling motor: {exc}")
                try:
                    self._disable_speed_control()
                except RuntimeError as stop_exc:
                    self.get_logger().error(f"Failed to disable motor after control fault: {stop_exc}")
            else:
                if now >= self._next_telemetry_warning:
                    self._next_telemetry_warning = now + 5.0
                    self.get_logger().warning(f"Could not read TML motor telemetry: {exc}")

    def _read_int_variable_with_retry(self, name: str) -> int:
        last_error = None
        for attempt in range(3):
            try:
                return self._tml.get_int_variable(name)
            except RuntimeError as exc:
                last_error = exc
                if "Resource temporarily unavailable" not in str(exc) or attempt == 2:
                    raise
                time.sleep(0.01 * (attempt + 1))
        raise RuntimeError(f"Could not read {name}: {last_error}")

    @staticmethod
    def _publish_float(publisher: Any, value: float) -> None:
        message = Float64()
        message.data = float(value)
        publisher.publish(message)

    def _stop(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        try:
            if self._speed_control_active:
                self._disable_speed_control()
            self._tml.require_ok("TS_Stop", self._tml._lib.TS_Stop())
            response.success = True
            response.message = "Stop command sent."
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _download_software(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self._powered:
            response.success = False
            response.message = "Disable motor power before downloading the software file."
            return response
        try:
            self._tml.require_ok(
                "TS_DownloadSwFile",
                self._tml._lib.TS_DownloadSwFile(str(self._software_file).encode()),
            )
            response.success = True
            response.message = "Software file downloaded to drive non-volatile memory; reset or power-cycle the drive to activate its setup table."
        except RuntimeError as exc:
            response.success = False
            response.message = str(exc)
        return response

    def destroy_node(self) -> bool:
        if hasattr(self, "_tml") and hasattr(self, "_channel"):
            try:
                if getattr(self, "_speed_control_active", False):
                    self._disable_speed_control()
                if getattr(self, "_powered", False):
                    self._tml._lib.TS_Stop()
                    self._tml._lib.TS_Power(0)
            finally:
                self._tml._lib.TS_CloseChannel(self._channel)
        return super().destroy_node()


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node: TMLControllerNode | None = None
    try:
        node = TMLControllerNode()
        rclpy.spin(node)
    except (RuntimeError, OSError) as exc:
        print(f"TML controller startup failed: {exc}")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
