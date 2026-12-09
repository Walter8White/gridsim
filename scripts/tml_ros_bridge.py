"""ROS 2 client used by the desktop station to control the TML speed node."""
from __future__ import annotations

import asyncio
import threading
import time


class TmlRosBridge:
    def __init__(self, emit):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from std_msgs.msg import Float64
        from std_srvs.srv import SetBool

        self._rclpy = rclpy
        self._context = Context()
        rclpy.init(context=self._context)
        self._node = Node("control_station_tml_client", context=self._context)
        self._emit = emit
        self._enabled = False
        self._telemetry = {
            "speed_rpm": None,
            "motor_current_a": None,
            "current_command_a": None,
            "motor_voltage_v": None,
        }
        self._target = self._node.create_publisher(
            Float64, "/tml_controller_node/speed_target_rpm", 10
        )
        self._enable = self._node.create_client(
            SetBool, "/tml_controller_node/speed_control"
        )
        self._subscriptions = [
            self._node.create_subscription(
                Float64,
                "/tml_controller_node/estimated_speed_rpm",
                lambda message: self._on_telemetry("speed_rpm", message.data),
                10,
            ),
            self._node.create_subscription(
                Float64,
                "/tml_controller_node/motor_current_a",
                lambda message: self._on_telemetry("motor_current_a", message.data),
                10,
            ),
            self._node.create_subscription(
                Float64,
                "/tml_controller_node/current_command_a",
                lambda message: self._on_telemetry("current_command_a", message.data),
                10,
            ),
            self._node.create_subscription(
                Float64,
                "/tml_controller_node/motor_voltage_v",
                lambda message: self._on_telemetry("motor_voltage_v", message.data),
                10,
            ),
        ]
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(
            target=self._executor.spin, name="control-station-ros", daemon=True
        )
        self._thread.start()

    def _on_telemetry(self, key, value):
        self._telemetry[key] = float(value)
        self._emit("tml_telemetry", dict(self._telemetry))

    @property
    def available(self):
        return self._enable.service_is_ready()

    def publish_target(self, speed_rpm):
        from std_msgs.msg import Float64

        message = Float64()
        message.data = float(speed_rpm)
        self._target.publish(message)

    async def set_enabled(self, enabled, target_rpm=0.0):
        from std_srvs.srv import SetBool

        if not self.available:
            raise RuntimeError(
                "TML ROS service is unavailable. Start the tml_controller launch first."
            )
        if enabled:
            if not target_rpm:
                raise ValueError("Set a non-zero manual speed target before enabling TML.")
            # Repeat the target briefly so DDS discovery/delivery precedes the service request.
            for _ in range(3):
                self.publish_target(target_rpm)
                await asyncio.sleep(0.05)
        request = SetBool.Request()
        request.data = bool(enabled)
        future = self._enable.call_async(request)
        deadline = time.monotonic() + 4.0
        while not future.done():
            if time.monotonic() >= deadline:
                future.cancel()
                raise TimeoutError("Timed out waiting for TML speed-control service.")
            await asyncio.sleep(0.02)
        response = future.result()
        if response is None or not response.success:
            message = "No response from TML speed-control service" if response is None else response.message
            raise RuntimeError(message)
        self._enabled = bool(enabled)
        return response.message

    def close(self):
        self._executor.shutdown(timeout_sec=1.0)
        self._executor.remove_node(self._node)
        self._node.destroy_node()
        self._rclpy.shutdown(context=self._context)
        self._thread.join(timeout=1.0)
