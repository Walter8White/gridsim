# Technosoft TML controller

`gridsim_ros` includes a ROS 2 bridge to Technosoft `TML_LIB` for the Micro 4804 MZ-CAN configuration supplied as `without_sensor.t.zip` and `without_sensor.sw`.

The ESM2 screenshots show a USB connection on Windows `COM4`, CAN forwarding enabled, TMLCAN (CAN 2.0B, 29-bit ID), and target Axis ID 127. The `Work offline` checkbox is selected in the screenshots; uncheck it in ESM2 and use **Check communication** to verify the live connection.

The bridge uses TML_LIB's standard serial channel (`CHANNEL_RS232`) over the USB virtual COM port. The connected adapter currently appears as `/dev/serial/by-id/usb-Infineon_IFX_CDC-if00` (alias `/dev/ttyACM0`). This Linux TML_LIB build rejects its dedicated `CHANNEL_RS232_USB_VCP` channel, but accepts the device through `CHANNEL_RS232`. Find the stable device path with:

```bash
ls -l /dev/serial/by-id/
```

TML_LIB is installed on the current Linux workstation, and the current account has serial-device access. Launch with the detected device path:

```bash
source install/setup.bash
ros2 launch gridsim_ros tml_controller.launch.py axis_id:=127 communication_device:=/dev/serial/by-id/usb-Infineon_IFX_CDC-if00
```

`axis_id` is 127 per the ESM2 screenshot. `host_id` defaults to the target axis ID for a direct USB connection. If the USB-connected device is a separate CAN gateway, set `host_id` to that gateway's Axis ID instead. The serial baud rate defaults to 115200; override it with `serial_baudrate:=...` if required by the drive. The screenshot's expanded settings are timeouts, not the serial baud rate or CAN bus bitrate. It does not show either rate. TML_LIB uses TMLCAN by default, matching the selected 29-bit TMLCAN protocol. The library path defaults to `libTML_lib.so`; override `library_path` if it is installed elsewhere.

For a conventional USB-to-RS232 adapter, use `transport:=serial`. For a direct SocketCAN interface instead of the USB connection, launch with `transport:=socketcan can_interface:=can0 can_bitrate:=500000`. Set `can_bitrate` to the rate configured in the drive; that rate is not visible in the provided ESM2 screenshots.

Motion commands use **TML internal units**, not millimeters or meters. Send an absolute target as an `std_msgs/msg/Int32` on `/tml_controller_node/move_absolute_iu`. The configured speed and acceleration default to zero, which asks the drive to reuse its previously configured values; set `speed_iu_per_second` and `acceleration_iu_per_second_squared` ROS parameters when those should be specified by the host.

The node does not enable the drive power stage automatically for position moves. Explicitly enable it with:

```bash
ros2 service call /tml_controller_node/power std_srvs/srv/SetBool "{data: true}"
```

Send a controlled stop with `/tml_controller_node/stop` (`std_srvs/srv/Trigger`). On node shutdown, the bridge sends stop and disables power if it enabled the power stage.

The supplied `.sw` file is **not downloaded at startup**. Downloading writes the file into the drive's non-volatile memory and may replace its setup/program. To request that action explicitly, keep motor power disabled and call:

```bash
ros2 service call /tml_controller_node/download_software std_srvs/srv/Trigger "{}"
```

After a successful download, reset or power-cycle the drive to activate its setup table. The connected device has been reached through TML_LIB and its MSR register was read successfully (`0x0201`).

## Back-EMF speed control for the brushed DC motor

The node also implements a host-side speed PID at 20 Hz. It estimates motor speed from the drive's `Voltage_Reference` and `Motor_Current` variables using the motor model:

```text
V_motor ≈ V_bus × Voltage_Reference_IU / 32767
E = V_motor − R × I − L × dI/dt
ω_motor = E / Ke
rpm_output = rpm_motor / gear_ratio
```

`Voltage_Reference` is a voltage command in TML internal units, so the measured drive bus voltage is required to convert it to volts. The estimate treats the commanded average motor voltage as the motor terminal voltage. The current scaling is read from TML at startup.

Set the measured bus voltage on launch as `drive_supply_voltage_v:=...`; the default is zero and the speed-control service refuses to enable the power stage until it is provided. The current ESM2 screenshot reports 25.537 V:

```bash
ros2 launch gridsim_ros tml_controller.launch.py axis_id:=127 drive_supply_voltage_v:=25.537
```

Send the desired **gearbox output** speed in rpm on `/tml_controller_node/speed_target_rpm`. The default target limit is ±5 rpm. `/tml_controller_node/speed_control` (`std_srvs/srv/SetBool`) starts or stops the loop; enabling it also enables the drive power stage. Default current saturation is ±0.1 A, current slew is limited to 0.2 A/s, and software refuses a configured current limit above the motor's 1.08 A continuous rating. The PID output is sent as the online torque/current reference (`EREFT`); the drive's current loop remains enabled.

If the drive reports a latched fault, `/tml_controller_node/reset_fault` (`std_srvs/srv/Trigger`) requests the TML fault reset only while motor power is disabled. It reports the status and error registers afterward; speed control still refuses to start while a fault/error remains.

For a supervised low-current diagnostic only, `allow_comm_error_test:=true` allows the test when the *only* remaining MER bits are the latched serial/CAN communication bits. Fault status and all other error bits still block startup. Leave this option disabled for normal use.

Telemetry topics include `/tml_controller_node/estimated_speed_rpm`, `/tml_controller_node/estimated_motor_speed_rpm`, `/tml_controller_node/estimated_back_emf_v`, `/tml_controller_node/motor_voltage_v`, `/tml_controller_node/motor_current_a`, `/tml_controller_node/current_command_a`, and `/tml_controller_node/voltage_reference_raw`. Back-EMF speed is not observable at standstill, so the service rejects a zero target when starting. The PID is current-bounded and slew-limited for a low-current ramp.

Transient `Resource temporarily unavailable` errors while reading TML telemetry are retried. A missed sample is skipped; five consecutive missed samples while enabled disable the current reference and motor power.
