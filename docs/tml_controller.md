# Technosoft TML controller

`gridsim_ros` includes a ROS 2 bridge to Technosoft `TML_LIB` for the Micro 4804 MZ-CAN configuration supplied as `without_sensor.t.zip` and `without_sensor.sw`.

The ESM2 screenshots show a USB connection on Windows `COM4`, CAN forwarding enabled, TMLCAN (CAN 2.0B, 29-bit ID), and target Axis ID 127. The `Work offline` checkbox is selected in the screenshots; uncheck it in ESM2 and use **Check communication** to verify the live connection.

The bridge defaults to the equivalent Linux USB serial channel. Linux may name the adapter `/dev/ttyUSB0` or `/dev/ttyACM0`; find its stable path with:

```bash
ls -l /dev/serial/by-id/
```

Install the vendor Linux TML_LIB package and make sure the user can access the serial device. Then launch with the detected device path:

```bash
source install/setup.bash
ros2 launch gridsim_ros tml_controller.launch.py axis_id:=127 communication_device:=/dev/ttyUSB0
```

`axis_id` is 127 per the ESM2 screenshot. `host_id` defaults to the target axis ID for a direct USB/serial connection. If the USB-connected device is a separate CAN gateway, set `host_id` to that gateway's Axis ID instead. The serial baud rate defaults to 115200 and must match the drive's serial communication setting; override it with `serial_baudrate:=...` if needed. The screenshot's expanded settings are timeouts, not the serial baud rate or CAN bus bitrate. It does not show either rate. TML_LIB uses TMLCAN by default, matching the selected 29-bit TMLCAN protocol. The library path defaults to `libTML_Lib.so`; override `library_path` if the vendor package installed it elsewhere.

For a direct SocketCAN interface instead of the USB serial link, launch with `transport:=socketcan can_interface:=can0 can_bitrate:=500000`. Set `can_bitrate` to the rate configured in the drive; that rate is not visible in the provided ESM2 screenshots.

Motion commands use **TML internal units**, not millimeters or meters. Send an absolute target as an `std_msgs/msg/Int32` on `/tml_controller_node/move_absolute_iu`. The configured speed and acceleration default to zero, which asks the drive to reuse its previously configured values; set `speed_iu_per_second` and `acceleration_iu_per_second_squared` ROS parameters when those should be specified by the host.

Motor power starts off. Explicitly enable it with:

```bash
ros2 service call /tml_controller_node/power std_srvs/srv/SetBool "{data: true}"
```

Send a controlled stop with `/tml_controller_node/stop` (`std_srvs/srv/Trigger`). On node shutdown, the bridge sends stop and disables power if it enabled the power stage.

The supplied `.sw` file is **not downloaded at startup**. Downloading writes the file into the drive's non-volatile memory and may replace its setup/program. To request that action explicitly, keep motor power disabled and call:

```bash
ros2 service call /tml_controller_node/download_software std_srvs/srv/Trigger "{}"
```

After a successful download, reset or power-cycle the drive to activate its setup table. This bridge has not been exercised against physical hardware because the TML_LIB package requires vendor registration and no CAN drive is attached here.
