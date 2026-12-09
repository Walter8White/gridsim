# Technosoft TML controller

`gridsim_ros` includes a ROS 2 bridge to Technosoft `TML_LIB` for the Micro 4804 MZ-CAN configuration supplied as `without_sensor.t.zip` and `without_sensor.sw`.

The node uses the library's SocketCAN channel (`can0`, 500 kbit/s by default). Install the vendor Linux TML_LIB package and configure the CAN interface before launching:

```bash
sudo ip link set can0 up type can bitrate 500000
source install/setup.bash
ros2 launch gridsim_ros tml_controller.launch.py axis_id:=<drive-axis-id>
```

`axis_id` must match the ID programmed in the drive. It is not present in the supplied setup archive, so the node will not start until it is provided. The host ID defaults to 1 and can be overridden with the ROS parameter `host_id` if that address is already in use. The library path defaults to `libTML_Lib.so`; override `library_path` if the vendor package installed it elsewhere.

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
