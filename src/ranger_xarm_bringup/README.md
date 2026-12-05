# ranger_xarm_bringup

Runs on the laptop mounted on the Ranger.

## Owns

- Ranger CAN driver
- dynamic `odom -> base_footprint`, from the Ranger driver (`base_bringup.launch.py` always lets the driver publish it; in `ranger_xarm_sensors`'s `robot.launch.py`, `publish_odom_tf:=false` hands it to the EKF in `ekf_odom_imu.launch.py`)
- `robot_state_publisher`
- onboard `/cmd_vel_remote -> /cmd_vel` deadman relay

The onboard launch intentionally does **not** run RViz or keyboard teleop onboard.

```bash
ros2 launch ranger_xarm_bringup base_bringup.launch.py can_device:=can0
```

Remote velocity commands should be sent to `/cmd_vel_remote`. The onboard relay publishes `/cmd_vel` at 50 Hz and commands zero if remote commands stop arriving for 0.35 s.

An arc (`linear.x` and `angular.z` together) turns about the commanded radius: `ranger_driver.launch.py`, and through it `base_bringup.launch.py` and `robot.launch.py`, pass `arc_steering_inner_angle:=true` to the driver by default, so it sends the inner wheels' angle for the radius (measured on the robot on 2026-12-03). A commanded radius from the driver's minimum turn radius (0.4764 m; a tighter command spins in place) to 0.542 m is widened to 0.542 m by the driver's steering clamp. `arc_steering_inner_angle:=false` gives the arcs the driver sent before, which turn about the radius plus half the track (0.84 to 0.85 of the commanded curvature on the robot, the same day). The argument is always passed, because the driver's own default differs between commits.

For this base-only validation `use_xarm:=false` is the default. The combined bring-up, with the physical xArm stack instead of invented arm joint state, is `ranger_xarm_sensors`'s `robot.launch.py`.
