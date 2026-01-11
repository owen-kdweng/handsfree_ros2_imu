
```bash
ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 world base_link
```

```bash
ros2 run handsfree_ros2_imu hfi_a9_ros2
```

```bash
ros2 launch handsfree_ros2_imu rviz_and_imu.launch.py imu_type:=a9 port:=/dev/ttyUSB0
```


rviz2 need setting qos `Reliability Policy` -> `Best Effort`
sub `tf`, `/handsfree/imu`, `/handsfree/mag`
setting frame_id `base_link`

