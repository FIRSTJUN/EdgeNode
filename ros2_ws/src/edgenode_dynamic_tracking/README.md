# Phase C source-time LiDAR tracking

Explicit opt-in on top of the preserved modular A/B launch:

```bash
ros2 launch edgenode_dynamic_tracking s4_modular_abc.launch.py \
  enable_drive:=false
```

The node consumes `/perception/lidar_frame` and source-time
`/localization/odometry`, and publishes only `/dynamic_tracking/tracks`.
It has no vehicle-command publisher and is not connected to Phase B planning.
Passenger dimensions are a declared observation prior, never verified collision
dimensions or Actor truth.
