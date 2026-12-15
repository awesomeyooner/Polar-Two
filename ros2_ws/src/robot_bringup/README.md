# `robot_bringup`

This package contains all the configuration files and general launch files.

## Simulation

```bash
ros2 launch robot_bringup sim.launch.py
```

```bash
ros2 launch robot_bringup sim.launch.py config_file:=user1.rviz
```

## `slam_toolbox`

```bash
ros2 launch robot_bringup slam.launch.py use_sim_time:=false
```

```bash
ros2 launch robot_bringup slam.launch.py use_sim_time:=true
```

## `nav2`

```bash
ros2 launch robot_bringup nav2.launch.py use_sim_time:=false
```

```bash
ros2 launch robot_bringup nav2.launch.py use_sim_time:=true
```