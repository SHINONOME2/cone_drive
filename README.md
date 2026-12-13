# cone_drive

Autonomous S-shaped cone track navigation node for **TurtleBot3 Burger** using 2D LiDAR (`/scan`) in ROS 2 Jazzy.

## Features
- **Curvature-Arc Clearance Planner (`ArcPlanner`)**: Evaluates 33 candidate circular arcs (`κ ∈ [-3.2, +3.2] rad/m`) in `base_link` frame (`lidar_x_offset = -0.032 m`) by maximizing bottleneck and mean obstacle clearance.
- **Adaptive Velocity Control**: Scales linear velocity smoothly between `speed_min` (`0.09 m/s`) and `speed_max` (`0.21 m/s`) based on path curvature and nearby cone clearance, enforcing TurtleBot3 Burger limits.
- **Finish-Line State Machine**: Transitions `WAIT_TRACK → IN_TRACK → EXITING → FINISHED` with entrance-gate alignment, minimum track distance guard, and exit clearance roll-through (`0.28 m`) before stopping automatically.
- **Safety Timeout Stop**: 20 Hz control timer stops the robot (`0.0 m/s, 0.0 rad/s`) if `/scan` messages are delayed beyond `scan_timeout` (`0.80 s`).

## Build & Run
```bash
cd ~/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select cone_drive
source install/setup.bash
ros2 run cone_drive cone_drive
```

After stopping the node manually, ensure zero velocity is sent:
```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/TwistStamped '{}'
```

## Key Parameters
| Parameter | Default | Description |
|---|---:|---|
| `look_distance` | `0.68` | Maximum LiDAR point range (m) |
| `arc_length` | `0.36` | Candidate arc lookahead length (m) |
| `speed_max` | `0.21` | Maximum straight-line speed (m/s) |
| `speed_min` | `0.09` | Minimum turning speed (m/s) |
| `scan_timeout` | `0.80` | Safety stop timeout without `/scan` (s) |
| `exit_clear_distance` | `0.28` | Roll-through distance past last cone (m) |

## Scripted turns
- `turn1_cones` / `turn1_deg`: after this many cones (0.20 m each) the robot rotates in place by this angle (negative = right).
- `turn2_cones` / `turn2_deg`: the same for the second turn (0 degrees means no second turn).
- `turn_speed`, `turn_scale`: rotation speed and angle calibration.
- `script_enabled:=false` turns the scripted turns off and uses the arc planner only.
