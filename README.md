# TurtleBot3 Navigation and Perception

ROS Noetic packages for autonomous navigation and camera-based following on a simulated TurtleBot3 (Gazebo, RViz).

| VFH test maze | Star path | Rectangle path |
|---|---|---|
| ![maze](figures/vfh_maze.png) | ![star](figures/path_star.png) | ![rectangle](figures/path_rectangle.png) |

## Packages

| Package | What it does |
|---|---|
| `vfh_navigation` | Vector Field Histogram local planner: turns LiDAR scans into 5° sectors, finds obstacle-free valleys and steers through a nine-waypoint route |
| `path_following` | Linear and angular PID control for rectangle, star and spiral paths |
| `wall_following` | PID wall following from LiDAR range |
| `maze_solver` | Wall following extended with corner handling to traverse a maze |
| `get_next_destination` | Waypoint navigation using a custom ROS service and odometry feedback |
| `obstacle_detection` | Publishes the closest LiDAR obstacle and turns the robot away from it |
| `person_following` | YOLO person detection exposed as a ROS service, with proportional steering toward the target |

## Run

Use ROS Noetic with TurtleBot3 simulation and Gazebo. Place this repository under the `src/` directory of a catkin workspace. From the workspace root:

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
export TURTLEBOT3_MODEL=waffle
roslaunch path_following star.launch
```

The path-following and waypoint demos use the standard empty world. Other launches accept `world_file:=/absolute/path/to/custom.world` and retain the original course defaults.

| Launch | Original world |
| --- | --- |
| `roslaunch vfh_navigation vfh.launch` | `updated_maze.world` |
| `roslaunch maze_solver maze.launch` | `maze.world` |
| `roslaunch obstacle_detection obstacle_detection.launch` | `detect_obstacles.world` |
| `roslaunch wall_following wall_following.launch` | `square.world` |

Wall following also expects the course’s `turtlebot3_gazebo/launch/custom_world.launch` wrapper. Supply the respective world files and wrapper separately.

[Person following](person_following/) is a source example for the course’s `turtlebot3_object_tracker` package. It needs the generated detection service, a camera topic, and an Ultralytics version compatible with the original import paths and `yolov5s.pt`. The package scaffolding and weights are external.

## Credits

Principles of Robotics, Amirkabir University of Technology, 2023. The detection service, YOLO integration, and controller logic were implemented for this project.
