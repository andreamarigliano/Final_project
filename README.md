# Robotic Sample Library

Robotics Lab final project using ROS 2 Humble and Ignition Gazebo Fortress.

The planned mission uses a mobile robot to deliver a sample to a workbench. A fixed manipulator will pick up the sample and place it in a storage compartment. The mobile robot will leave the docking area once the deposit is confirmed.

## Current milestone

The mobile robot can navigate to the workbench area and dock using its front camera. Nav2 handles the approach to the workbench. Once Nav2 reports success, the mission waits for a fresh ArUco detection and starts the visual docking controller. The controller uses the marker pose to approach the bench, correct the lateral offset and align the mobile base.

The manipulator, sample transfer and departure sequence are planned for the next milestone.

## Environment

The project was tested with ROS 2 Humble and Ignition Gazebo Fortress 6.18.0 in the Docker image `cw1` used for the Robotics Lab coursework.

The image needs the Gazebo–ROS bridge, TF2, Nav2 with Map Server and AMCL, Python OpenCV with `cv2.aruco`, NumPy and `cv_bridge`. RViz2 and `image_view` are used for manual checks.

Start the coursework container with the `FinalPJ` repository mounted at `~/ros2_ws/src` inside the container. From Ubuntu, the repository is normally located at `~/FinalPJ`. Run the commands below inside the container.

## Build and run the demo

In terminal 1, build the workspace and start the simulation:

```bash
cd ~/ros2_ws/src
source /opt/ros/humble/setup.bash
colcon build &&
  source install/setup.bash &&
  ros2 launch sample_library_bringup sample_library.launch.py \
    navigation:=true dock_vision:=true
```

The launch starts Gazebo, the bridge, the LiDAR transform, map-based localization, Nav2 and the ArUco detector. The robot starts moving when you run the mission.

In terminal 2, check that Nav2 is active and start the mission:

```bash
cd ~/ros2_ws/src
source install/setup.bash
ros2 lifecycle get /bt_navigator
```

Once `/bt_navigator` reports `active`, run:

```bash
ros2 run sample_library_bringup dock_mission.py
printf 'Exit code: %s\n' "$?"
```

The mission sends a navigation goal at `x = -0.30 m`, `y = +0.25 m`, with yaw `-10 deg` in the `map` frame. It waits for Nav2 to finish and for a fresh visual goal before starting the docking controller.

A successful run reports `Nav2 SUCCEEDED`, followed by `Tag acquisito` and `Docking completato`, then exits with code `0`. A controller timeout exits with code `1`.

## Manual verification

### Localization and RViz

With the simulation running, check the lifecycle states and the robot pose:

```bash
ros2 lifecycle get /map_server
ros2 lifecycle get /amcl
ros2 run tf2_ros tf2_echo map library_mobile/base_link \
  --ros-args -p use_sim_time:=true
```

Both lifecycle nodes should be `active`. In a fresh simulation, the estimated starting pose should be close to `[-2.0, 0.0, 0.0]` m.

Start RViz with the simulation clock:

```bash
rviz2 --ros-args -p use_sim_time:=true
```

Set **Fixed Frame** to `map`. Add **Map** on `/map` with **Reliable** and **Transient Local**, and **LaserScan** on `/model/library_mobile/scan` with **Best Effort**. Add **TF** to show the robot frames. At the starting pose, the scan points should roughly overlap the visible face of the workbench in the map.

### Navigation, perception and docking

To test the stages separately, start a fresh simulation with `navigation:=true dock_vision:=false`. Use the workspace setup command in each new terminal. Keep the automatic mission idle during this procedure.

1. **Navigation.** Wait for `/bt_navigator` to become `active`, then send the approach goal:

   ```bash
   ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
     '{pose: {header: {frame_id: map}, pose: {position: {x: -0.30, y: 0.25}, orientation: {z: -0.08716, w: 0.99619}}}}' \
     --feedback
   ```

   Wait for `SUCCEEDED` before starting the controller. Nav2 can stop within its configured goal tolerances, so the actual handoff pose can vary between runs.

2. **Perception.** In a separate terminal, start the detector and leave it running:

   ```bash
   ros2 run sample_library_bringup dock_marker_pose.py
   ```

   In another terminal, check that both pose topics contain messages:

   ```bash
   timeout 5s ros2 topic echo --once \
     /dock_marker/pose geometry_msgs/msg/PoseStamped
   timeout 5s ros2 topic echo --once \
     /dock_marker/goal_pose geometry_msgs/msg/PoseStamped
   ```

   The first topic gives the pose of **Original ArUco ID 7**. The second gives the target pose for the mobile base, calculated 0.60 m from the marker along the horizontal normal to the bench. Both poses are expressed in `library_mobile/base_link`. The marker side used for pose estimation is `0.24 m`.

   To inspect the camera view:

   ```bash
   ros2 run image_view image_view --ros-args \
     -r image:=/dock_camera/image_raw
   ```

3. **Docking.** Once Nav2 has finished and both pose topics are updating, run:

   ```bash
   ros2 run sample_library_bringup dock_controller.py
   printf 'Exit code: %s\n' "$?"
   ```

   Keep teleoperation idle while docking. The controller publishes on `/cmd_vel`, prioritizes turning toward the marker when it moves away from the center of the image, and stops if either required pose stream goes stale.

To verify the startup failure case, run the controller with the detector off and no active Nav2 goal. The robot should remain stationary and the controller should time out after about 35 seconds with exit code `1`. This check was run separately from the successful mission.

### Restarting the simulation

Stop the previous launch and any manually started nodes before starting a new run. If ROS 2 reports duplicate names, list them with:

```bash
ros2 node list | sort | uniq -c | awk '$1 > 1'
```

During development, two processes from a previous launch remained active after shutdown. After those processes were stopped, the mission ran again with a single instance of each project node.

## Observed results

- The combined launch and installed mission completed navigation and visual docking with exit code `0`.
- In one integrated run, the final camera-based error was **2.9 cm in position and +2.32° in yaw**. These values are the controller's estimates.
- In a separate successful run, the Gazebo GUI showed approximately `x = 0.67 m`, `y = 0.01 m` and `yaw = -0.04 rad`. The nominal target in the scene was `x = 0.696 m`, `y = 0 m` and `yaw = 0 rad`. The GUI values were rounded.
- With a more oblique approach pose, the controller alternated between approaching the target and recentering the tag until it timed out. An intermittent stale-pose stop was also observed in one mission run. The current demo uses the approach goal listed above.

## Project layout

| Path | Contents |
|---|---|
| `src/sample_library_description/worlds/` | Gazebo world, workbench and marker placement |
| `src/sample_library_description/models/` | Differential-drive base, LiDAR, front camera and marker texture |
| `src/sample_library_bringup/launch/` | Simulation, bridge, localization, optional Nav2 and vision |
| `src/sample_library_bringup/maps/` | Occupancy map and metadata |
| `src/sample_library_bringup/config/` | Nav2 parameters |
| `src/sample_library_bringup/scripts/dock_marker_pose.py` | Detects the marker and publishes the marker and docking target poses |
| `src/sample_library_bringup/scripts/dock_controller.py` | Drives the final approach using the visual pose estimates |
| `src/sample_library_bringup/scripts/dock_mission.py` | Runs navigation, waits for vision and starts the docking controller |

