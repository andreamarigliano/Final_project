# Robotic Sample Library

A mobile robot delivers samples to a workbench in Gazebo. An overhead camera locates and classifies each sample by color, and a fixed UR5e picks it up, sorts it into the matching storage compartment (magenta into compartment A, yellow into compartment B), and returns directly to HOME. The mobile then reverses out, returns to the loading point using Nav2 and a saved LiDAR SLAM map, and automatically reloads the next sample for a second cycle. The project uses ROS 2 Humble and Ignition Gazebo Fortress.

## 1. Start Docker

The Dockerfile and helper scripts are included in `docker/`. The commands below assume the repository is cloned at `~/FinalPJ`.

On the PC, open a terminal and run:

```bash
cd ~/FinalPJ/docker
bash docker_build_image.sh cw1
bash docker_run_container.sh cw1 cw1_cont FinalPJ
```

Build the image the first time or after changing `docker/Dockerfile`. If `cw1_cont` is already running with `FinalPJ` mounted, continue from its terminal.

## 2. Build FinalPJ and launch Gazebo

In the Docker terminal:

```bash
cd ~/ros2_ws/src
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch sample_library_bringup sample_library.launch.py \
  arm:=true navigation:=true dock_vision:=true grasp_vision:=true
```

Keep this terminal open. Wait for `HOME check`, `sample_gripper_controller` to activate, and `Managed nodes are active` from `lifecycle_manager_navigation`.

## 3. Run the mission

Open a second terminal on the PC and connect to the same container:

```bash
cd ~/FinalPJ/docker
bash docker_connect.sh cw1_cont
```

In that container terminal, run the first cycle (magenta sample -> green compartment A):

```bash
cd ~/ros2_ws/src
source install/setup.bash
ros2 run sample_library_bringup dock_mission.py --deposit
```

Watch the mobile approach the bench. The arm checks its parked pose and can ask the mobile to adjust. Once the mobile is in position, the UR5e picks up the magenta sample, deposits it in the green storage compartment (`sample_storage`), and retreats directly to HOME. The mobile then reverses 70 cm, returns with Nav2 to the loading point (`RITORNO COMPLETATO`), and automatically spawns a yellow sample (`library_sample_b`) on the tray.

Without restarting Gazebo, run the second cycle (yellow sample -> blue compartment B):

```bash
ros2 run sample_library_bringup dock_mission.py --deposit --no-reload
```

The overhead camera detects and classifies the yellow sample, the UR5e sorts it into the blue storage compartment (`sample_storage_b`) and returns to HOME, and the mobile returns to the loading point.

To restart the full two-sample demo from scratch, stop the launch with **Ctrl+C**, start Gazebo again with the same launch command, then rerun the missions.

## 4. Map the environment with SLAM

Start a fresh scene in mapping mode:

```bash
ros2 launch sample_library_bringup sample_library.launch.py arm:=true slam:=true
```

In a second configured Docker terminal, drive around the walls and shelves with:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Stop the mobile, then save the LiDAR map from the repository root:

```bash
ros2 run nav2_map_server map_saver_cli -f src/sample_library_bringup/maps/sample_library_slam --ros-args -p use_sim_time:=true
```

The mission loads `sample_library_slam_aligned.yaml`, the acquired LiDAR map aligned to the Gazebo world. Align any newly acquired map before using the mission goals. The launch accepts `map:=/absolute/path/to/map.yaml`.

## Project layout

| In the repository root | What it is for |
|---|---|
| `README.md` | This setup and run guide. |
| `.gitignore` | Keeps generated files out of Git. |
| `docker/` | Dockerfile and helper scripts to build, run and connect to the ROS 2 / Gazebo container. |
| `src/` | ROS 2 source packages. Build from the repository root, which is mounted at `~/ros2_ws/src` in Docker. |
| `build/` | Intermediate files created by `colcon build`. |
| `install/` | Built packages and the `setup.bash` file used to make them available in a terminal. |
| `log/` | Logs from colcon builds. |

| Inside `src/` | What it is for |
|---|---|
| `sample_library_description/` | Gazebo world, robots, gripper, tray, sample and cameras. |
| `sample_library_bringup/` | Launch files, map, configuration, vision and mission scripts. Start the demo from this package. |
| `sample_library_arm_controller/` | Effort controller that moves and holds the UR5e. |
