# Robotic Sample Library

A mobile robot delivers a sample to a workbench in Gazebo. An overhead camera locates the sample, and a fixed UR5e picks it up. The project uses ROS 2 Humble and Ignition Gazebo Fortress.

## 1. Start Docker

The coursework Dockerfile and helper scripts are on the Desktop. The commands below assume the repository is at `~/FinalPJ`.

On the PC, open a terminal and run:

```bash
cd ~/Desktop
bash docker_build_image.sh cw1
bash docker_run_container.sh cw1 cw1_cont FinalPJ
```

Build the image the first time or after changing the Dockerfile. If `cw1_cont` is already open with FinalPJ mounted, continue from its terminal.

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
cd ~/Desktop
bash docker_connect.sh cw1_cont
```

In that container terminal:

```bash
cd ~/ros2_ws/src
source install/setup.bash
ros2 run sample_library_bringup dock_mission.py --deposit
```

Watch the mobile approach the bench. The arm checks its parked pose and can ask the mobile to adjust. Once the mobile is in position, the UR5e picks up the sample, deposits it in the storage compartment and retreats above the tray. The mobile then reverses 70 cm. The mission ends with `DISIMPEGNO COMPLETATO`.

To run the demo again, stop the launch with **Ctrl+C**, start Gazebo again with the same launch command, then rerun the mission.

## Project layout

| In the repository root | What it is for |
|---|---|
| `README.md` | This setup and run guide. |
| `.gitignore` | Keeps generated files out of Git. |
| `src/` | ROS 2 source packages. Build from the repository root, which is mounted at `~/ros2_ws/src` in Docker. |
| `build/` | Intermediate files created by `colcon build`. |
| `install/` | Built packages and the `setup.bash` file used to make them available in a terminal. |
| `log/` | Logs from colcon builds. |

| Inside `src/` | What it is for |
|---|---|
| `sample_library_description/` | Gazebo world, robots, gripper, tray, sample and cameras. |
| `sample_library_bringup/` | Launch files, map, configuration, vision and mission scripts. Start the demo from this package. |
| `sample_library_arm_controller/` | Effort controller that moves and holds the UR5e. |
| `sample_library_mission/` | Empty folder reserved for mission code. The current mission runs from `sample_library_bringup`. |
