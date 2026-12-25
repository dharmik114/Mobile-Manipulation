# Mobile Manipulator: autonomous cube fetching (ROS 2 Jazzy, Gazebo Sim)

Press a button in the task manager -> robot drives to that cube, finds it with the camera, aligns,
picks it, drives to the base, drops it, drives to its sleeping position. Every problem gets 3 attempts,
then the robot recovers (arm to hold pose, drive to start) and reports the failure.

## Packages
| Package | Purpose |
|---|---|
| mobman_description | robot model, Gazebo worlds (`fetch_world.sdf` has the 3 cubes), bridge, EKF, RViz |
| mobman_navigation | Nav2 config and map |
| mobman_moveit_config | MoveIt 2 config |
| manipulation_operation | your original pick/place test nodes (not needed for the full system) |
| **mobman_behaviourtree** | behavior tree runner (`bt_runner`), arm action server, cube detector, actions |
| **mobman_task_manager** | Tkinter GUI (Fetch RED/GREEN/BLUE, CANCEL, E-STOP) |
| **mobman_bringup** | `bringup.launch.py` and `cubes.yaml`; `scripts/randomize_cubes.py` |

## Install and build
    sudo apt install ros-jazzy-behaviortree-cpp ros-jazzy-nav2-bringup ros-jazzy-nav2-msgs \
         ros-jazzy-robot-localization ros-jazzy-tf2-ros-py python3-tk python3-pil python3-numpy
    cd ~/your_ws && rosdep install --from-paths src --ignore-src -r -y
    colcon build --symlink-install && source install/setup.bash

## Run (one command)
    ros2 launch mobman_bringup bringup.launch.py
Gazebo and RViz open first, Nav2 after 8 s, MoveIt after 10 s, the behavior tree stack after 20 s and the GUI after 24 s
(change with `nav_delay:=... moveit_delay:=... bt_delay:=... gui_delay:=...` on slow PCs).
Then press **FETCH RED CUBE** (etc.) in the GUI.

## Behavior tree  (`mobman_behaviourtree/trees/fetch_cube.xml`)
hold pose -> [drive to cube -> detect -> align (cmd_vel) -> detect -> pick] x3 -> [drive to base -> place] x3 -> [drive to start] x3.
Failure after 3 attempts -> `ReturnHome` tree. CANCEL = stop all motion, run `ReturnHome`. E-STOP = cancel nav/arm
goals and stop the base; releasing it re-sends the interrupted step.
Interfaces: action `/fetch_cube` (FetchCube), service `/bt_runner/estop` (SetBool), topics `/cube_position/<color>`.

## Poses (keep consistent)
- Start / sleeping pose (-1.8, 0.0, 0.0): `display.launch.py` spawn args, AMCL `initial_pose_x` in nav2_params.yaml, `home_pose` in bt_params.yaml.
- Base / drop pose (0.0, -1.6, -1.5708): `base_pose` in bt_params.yaml and BASE in randomize_cubes.py.
- Arm hold/initial pose joints (0, -1.48353, 1.309, 0.698132): `hold_joints` in bt_params.yaml.
- Cube positions: `mobman_bringup/config/cubes.yaml`. New random positions (world + yaml together):
      python3 src/mobman_bringup/scripts/randomize_cubes.py --seed 12     (then restart the launch)

## Things to check / tune on first run (could not be tested without your simulator)
1. Camera sees the cube at the hold pose? (`ros2 topic echo /cube_position/red`). The camera is on link5, so the view
   depends on the arm pose. If not visible, adjust the stand-off `approach_distance` or the hold pose.
2. Detector convention: `gz_convention: true` (x forward). If detected positions look mirrored, set it to false.
3. Alignment: `align_target_x` (0.246 = your tuned pick distance), tolerances, speeds in `bt_nodes.hpp` (AlignToCube).
4. Grasp check: set `grasp_min_position` in bt_params.yaml after reading the finger joint value with a cube held.
5. After a successful run the cube stays at the drop spot; restart the simulation (or re-run randomize) before fetching it again.
