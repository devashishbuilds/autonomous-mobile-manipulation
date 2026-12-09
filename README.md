# TIAGo Autonomous Navigation and Mobile Manipulation

A ROS 2 Humble project for autonomous mapping, marker-based navigation and sequential pick-and-place with the TIAGo mobile manipulator in Gazebo. Developed for the Group 18 robotics examination scenario.

This repository contains the project-specific implementation rather than a duplicate of the entire TIAGo workspace. The original simulation, robot description and other open-source dependencies are obtained separately.

## Project overview

| Task | Objective | Main technologies |
| --- | --- | --- |
| 1 | Autonomous exploration and map generation | SLAM, Nav2, Explore Lite |
| 2 | Locate the pick and place tables and save navigation poses | AMCL, Nav2, ArUco, TF2 |
| 3 | Transport two cubes from the pick table to the place table | Nav2, MoveIt 2, ROS 2 actions, Gazebo Link Attacher |

## Repository structure

```text
.
├── README.md
├── .gitignore
├── src/
│   └── tiago_exam/
│       ├── launch/
│       │   ├── tiago_exam.launch.py
│       │   ├── task1.launch.py
│       │   ├── task2.launch.py
│       │   └── task3.launch.py
│       ├── scripts/
│       │   ├── auto_localize.py
│       │   ├── head_down.py
│       │   ├── tuck_arm.py
│       │   ├── task2_full_v2.py
│       │   ├── task3_reach.py
│       │   ├── task3_pick.py
│       │   └── task3_place.py
│       ├── config/
│       ├── CMakeLists.txt
│       └── package.xml
├── amr_exam/
│   ├── map.yaml
│   ├── map.pgm
│   └── locations.yaml
├── controller_configs/
│   ├── arm_controller.yaml
│   ├── torso_controller.yaml
│   └── head_controller.yaml
└── task3_nav_overrides/
    └── task3_nav_core.yml
```

The `task3_nav_overrides` directory preserves a supplementary navigation configuration; the final task launch files do not explicitly load it.

## Requirements and upstream dependencies

Run the simulation in a Linux environment with ROS 2 Humble (Ubuntu 22.04 is the recommended platform), Gazebo Classic 11, colcon and rosdep. Windows may be used for repository management; the launch instructions below are for Linux Bash.

| Dependency | Source |
| --- | --- |
| Original TIAGo workspace, including PAL Robotics packages | [TiagoWorkspace](https://github.com/ljuba1996/TiagoWorkspace) |
| Python MoveIt 2 interface | [pymoveit2](https://github.com/AndrejOrsula/pymoveit2) |
| Simulated object attachment/detachment | [IFRA Link Attacher](https://github.com/IFRA-Cranfield/IFRA_LinkAttacher/tree/humble) |
| Autonomous frontier exploration | [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) (provides `explore_lite`) |
| Navigation and localization | [Navigation2](https://github.com/ros-navigation/navigation2) |
| Manipulator motion planning | [MoveIt 2](https://github.com/moveit/moveit2) |

Also required: `aruco_ros`, `aruco_msgs`, `topic_tools`, `controller_manager`, the differential-drive and joint-trajectory controllers, SLAM, RViz, `rqt_image_view`, PyKDL and PyYAML.

### Required examination environment

The simulation launch includes `tiago_exam_worlds/launch/pal_gazebo_exam.launch.py` and uses the `group18` world. The `tiago_exam_worlds` package, its models and its Gazebo plugins must be available in the workspace. If they are not supplied by the upstream workspace, obtain the matching examination package from the course provider or an authorized distribution. A generic TIAGo world will not reproduce the marker positions or object names used by this project.

## Installation

### 1. Prepare the base workspace

Install ROS 2 Humble and its development tools using the [ROS 2 installation guide](https://docs.ros.org/en/humble/Installation.html). Then create a fresh workspace (or use an existing compatible one). The final launch files expect `~/tiago_ws`.

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/tiago_ws
# Run only if ~/tiago_ws/src does not already exist:
git clone https://github.com/ljuba1996/TiagoWorkspace.git ~/tiago_ws/src
```

The local source archive recorded these dependency revisions. They are useful reference points for reproducing the original setup, but their availability on the public remotes and equivalence to the locally modified files have not been independently verified.

| Repository | Recorded local revision |
| --- | --- |
| TiagoWorkspace (main) | `3928817c8842720c08dbf91dd83dc05448390a10` |
| pymoveit2 (master) | `2d684e2a68ec3ce937f1c3c3321ff5ba72034fd8` |
| IFRA Link Attacher (humble) | `b056289ba93ccb549db98926dcbb9679642d0c8d` |

### 2. Add missing source dependencies

Only clone a dependency if it is not already present in the workspace. Avoid duplicate ROS package names.

```bash
cd ~/tiago_ws/src
# If missing:
git clone https://github.com/AndrejOrsula/pymoveit2.git
# If missing:
git clone -b humble https://github.com/IFRA-Cranfield/IFRA_LinkAttacher.git
# If explore_lite is not installed or present in source:
git clone https://github.com/robo-friends/m-explore-ros2.git
```

Use Humble-compatible revisions of all dependencies. Ensure the examination world package described above is available before building.

### 3. Add this project's custom files

Clone this repository outside the ROS workspace or download and extract its source archive. In the following commands, replace `/path/to/this-repository` with the actual location of the extracted or cloned repository.

```bash
PROJECT=/path/to/this-repository
cd ~/tiago_ws
cp -a "$PROJECT/src/tiago_exam" src/
cp -a "$PROJECT/amr_exam" .
cp -a "$PROJECT/controller_configs" .
cp -a "$PROJECT/task3_nav_overrides" .
```

If the original workspace already contains `tiago_exam`, back it up outside `src` before copying the custom package. Do not retain duplicate copies inside the workspace.

Check that `~/tiago_ws/amr_exam/map.yaml` uses a relative image path:

```yaml
image: map.pgm
```

Replace any original machine-specific absolute image path with this value. Keep the `amr_exam` directory at the workspace root: Tasks 2 and 3 use it directly.

### 4. Install dependencies and build

```bash
source /opt/ros/humble/setup.bash
cd ~/tiago_ws
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep python3-pykdl python3-yaml
# Run sudo rosdep init once if rosdep has not been initialized.
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
chmod +x src/tiago_exam/scripts/*.py
colcon build --symlink-install
source install/setup.bash
```

Resolve any missing dependencies reported by rosdep or colcon before launching. Some dependencies may require source installation rather than binary packages. Use the default isolated colcon install layout: the controller launch files reference `install/tiago_controller_configuration/share/tiago_controller_configuration/config/mobile_base_controller.yaml`.

Check that the required packages are discoverable:

```bash
ros2 pkg prefix tiago_exam
ros2 pkg prefix tiago_exam_worlds
ros2 pkg prefix tiago_2dnav
ros2 pkg prefix explore_lite
ros2 pkg prefix aruco_ros
ros2 pkg prefix linkattacher_msgs
python3 -c 'import pymoveit2, PyKDL, yaml'
```

## Running the tasks

In every new terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/tiago_ws/install/setup.bash
```

Run only one task launch at a time. Stop the preceding task with Ctrl+C before starting another, to prevent conflicting navigation, controller or perception nodes. Each launch starts its own simulation. Controller startup begins after an initial 60-second Gazebo delay; additional initialization delays are intentional.

### Task 1 — Autonomous exploration and mapping

```bash
ros2 launch tiago_exam task1.launch.py
```

The launch starts Gazebo, TIAGo controllers, odometry and laser scan relays, arm tucking, SLAM/Nav2 and Explore Lite. Frontier-based exploration builds an occupancy map of the environment.

After the map is sufficiently complete, save it from another sourced terminal:

```bash
mkdir -p ~/tiago_ws/amr_exam
ros2 run nav2_map_server map_saver_cli -f ~/tiago_ws/amr_exam/map
```

Output: `amr_exam/map.yaml` and `amr_exam/map.pgm`. A previously generated map can also be used for subsequent tasks.

### Task 2 — Autonomous marker discovery and location registration

```bash
ros2 launch tiago_exam task2.launch.py
```

The robot localizes on the saved map using AMCL, follows a grid of coverage waypoints and performs rotational searches for the table markers. TF2 and PyKDL transform marker poses into the map frame. The marker's projected normal is used to calculate a face-on approach pose approximately 0.45 m from the marker. Nav2 handles navigation to that pose, with a reduced speed limit during marker approach.

| Table | ArUco ID |
| --- | --- |
| Pick table | 26 |
| Place table | 238 |

The resulting approach poses (rather than raw marker coordinates) are stored in `~/tiago_ws/amr_exam/locations.yaml`. The file is consumed by Task 3. Run this task again if the map or table positions change.

### Task 3 — Autonomous pick-and-place

```bash
ros2 launch tiago_exam task3.launch.py
```

The launch brings up the simulation, controllers, navigation, autonomous localization and four dedicated ArUco detectors. It then executes the complete two-cube transfer sequence automatically using ROS 2 launch event handlers.

```mermaid
flowchart TD
    A[Simulation and controllers] --> B[Arm tuck and navigation]
    B --> C[Autonomous AMCL localization]
    C --> D[ArUco detectors and head positioning]
    D --> E[Reach pick table for cube 63]
    E --> F[Pick cube 63]
    F --> G[Reach place table]
    G --> H[Place cube 63]
    H --> I[Return for cube 582]
    I --> J[Pick cube 582]
    J --> K[Reach place table]
    K --> L[Place cube 582]
```

| Marker | ID | Configured size |
| --- | --- | --- |
| Pick table | 26 | 0.25 m |
| Place table | 238 | 0.25 m |
| First cube | 63 | 0.07 m |
| Second cube | 582 | 0.07 m |

Navigation uses `NavigateToPose` action clients and the saved table approach poses. The reach node checks pose tolerances and recent marker observations before manipulation. Pick and place use marker sampling, coordinate transformations, top-down MoveIt 2 motion planning, torso/gripper trajectory actions and clearance motions. The Gazebo `/ATTACHLINK` and `/DETACHLINK` services attach and release objects in simulation; this is not a hardware grasping implementation.

## Implementation details

- **Launch orchestration:** `Node`, `IncludeLaunchDescription`, `TimerAction` and `OnProcessExit` coordinate startup and task transitions. The task launch handlers check process exit codes and request shutdown if a required stage fails.
- **Localization:** AMCL global localization with alternating rotational and forward motion until the x, y and yaw covariance entries meet the configured threshold of 0.10.
- **Navigation:** Nav2 `NavigateToPose`, asynchronous action clients, goal cancellation, waypoint coverage and marker-based approach poses.
- **Perception:** ArUco detection using the TIAGo head RGB camera and TF2 transformations between optical, robot and map frames.
- **Manipulation:** MoveIt 2 / pymoveit2 with `arm_torso` and `arm` planning groups, RRTConnect, controlled torso motion and simulated link attachment.

Selected Task 2 configuration values:

| Parameter | Value |
| --- | --- |
| Waypoint spacing | 2.5 m |
| Waypoint early-arrival distance | 0.20 m |
| Marker stand-off distance | 0.45 m |
| Marker position tolerance | 0.10 m |
| Marker yaw tolerance | 18° |
| Marker approach speed limit | 30% |

## Troubleshooting

```bash
ros2 node list
ros2 control list_controllers
ros2 action list
ros2 topic list
ros2 topic echo /amcl_pose --once
ros2 service list | grep -E 'ATTACHLINK|DETACHLINK'
```

- **Simulation does not start:** verify `tiago_exam_worlds`, `group18.world`, Gazebo model paths and controller configuration files.
- **Map not found:** verify the `amr_exam` folder and relative image path in `map.yaml`.
- **Task 3 cannot load a target:** verify `locations.yaml` exists or run Task 2 first.
- **Robot does not move or stops unexpectedly:** check AMCL convergence, Nav2 availability, active controllers and competing velocity publishers.
- **Pick/place fails:** verify ArUco detections, MoveIt availability, gripper/torso actions and both Link Attacher services.
- **Navigation behavior differs from the original setup:** compare upstream package revisions and navigation configuration with the original working workspace. The optional `task3_nav_core.yml` is included for reference, not automatically activated by the task launch files.

## Reproducibility and scope

The project was developed and run in the Group 18 simulation environment. The installation instructions describe integration with the original dependency workspace; a fresh installation from public upstream repositories has not been independently tested. Local modifications to upstream packages may need to be reapplied for identical behavior.

Generated `build/`, `install/`, `log/` directories, Git metadata and debug exports are intentionally excluded. The saved occupancy map and navigation poses are retained as reproducibility assets.

## Credits and licensing

Project-specific task implementation: Group 18.

Built on TIAGo/PAL Robotics, ROS 2, Nav2, MoveIt 2, ArUco ROS, Explore Lite, pymoveit2 and IFRA Link Attacher. The original workspace is credited above. Preserve upstream copyright and license notices when redistributing adapted files. The examination world and course materials remain subject to their original distribution permissions. The `tiago_exam` package manifest identifies Apache License 2.0; this statement does not assign a new license to third-party assets or to the repository as a whole.
