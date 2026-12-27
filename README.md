# Autonomous Greenhouse Inspection Robot

The robot, called ROSIE, starts without a map of the greenhouse. It drives around until it has one, finds the flower boxes, visits them one by one and looks at the plants with the camera on its arm. A web page shows what it finds and lets a person take over.

![The robot drives along a flower box in Gazebo, next to the view of the camera on its arm](media/inspection.gif)

*Left: the robot in simulation, with its laser scanner in blue. Right: its arm camera at the same moment.*

It is a MIRTE Master with ROS 2, built by a team of five.

## How it works

```mermaid
flowchart LR
    W["Web page"] <--> F["State machine"]
    F --> E["Explore<br/>frontiers + SLAM"]
    E --> B["Find boxes<br/>in the map"]
    B --> P["Patrol<br/>drive to the next box"]
    P --> I["Inspect<br/>move the arm, look"]
    I --> P
    I -. "flowers, insects, tag, climate" .-> W
```

<p align="center">
  <img src="media/exploration.gif" alt="The robot explores the greenhouse while its laser scanner sweeps the boxes" width="640"><br>
  <em>Exploring, sped up.</em>
</p>

While exploring, the robot always drives to a border between known and unknown space. In the finished map it looks for rectangles the size of a flower box. Then it stops at eight places around each box. A YOLO model counts flowers and insects, and an AprilTag tells which box it is, so the web page can show its climate data (simulated).

## Results

<table>
  <tr>
    <td width="30%"><img src="media/exploration_map.png" alt="Map built by the robot, with its path and the detected boxes"></td>
    <td width="70%"><img src="media/web_digital_twin.png" alt="Web page showing the live map with the detected flower boxes"></td>
  </tr>
</table>

*Left: the map after exploring, with the path and the boxes it found. Right: the web page during a mission.*

In Gazebo the 5 x 10 m greenhouse was mapped in 53 to 127 seconds, where the goal was 10 minutes, and all 9 boxes were found. In a longer one of 5 x 15 m it found 10 of 10. A full round with all detectors on took 51 minutes of simulated time and reached all 72 stops.

On the real robot the exploration, the web page, driving by hand, the emergency stop, the arm sliders and the AprilTag reader worked. Mapping and navigation ran on a laptop next to it: [how to run it on the robot](docs/real_robot.md). The [report (PDF)](docs/report.pdf) has the details.

<p align="center">
  <img src="media/flower_detection.jpg" alt="Boxes drawn around pink, white and red flowers in a planter" width="560"><br>
  <em>The flower detector on a real planter.</em>
</p>

## My contribution

I worked on localisation and on the arm.

### Localisation

The robot measures its own movement from its wheels, and wheels slip. I added an extended Kalman filter that takes the speed from the wheels and the turn rate from the gyroscope. SLAM Toolbox and Nav2 then use the result. To see what it is worth, I recorded one drive in simulation and replayed it with sensor errors added: wheel readings that are 10 % too high, as when the wheels slip, and a gyroscope that is slightly off. I did this with and without the filter and compared the position from SLAM with the true one:

| Average of four runs | Wheels only | With the filter |
|---|--:|--:|
| Heading error (root mean square) | 2.95° | **0.52°** |
| Largest heading error | 9.3° | **1.1°** |

The position error is 6 to 7 cm in both. `ekf:=true` switches the filter on in the simulation, and the test is in [`scripts/localisation_test/`](scripts/localisation_test/).

### Arm

At each stop the arm unfolds to look at the box from the side, then into it, and folds again before the robot drives on. I built these motions with MoveIt, in [`arm_named_view_server.py`](src/mirte_arm_scan/mirte_arm_scan/arm_named_view_server.py). In simulation the joints end up within 0.004 rad of where they should be.

For driving the arm by hand there are sliders on the web page. My first version also went through MoveIt. The final one sends the joint angles directly, which saves computing power on the small computer of the robot.

## Repository structure

```text
src/
  greenhouse_state_machine/    decides what the robot does, has the main launch files
  greenhouse_exploration/      explores, patrols and inspects (C++)
  greenhouse_box_detector/     finds the flower boxes in the map (C++)
  mirte_arm_scan/              arm motions
  flower_detector_pkg/         counts flowers and insects, with the trained model
  apriltag_detector_node/      reads the tags
  mirte_greenhouse_world/      Gazebo worlds, SLAM, Nav2 and the Kalman filter
web_ui/                        the web page (React)
third_party/                   versions and patches of other people's packages
```

## Setup and run

You need Ubuntu 22.04 with ROS 2 Humble, and Node.js 20.19 or newer for the web page.

```bash
git clone git@github.com:francescomarani/rosie-greenhouse-robot.git
cd rosie-greenhouse-robot
sudo apt install python3-vcstool python3-rosdep
scripts/fetch_dependencies.sh
sudo rosdep init   # only if rosdep was never set up
rosdep update
rosdep install --from-paths src --ignore-src -y -r
python3 -m pip install --user -r requirements.txt
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Start the simulation and the mission:

```bash
ros2 launch greenhouse_state_machine sim.launch.py start:=true
# world:=large for the longer greenhouse, detection:=true for the flower and tag detectors,
# ekf:=true to combine wheel odometry and IMU
```

For the web page, run each command in its own terminal (source the workspace first):

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
ros2 run web_video_server web_video_server
cd web_ui && npm install && npm run dev:sim
```

Run the tests with `colcon test --packages-select greenhouse_box_detector greenhouse_exploration greenhouse_state_machine flower_detector_pkg && colcon test-result`.

## Team

Peter Bootsma, Kai Henriquez, Sam Leveau, Francesco Marani and Stado Vlems. TU Delft, MSc Robotics, 2025/26.

### Other people's work

These packages are fetched by the script, under their own licences. Our changes to the first three are in `third_party/patches/`.

- [mirte-ros-packages](https://github.com/mirte-robot/mirte-ros-packages) and [mirte-gazebo](https://github.com/mirte-robot/mirte-gazebo), the MIRTE robot (Apache-2.0)
- [mirte_navigation](https://github.com/kas-lab/mirte_navigation), navigation settings for MIRTE (Apache-2.0)
- [rplidar_ros](https://github.com/Slamtec/rplidar_ros), laser scanner driver (BSD)
- [clearpath_mecanum_drive_controller](https://github.com/clearpathrobotics/clearpath_mecanum_drive_controller) (Apache-2.0)
- [gazebo-grasp-plugin](https://github.com/RCPRG-ros-pkg/gazebo-grasp-plugin) by Jennifer Buehler (BSD-3-Clause)

The flower model was trained with [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) (AGPL-3.0). The climate data comes from the [mdp-greenhouse](https://pypi.org/project/mdp-greenhouse/) simulator.
