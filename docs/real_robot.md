# Running on the real robot

The onboard computer of the MIRTE Master (an Orange Pi) cannot run the whole system. The robot
runs the drivers, and a laptop on the same network runs mapping, navigation, perception, the
state machine and the web page.

Both machines need this workspace built, the same `ROS_DOMAIN_ID` and the same DDS
configuration.

## On the robot

Base, sensors and cameras:

```bash
ros2 launch mirte_greenhouse_world greenhouse_robot_base.launch.py
# add launch_arm:=true to start the arm controllers as well
```

The drivers of the real robot also need `ros-humble-color-util`, `ros-humble-backward-ros` and
`libgpiod-dev`.

## On the laptop

SLAM, Nav2, box detection, exploration, patrol, the detectors and the state machine:

```bash
ros2 launch greenhouse_state_machine robot.launch.py
# add detection:=false to leave out the flower, insect and AprilTag detectors
```

The bridge to the web page, each in its own terminal, then the page itself:

```bash
ros2 launch rosbridge_server rosbridge_websocket_launch.xml
ros2 run web_video_server web_video_server --ros-args -p port:=8181
cd web_ui && npm install && npm run dev:robot
```

The address of the robot and the camera topics are set in `web_ui/.env.robot`.

Start the mission from the web page, or with `ros2 param set /fsm_node START true`.
