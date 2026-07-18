# robot_perception_manager

ROS 2 (Jazzy) package that simulates a robot perception pipeline: an action
server that streams fake object detections, a service to tune the confidence
threshold at runtime, and a static TF broadcaster for the camera frame.

## Architecture

```
                         +---------------------------+
                         |     camera_tf_broadcaster   |
                         |  (reads tx,ty,tz,roll,      |
                         |   pitch,yaw from YAML)      |
                         +---------------------------+
                                     |
                                     v  (static TF, once)
                     base_link -> camera_optical_frame

                         +---------------------------+
                         |      perception_manager     |
                         |                             |
   /start_detection      |  action server  ----------->|-- publishes -->  /detections
  (StartDetection.action)|  (preemptable)              |  (Detection.msg, ~10 Hz)
                         |                             |
   /set_confidence       |  service server ----------->|  updates confidence_threshold
  (SetConfidenceThreshold.srv)                         |  param (validated in [0,1])
                         |                             |
                         |  param: confidence_threshold |
                         |  (YAML default 0.5)          |
                         +---------------------------+
```

- `perception_manager` owns the `/detections` publisher, the
  `/start_detection` action server, the `/set_confidence` service, and the
  `confidence_threshold` parameter.
- The action server publishes `Detection` messages at ~10 Hz while a goal is
  active, and reports feedback (`current_fps`, `detections_so_far`) every
  0.2 s (~5 Hz) - a separate, slower cadence than the detection stream.
- The action is preemptable: if a new goal arrives while one is running, the
  server cancels the current goal (`CANCELED` result) and immediately starts
  the new one, without restarting the node.
- `camera_tf_broadcaster` reads six extrinsic parameters (`tx, ty, tz, roll,
  pitch, yaw`) from YAML and publishes one static transform from
  `base_link` to `camera_optical_frame`.

## Build

```bash
cd ~/robot_perception_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch robot_perception_manager perception_system.launch.py
```

This starts both `perception_manager` and `camera_tf_broadcaster`, loading
`config/perception_params.yaml`.

## Try it out

In separate terminals (after sourcing `install/setup.bash` in each):

```bash
# Watch detections
ros2 topic echo /detections

# Send an action goal and watch feedback
ros2 action send_goal /start_detection robot_perception_manager/action/StartDetection \
  "{target_class: 'person'}" --feedback

# While a goal is running, call the service to change the threshold
ros2 service call /set_confidence robot_perception_manager/srv/SetConfidenceThreshold \
  "{threshold: 0.8}"

# Send a new goal to preempt the current one
ros2 action send_goal /start_detection robot_perception_manager/action/StartDetection \
  "{target_class: 'car'}" --feedback

# Cancel the active goal (Ctrl+C the send_goal call, or from another terminal)
ros2 action list -t
ros2 topic list

# Verify the TF tree
ros2 run tf2_tools view_frames
```

## Package layout

```
robot_perception_manager/
├── action/StartDetection.action
├── srv/SetConfidenceThreshold.srv
├── msg/Detection.msg
├── config/perception_params.yaml
├── launch/perception_system.launch.py
├── src/perception_manager.cpp
├── src/camera_tf_broadcaster.cpp
├── CMakeLists.txt
└── package.xml
```
