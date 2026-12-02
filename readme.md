# Line Maze Solver

A vision-based line-following robot for **ROS 2 + Gazebo (gz sim)**. A differential-drive robot with a
front camera follows a white line on a black floor. Two interchangeable controllers drive it:

| Controller | File | How it decides |
|---|---|---|
| **CNN** (default) | `src/nodes/cnn_follower.py` | ONNX network `model/model.onnx`: camera image -> `(v, w)` |
| **PID** | `src/nodes/pid_follower.py` | OpenCV finds the line, a PID turns the offset into a turn rate |

Both read `camera_sensor/image_raw` and publish `/cmd_vel`.

## Install

```bash
cd ~/AI/robotic/ros2_ws/src            # your workspace
# put this folder (Line_Maze_Solver) here, then:
pip install --user --break-system-packages onnxruntime     # CNN controller
pip install --user --break-system-packages paho-mqtt       # cloud telemetry over MQTT
cd ~/AI/robotic/ros2_ws
colcon build --packages-select line_maze_solver --symlink-install
source install/setup.bash
```

If you built an older layout of this package before, delete `build/line_maze_solver` and
`install/line_maze_solver` first so no stale files remain.

## Run

```bash
ros2 launch line_maze_solver maze_bot_launch.py                    # CNN controller, "corners" track
ros2 launch line_maze_solver maze_bot_launch.py controller:=pid    # PID controller
ros2 launch line_maze_solver maze_bot_launch.py track:=curves
ros2 launch line_maze_solver maze_bot_launch.py use_rviz:=false telemetry:=false
```

| Launch argument | Values | Default |
|---|---|---|
| `controller` | `cnn`, `pid` | `cnn` |
| `track` | see [Tracks](#tracks) | `corners` |
| `use_rviz` | `true`, `false` | `true` |
| `telemetry` | `true`, `false` | `true` |
| `mqtt_host`, `mqtt_port`, `mqtt_use_tls` | override `.env` | from `.env` |

To drive with another ONNX file, start a launch with a `controller` value that matches neither node, then
run the follower yourself:

```bash
ros2 launch line_maze_solver maze_bot_launch.py controller:=none
ros2 run line_maze_solver cnn_follower.py --ros-args -p model_path:=/path/to/other.onnx     # second terminal
```

## Tracks

| `track:=` | Texture | Description |
|---|---|---|
| `default` | `track_long.png` | the long track with wide, rounded corners |
| `sharp` | `track_simple.png` | thicker line with tight corners and one long curve |
| `curves` | `track_curves.png` | S-bends that get tighter |
| `hairpins` | `track_hairpins.png` | U-turns that get tighter |
| `corners` | `track_corners.png` | unrounded corners |

Textures are in `ground_plane/materials/textures/`; names and start poses are in `ground_plane/tracks.json`.
To add a track, put a texture of the 40 x 40 m floor in that folder, add an entry to `tracks.json` and rebuild.

## The CNN model

`model/model.onnx` is a small network with 4 convolution layers (about 170,000 parameters).

* **Input:** `(batch, 3, 240, 640)`, RGB scaled to 0-1: the bottom 240 rows of the camera frame resized to 640x480.
* **Inside the file:** downscaling to 160x60, a black-and-white mask of **white** pixels, and conversion of the
  outputs back to dataset units.
* **Output:** `(v, w)`.

The robot uses `v_cmd = v_scale * v` (limited to `0 .. max_linear`) and
`w_cmd = (w_scale * w + w_bias) * v_cmd / w_ref_speed`, so a curve keeps the same radius when the speed
changes. Adjust `v_scale` to drive faster or slower, and `w_scale` for steering (too weak: raise it;
wobbling: lower it; wrong direction: make it negative). The node logs the raw model output and the command
once per second. Because a CNN cannot tell that the track has ended, the node stops the robot when no line
has been visible for 15 frames (`stop_when_line_lost`).

### Training

`notebooks/train.ipynb` trains the network. It needs the dataset in `dataset/` (not in git): `train.csv`,
the `train_images_part_*` folders, and for test scores `validatoin.csv` (spelled that way) with `test_images/`.
It needs `torch`, `numpy`, `pandas`, `matplotlib` and `pillow`, and saves the best checkpoint to
`notebooks/runs/baseline_bw/best.pt`.

The training images show a **red** line, so the notebook masks red pixels; the Gazebo tracks have a **white**
line, so `model.onnx` masks white ones. The notebook does not export ONNX, and the export script is not part
of this project.

Offline scores on the `test_images` set (`simple_circuit`, a track not used for training), measured with a
red-mask export of the same checkpoint:

| Output | Mean absolute error |
|---|---|
| `v` | 0.28 |
| `w` | 0.11 |

These scores say nothing about how well the robot drives in Gazebo, where the line is a different colour and width.

## Live dashboard (Streamlit)

With the simulation running, in a second terminal:

```bash
cd ~/AI/robotic/ros2_ws/src/Line_Maze_Solver
./dashboard/run.sh          # then open http://localhost:8501
```

It shows speed and turn rate (measured and commanded), line status, line error (PID), the camera or
controller overlay, the odometry path, topic rates and a CSV download. It never sends drive commands.

**Changing the track:** pick one under **Track** in the sidebar and press **Apply track**. The dashboard
pauses Gazebo, swaps the floor, moves the robot to the new start and clears the graphs. No relaunch is
needed. The odometry position is not reset, so the path plot continues from the old coordinates.
After adding a new track, rebuild the package and relaunch before selecting it.

The first run creates `~/AI/robotic/ros2_ws/.venv-dashboard` and installs Streamlit. Use the same
`ROS_DOMAIN_ID` as the simulation.

## Cloud link and security (AIoT)

The node `telemetry_publisher.py` (started by the launch file) sends one JSON record per second to an
MQTT broker (for example HiveMQ Cloud, **TLS on port 8883, username/password**) and every 15 s to a
**ThingSpeak** channel over HTTPS (write API key). The dashboard's sidebar has a **Data source**
switch: *Edge (ROS 2)*, *Cloud (MQTT/TLS)* or *Cloud (ThingSpeak)*, and an optional password login.

Settings go in a `.env` file in the package root. Git ignores it; never commit it.

| Key | Meaning |
|---|---|
| `MQTT_HOST` | broker address (default `localhost`) |
| `MQTT_PORT` | broker port (default 8883 with TLS, 1883 without) |
| `MQTT_USE_TLS` | `true` (default) or `false` |
| `MQTT_USERNAME`, `MQTT_PASSWORD` | the robot's broker login |
| `MQTT_CA_FILE` | optional CA certificate |
| `MQTT_BASE_TOPIC` | default `aiot/line_robot` |
| `DASHBOARD_MQTT_USERNAME`, `DASHBOARD_MQTT_PASSWORD` | optional separate (subscribe-only) login for the dashboard |
| `THINGSPEAK_CHANNEL_ID` | channel to read in the dashboard |
| `THINGSPEAK_WRITE_API_KEY` | used by the robot to send |
| `THINGSPEAK_READ_API_KEY` | used by the dashboard for a private channel |
| `DASHBOARD_PASSWORD_HASH` | optional dashboard login |

To make the password hash:

```bash
cd dashboard && python3 -c 'import auth, getpass; print(auth.hash_password(getpass.getpass()))'
```

## Tuning (no rebuild needed)

Every value is a ROS parameter; change it while the robot runs (use decimals for floats):

```bash
ros2 param set /pid_follower kp 1.5            # also ki, kd, max_linear, max_angular, white_threshold, crop_height ...
ros2 param set /cnn_follower w_scale 0.6       # also v_scale, max_linear, w_ref_speed, w_bias, max_angular, stop_when_line_lost ...
ros2 param list /cnn_follower
```

## Camera images

The images are on the topics `camera_sensor/image_raw`, `debug/overlay` (both controllers) and
`debug/binary` (PID): `ros2 run rqt_image_view rqt_image_view`.

## Project structure

```
Line_Maze_Solver/
├── config/default.rviz
├── dashboard/                        Streamlit app (run.sh, app.py, login in auth.py)
├── ground_plane/                     floor model, track textures and tracks.json (start poses)
├── launch/
│   ├── maze_bot_launch.py            everything (choose controller:=cnn|pid)
│   ├── gazebo_launch.py              gz sim, robot spawn, ROS<->gz bridge
│   ├── robot_state_publisher_launch.py
│   └── rviz_launch.py
├── model/model.onnx                  CNN used by cnn_follower.py
├── notebooks/train.ipynb             trains the CNN
├── src/nodes/
│   ├── cnn_follower.py
│   ├── pid_follower.py
│   ├── telemetry_publisher.py        ROS -> cloud MQTT (TLS) + ThingSpeak (HTTPS)
│   └── telemetry_core.py             ROS-free: .env loading, payload, MQTT and ThingSpeak senders
├── urdf/                             robot.urdf.xacro, camera.xacro
├── worlds/line_follower.world
├── CMakeLists.txt
└── package.xml
```

Robot: differential drive, 0.15 x 0.15 x 0.05 m, camera 800x600 at 30 Hz.
Data flow: `Gazebo camera -> ros_gz_bridge -> controller -> /cmd_vel -> ros_gz_bridge -> DiffDrive plugin -> wheels`.

## Credits and licenses

* Simulation package based on [Line_Maze_Solver](https://github.com/rohitjangra7370/Line_Maze_Solver)
  by Rohit Jangra (Apache License 2.0).
* Training data: JdeRobot Follow-Line imitation-learning project (Google Summer of Code 2025,
  Md. Shariar Kabir, `JdeRobot/Follow-Line-Imitation-DL-Models-V1`). Check the data's license before
  redistributing it or a model trained on it.
