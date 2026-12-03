# Line following robot

A vision-based line-following robot for **ROS 2 + Gazebo (gz sim)**, with an AIoT layer on top. The robot
follows a white line along a road through a small city, using either a **CNN** or a classic **PID**
controller. It sends telemetry over **MQTT with TLS**, and a password-protected **Streamlit dashboard**
shows what it is doing.

![The Gazebo world: the track surrounded by trees, a ring road and buildings](assets/gazebo%20world.png)

## Contents

- [Features](#features)
- [Architecture](#architecture)
- [Requirements](#requirements)
- [Install](#install)
- [Run](#run)
- [Controllers](#controllers)
- [Tracks and world](#tracks-and-world)
- [The CNN model](#the-cnn-model)
- [Data card](#data-card)
- [Training](#training)
- [Model card](#model-card)
- [Live dashboard](#live-dashboard-streamlit)
- [Cloud link and security](#cloud-link-and-security-aiot)
- [Tuning](#tuning-no-rebuild-needed)
- [ROS topics](#ros-topics)
- [The robot](#the-robot)
- [Troubleshooting](#troubleshooting)
- [Project structure](#project-structure)
- [License](#license)

## Features

- Two interchangeable controllers: an ONNX CNN (image to speed and turn rate) and an OpenCV + PID follower
- Two tracks, `long` and `simple`, which can be switched from the dashboard without relaunching
- A city scene with buildings, trees and a ring road
- Safety stops when the line is lost or a frame cannot be processed
- Telemetry over MQTT/TLS with separate logins and per-user topic rights
- A live dashboard with camera view, path, speed and turn-rate graphs and topic health

## Architecture

```mermaid
flowchart LR
    subgraph Sim[Gazebo]
        Cam[Camera]
        Drive[DiffDrive]
    end
    subgraph Edge[ROS 2 nodes]
        Ctl[cnn_follower or pid_follower]
        Tel[telemetry_publisher]
    end
    Broker[(Mosquitto<br/>TLS 8883)]
    Dash[Streamlit dashboard]

    Cam -- camera_sensor/image_raw --> Ctl
    Ctl -- cmd_vel --> Drive
    Drive -- odom --> Tel
    Ctl -- cmd_vel, controller/status --> Tel
    Tel -- MQTT/TLS --> Broker
    Broker -- MQTT/TLS --> Dash
    Edge -. ROS 2 topics, Edge mode .-> Dash
```

Gazebo and ROS 2 are connected by `ros_gz_bridge`.

## Requirements

| Need | Used for |
|---|---|
| Linux with ROS 2 and Gazebo (gz sim), including `ros_gz_sim`, `ros_gz_bridge`, `cv_bridge`, `xacro`, `robot_state_publisher`, `rviz2` | the simulation |
| Python packages `numpy`, `opencv` | both controllers |
| `onnxruntime` | CNN controller |
| `paho-mqtt` | telemetry |
| `mosquitto`, `openssl` | the broker |
| `torch`, `pandas`, `matplotlib`, `pillow` | training only |


## Install

```bash
cd ~/AI/robotic/ros2_ws/src            # your workspace
# git clone https://github.com/mayardelimi/line-following-robot.git Line_Maze_Solver
# put this folder (Line_Maze_Solver) here, then:
pip install --user --break-system-packages onnxruntime     # CNN controller
pip install --user --break-system-packages paho-mqtt       # telemetry over MQTT
cd ~/AI/robotic/ros2_ws
colcon build --packages-select line_maze_solver --symlink-install
source install/setup.bash
```

If you built an older layout of this package before, delete `build/line_maze_solver` and
`install/line_maze_solver` first so no stale files remain.

## Run

```bash
ros2 launch line_maze_solver maze_bot_launch.py                    # CNN controller, "long" track
ros2 launch line_maze_solver maze_bot_launch.py controller:=pid    # PID controller
ros2 launch line_maze_solver maze_bot_launch.py track:=simple
ros2 launch line_maze_solver maze_bot_launch.py use_rviz:=false telemetry:=false
```

| Launch argument | Values | Default |
|---|---|---|
| `controller` | `cnn`, `pid` | `cnn` |
| `track` | see [Tracks](#tracks) | `long` |
| `use_rviz` | `true`, `false` | `true` |
| `telemetry` | `true`, `false` | `true` |

To drive with another ONNX file, start a launch with a `controller` value that matches neither node, then
run the follower yourself:

```bash
ros2 launch line_maze_solver maze_bot_launch.py controller:=none
ros2 run line_maze_solver cnn_follower.py --ros-args -p model_path:=/path/to/other.onnx     # second terminal
```

### Quick start

| Terminal | Command | Needed for |
|---|---|---|
| 1 | `mosquitto -c broker/mosquitto.conf -v` (from the package folder) | telemetry, see [setup](#broker-setup-on-linux-ubuntu) |
| 2 | `ros2 launch line_maze_solver maze_bot_launch.py` | simulation and controller |
| 3 | `./dashboard/run.sh` (from the package folder) | dashboard |

Without a broker, add `telemetry:=false` and skip terminal 1. The dashboard still needs
`DASHBOARD_PASSWORD_HASH` in [`.env`](#env).

## Controllers

| | CNN (default) | PID |
|---|---|---|
| File | `src/nodes/cnn_follower.py` | `src/nodes/pid_follower.py` |
| Input | bottom half of the camera frame | bottom rows of the frame resized to 320 px wide |
| Method | ONNX network gives `(v, w)` | threshold, largest blob, centroid, PID on the offset |
| Max speed / turn rate | 0.8 m/s / 1.6 rad/s | 0.8 m/s / 1.6 rad/s |
| When the line is lost | stops after 15 frames without a line | keeps the last command for 15 frames, then stops |
| Debug images | `debug/overlay` | `debug/overlay`, `debug/binary` |

The PID error is the horizontal offset of the line from the image centre, scaled to -1..1 and averaged over
3 frames. The turn rate is `-(kp*e + ki*sum(e) + kd*de)` with `kp=3.2`, `ki=0`, `kd=0.5`, and the speed
drops as the error grows, down to 30 % of the maximum.


## Tracks and world

| `track:=` | Texture | Description |
|---|---|---|
| `long` | `track_long.png` | the long track with wide, rounded corners |
| `simple` | `track_simple.png` | thicker line with tight corners and one long curve |

Textures are in `ground_plane/materials/textures/`; names and start poses are in `ground_plane/tracks.json`.
To add a track, put a texture of the 40 x 40 m floor in that folder, add an entry to `tracks.json` and rebuild.

The scenery is visual only (no collisions). `urdf/tools/make_city_scenery.py` generates the surroundings and
`urdf/tools/make_city_tracks.py` turns a track texture into a road with sidewalks, grass, buildings and trees.

## The CNN model

`model/model.onnx` is the network used by default. Its data, training and results are described below.

### Interface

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

## Data card

![A training frame: a red line on a dark road between two walls](assets/dataset_sample.png)

| Item | Description |
|---|---|
| Content | front-camera frames of a simulated robot on a red line, each labelled with `v` and `w` |
| Image format | 640x480 RGB PNG |
| Training file | `train.csv`: 45,000 frames, images in `train_images_part_01` to `05` |
| Test file | `validatoin.csv` (spelled that way): 9,755 frames, images in `test_images/` |
| Columns | `image` (path), `v` (speed), `w` (turn rate), in dataset units |
| Size on disk | about 8.7 GB; not stored in git |
| Source and license | not recorded in this project; add them before sharing the data or the model |

### Tracks

| Circuit | Frames | Used for |
|---|---|---|
| `montreal_circuit` | 20,705 | training and validation |
| `montmelo_circuit` | 13,356 | training and validation |
| `nurburgring_circuit` | 10,939 | training and validation |
| `simple_circuit` | 9,755 | test only |

Each circuit covers roughly 30 minutes, going by the timestamps in the file names.

### Labels

| | `v` train | `v` test | `w` train | `w` test |
|---|---|---|---|---|
| Mean | 5.23 | 4.89 | -0.005 | -0.002 |
| Standard deviation | 1.18 | 1.08 | 0.39 | 0.46 |
| Minimum / maximum | 4.0 / 7.0 | 4.0 / 7.0 | -2.50 / 2.50 | -1.62 / 1.81 |

| Driving situation | Training frames | Test frames |
|---|---|---|
| Straight, `abs(w) <= 0.1` | 60.8 % | 31.0 % |
| Turn, `0.1 < abs(w) <= 0.5` | 26.6 % | 45.4 % |
| Sharp, `abs(w) > 0.5` | 12.7 % | 23.6 % |

Left and right turns are balanced (18.8 % and 20.4 % of training frames have `w` above 0.1 or below -0.1).

### Known limits of the data

* Most training frames are straight driving, while the test track has far more turning.
* The line is **red**, but the line in this project's Gazebo world is **white**.
* The scenery (plain walls and sky) differs from the city world.
* Neighbouring frames are almost identical, about 0.02 s apart, so a random frame split would leak data.

## Training

`notebooks/train.ipynb` trains the network. Put the dataset in `dataset/`, then run the cells in order. It
needs `torch`, `numpy`, `pandas`, `matplotlib` and `pillow`; a GPU is used if available.

### Preprocessing

1. Resize the frame to 640x480 and keep the bottom 240 rows.
2. Downscale to 160x60.
3. Make a binary mask: a pixel is line if red exceeds both green and blue by more than 40.
4. Standardise `v` and `w` with the training mean and standard deviation, so both weigh the same.

The processed images are cached, so only the first run is slow.

### Split

Whole 10-second blocks go to either side, with about 15 % of the blocks of each circuit used for
validation: **38,146 training** and **6,854 validation** frames. `simple_circuit` is kept for testing.

### Network

| Layer | Details |
|---|---|
| Input | 1 x 60 x 160 mask |
| Convolution 1 | 24 filters, 5x5, stride 2, batch norm, ReLU |
| Convolution 2 | 36 filters, 5x5, stride 2, batch norm, ReLU |
| Convolution 3 | 48 filters, 3x3, stride 2, batch norm, ReLU |
| Convolution 4 | 64 filters, 3x3, stride 2, batch norm, ReLU |
| Dense | 1024 to 100, ReLU, dropout 0.2 |
| Output | 100 to 2 (`v`, `w`) |

168,618 parameters.

### Settings

| Setting | Value |
|---|---|
| Loss | mean squared error on standardised targets |
| Optimiser | Adam, learning rate 0.001 |
| Scheduler | halve the learning rate when validation loss stalls (patience 3) |
| Batch size | 128 |
| Epochs | up to 40, early stopping after 8 without improvement |
| Seed | 42 |

### Learning curve

![Training and validation loss over 10 epochs](assets/training_loss.png)

The best checkpoint is from **epoch 2**; training stopped at epoch 10. After epoch 2 the training loss keeps
falling while the validation loss does not, so the network starts to overfit very early.

The notebook saves the best checkpoint, metrics and plots to `notebooks/runs/baseline_bw/`. It does not
export ONNX, and the export script is not part of this project.

## Model card

### Results

| Set | Frames | `v` MAE | `v` R² | `w` MAE | `w` R² |
|---|---|---|---|---|---|
| Validation (training circuits) | 6,854 | 0.26 | 0.88 | 0.07 | 0.85 |
| Test (`simple_circuit`) | 9,755 | 0.28 | 0.84 | 0.11 | 0.89 |
| Baseline on test: always predict the training mean | 9,755 | 1.05 | -0.09 | 0.32 | 0.00 |

Share of frames predicted correctly:

| Measure | Validation | Test |
|---|---|---|
| `v` within 0.25 | 71.9 % | 64.4 % |
| `w` within 0.10 | 78.1 % | 57.9 % |
| Left / straight / right | 86.5 % | 79.7 % |

By driving situation on the test set:

| Situation | `v` MAE | `w` MAE | `w` within 0.10 | Left / straight / right |
|---|---|---|---|---|
| Straight | 0.18 | 0.06 | 78.4 % | 85.9 % |
| Turn | 0.39 | 0.11 | 55.5 % | 64.9 % |
| Sharp | 0.21 | 0.17 | 35.9 % | 99.8 % |

![True and predicted v and w on the test set](assets/test_predictions.png)

### Use and limits

* **Intended use:** line following in this Gazebo simulation, for study and demonstration.
* **Not intended for:** real vehicles or any safety-critical use.
* **Domain gap:** the scores come from red-line images, measured with a red-mask export of the checkpoint.
  `model.onnx` masks white instead. The scores do not show how well the robot drives in Gazebo.
* **Weak spots:** in sharp turns the direction is almost always right, but the amount of turning is less precise.

### Second model

`model/model2.onnx` (about 43 MB, 5 convolution and 4 linear layers) has the same input and output shapes.
Its training data, training code and scores are not part of this project, so the cards above do not cover
it. Try it with the `model_path` parameter as shown under [Run](#run).

## Live dashboard (Streamlit)

With the simulation running, in a second terminal:

```bash
cd ~/AI/robotic/ros2_ws/src/Line_Maze_Solver
./dashboard/run.sh          # then open http://localhost:8501
```

### Sign in

![Dashboard sign-in page](assets/login.png)

The password is checked against a salted PBKDF2-SHA256 hash; see [`.env`](#env) for how to create it.

### Live view

![Dashboard with speed, turn rate, line state, controller, camera overlay and odometry path](assets/dashboard1.png)

The top cards show measured and commanded speed and turn rate, the line state and the active controller.
Below are the camera image (the blue box is the region the controller uses) and the path from odometry.

### Graphs and topics

![Speed and turn-rate graphs and the table of ROS topics with their rates](assets/dashboard2.png)

Measured and commanded values are plotted over the chosen time window. The topic table shows what is
arriving, how often and from which node. **Data table** at the bottom holds the records.

### Sidebar

| Setting | What it does |
|---|---|
| Data source | *Edge (ROS 2)* reads ROS directly; *Broker (MQTT/TLS)* shows what came through the broker, with the delay |
| Track | pick a track and press **Apply track** |
| Time window | 30 s, 1 min, 5 min or 10 min |
| Camera image | controller overlay or raw camera |
| Refresh every | update interval |
| Pause, Clear history, Sign out | |

The dashboard never sends drive commands. **Apply track** does change the simulation: it pauses Gazebo,
swaps the floor, moves the robot to the new start and clears the graphs. The odometry position is not reset,
so the path plot continues from the old coordinates. After adding a new track, rebuild and relaunch before
selecting it.

The first run creates `~/AI/robotic/ros2_ws/.venv-dashboard` and installs Streamlit. Use the same
`ROS_DOMAIN_ID` as the simulation.

## Cloud link and security (AIoT)

The node `telemetry_publisher.py` (started by the launch file) publishes one JSON record per second to a
**Mosquitto MQTT broker over TLS (port 8883) with a username and password**:

* `aiot/line_robot/<robot_id>/telemetry`: the record (speed, turn rate, position, commands, line status, mode)
* `aiot/line_robot/<robot_id>/status`: retained `online` / `offline` (MQTT last will, so a crash shows up)

The dashboard subscribes with its own read-only login. Its sidebar has a **Data source** switch:
*Edge (ROS 2)* reads ROS directly, *Broker (MQTT/TLS)* shows what came through the broker, with the
robot → broker → dashboard delay. The dashboard asks for a password before it shows anything.

Security: TLS 1.2+ with the server certificate checked against the project's own CA (an unknown
certificate is refused); no anonymous access and no plain port 1883; per-user rights in `broker/acl` (the
robot may only publish, the dashboard may only read); secrets in the git-ignored `.env`; dashboard password
stored as a salted PBKDF2 hash.

### Telemetry record

| Field | Meaning |
|---|---|
| `schema`, `robot_id`, `ts` | record version, robot name, Unix time |
| `mode` | `cnn`, `pid` or `unknown` |
| `linear_speed`, `turn_rate`, `x`, `y` | from odometry |
| `cmd_linear`, `cmd_angular` | last drive command |
| `line_lost`, `lost_frames`, `stopped` | line and stop state |
| `line_error` | line offset (PID only) |
| `controller_alive` | whether a controller status is being received |

### Broker setup on Linux (Ubuntu)

Run everything from the package folder (`cd ~/AI/robotic/ros2_ws/src/Line_Maze_Solver`).

```bash
sudo apt install mosquitto mosquitto-clients openssl
./broker/make_certs.sh                                  # add your IP if other computers connect: ./broker/make_certs.sh 192.168.1.20
mosquitto_passwd -c broker/passwd robot                 # choose the robot's password
mosquitto_passwd broker/passwd dashboard                # choose the dashboard's password
chmod 600 broker/passwd
nano .env                                               # fill it in (below)
mosquitto -c broker/mosquitto.conf -v                   # keep this terminal open
```

The apt package also starts a system Mosquitto on port 1883 (localhost only); it does not interfere.
Stop it with `sudo systemctl disable --now mosquitto` if you prefer.

### Broker setup on Windows

1. Install Mosquitto from <https://mosquitto.org/download/> (64-bit installer). Install
   [Git for Windows](https://git-scm.com/download/win) for Git Bash, which includes `openssl`.
2. In **Git Bash**, in the package folder: `./broker/make_certs.sh <the Windows PC's IP address>`.
3. In **Command Prompt**, in the package folder:
   ```bat
   "C:\Program Files\mosquitto\mosquitto_passwd.exe" -c broker\passwd robot
   "C:\Program Files\mosquitto\mosquitto_passwd.exe" broker\passwd dashboard
   "C:\Program Files\mosquitto\mosquitto.exe" -c broker\mosquitto.conf -v
   ```
4. For the robot (in Linux/WSL or a VM) to reach it: in `broker/mosquitto.conf` change
   `listener 8883 127.0.0.1` to `listener 8883`, and allow TCP port 8883 in Windows Defender Firewall.
   On the robot side use `MQTT_HOST=<the Windows PC's IP>` and a copy of `broker/certs/ca.crt`.

### `.env`

Create `.env` in the package folder with these keys. Git ignores it; never commit it.

| Key | Value |
|---|---|
| `MQTT_HOST` | `localhost`, or the broker computer's IP address |
| `MQTT_PORT` | `8883` |
| `MQTT_CA_FILE` | full path to `broker/certs/ca.crt` (printed by `make_certs.sh`) |
| `MQTT_USERNAME`, `MQTT_PASSWORD` | `robot` and the password you chose |
| `DASHBOARD_MQTT_USERNAME`, `DASHBOARD_MQTT_PASSWORD` | `dashboard` and the password you chose |
| `DASHBOARD_PASSWORD_HASH` | the dashboard's web login, see below (required) |

```bash
MQTT_HOST=localhost
MQTT_PORT=8883
MQTT_CA_FILE=/home/<you>/AI/robotic/ros2_ws/src/Line_Maze_Solver/broker/certs/ca.crt
MQTT_USERNAME=robot
MQTT_PASSWORD=<robot password>
DASHBOARD_MQTT_USERNAME=dashboard
DASHBOARD_MQTT_PASSWORD=<dashboard password>
DASHBOARD_PASSWORD_HASH='pbkdf2_sha256$310000$...'
```

Check the link while the simulation runs (password = the dashboard's):

```bash
mosquitto_sub -h localhost -p 8883 --cafile broker/certs/ca.crt -u dashboard -P '<password>' -t 'aiot/line_robot/#' -v
```

On start the telemetry node logs `MQTT broker localhost:8883 (TLS on, user robot)` and then
`MQTT connected, publishing on aiot/line_robot/maze_bot_01/telemetry`.

To make the dashboard password hash (paste the printed value after `DASHBOARD_PASSWORD_HASH=`):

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

## ROS topics

| Topic | Type | Published by |
|---|---|---|
| `/camera_sensor/image_raw` | `sensor_msgs/Image` | Gazebo (bridge) |
| `/cmd_vel` | `geometry_msgs/Twist` | active controller |
| `/odom`, `/tf` | `nav_msgs/Odometry`, `tf2_msgs/TFMessage` | Gazebo (bridge) |
| `/joint_states`, `/clock` | `sensor_msgs/JointState`, `rosgraph_msgs/Clock` | Gazebo (bridge) |
| `/controller/status` | `std_msgs/String` (JSON) | active controller |
| `/debug/overlay` | `sensor_msgs/Image` | active controller |
| `/debug/binary` | `sensor_msgs/Image` | PID controller |

View images with `ros2 run rqt_image_view rqt_image_view`.

## The robot

> **Work in progress:** the robot is being changed from a small box into a car. `urdf/robot.urdf.xacro`
> already describes the car, but its body meshes in `urdf/meshes/` have not been generated yet, because
> `urdf/tools/make_car_meshes.py` currently fails. The screenshots on this page were taken before the change.

| Property | Car design |
|---|---|
| Drive | differential drive on the front wheels; the rear wheels slide |
| Wheel radius / separation | 0.09 m / 0.46 m |
| Camera | 800x600 at 30 Hz, horizontal field of view 2.047 rad, tilted 0.3 rad down |
| Camera position | unchanged from the box robot, so the controllers keep the same viewpoint |

## Troubleshooting

| Symptom | Check |
|---|---|
| `CNN model not found` or `onnxruntime is not installed` | install `onnxruntime`; check `model/model.onnx` exists |
| Robot does not move | is a line visible in `debug/overlay`? is a controller running (`controller:=cnn` or `pid`)? |
| Robot wobbles or turns too little (CNN) | lower or raise `w_scale` |
| Dashboard shows no data | same `ROS_DOMAIN_ID` as the simulation; in Broker mode, is Mosquitto running? |
| MQTT does not connect | `.env` values, `MQTT_CA_FILE` path, certificate made for the broker's IP |
| Changes to files have no effect | rebuild with `colcon build`; remove old `build/` and `install/` folders for this package |

## Project structure

```
Line_Maze_Solver/
├── assets/                     screenshots used in this readme
├── broker/                     Mosquitto config, access rules (acl), make_certs.sh
├── city_scenery/               surroundings of the track
├── config/default.rviz
├── dashboard/                  Streamlit app (run.sh, app.py, login in auth.py)
├── ground_plane/               floor model, track textures, tracks.json (start poses)
├── launch/
│   ├── maze_bot_launch.py      everything (choose controller:=cnn|pid)
│   ├── gazebo_launch.py        gz sim, robot spawn, ROS<->gz bridge
│   ├── robot_state_publisher_launch.py
│   └── rviz_launch.py
├── model/                      model.onnx (used by default), model2.onnx
├── notebooks/train.ipynb       trains the CNN
├── src/nodes/
│   ├── cnn_follower.py
│   ├── pid_follower.py
│   ├── telemetry_publisher.py  ROS -> Mosquitto over MQTT/TLS
│   └── telemetry_core.py       ROS-free: .env loading, payload, MQTT sender
├── urdf/                       robot.urdf.xacro, camera.xacro, tools/ (generators)
├── worlds/line_follower.world
├── CMakeLists.txt
└── package.xml
```

## License

Apache-2.0, as declared in `package.xml`.
