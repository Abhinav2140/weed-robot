# Weed detection field robot

A simulated field robot that drives crop rows, finds weeds with a camera and marks them on a map. Built with ROS 2 Jazzy, Gazebo Harmonic and YOLO.

![The robot in the simulated field](docs/images/field.png)

The field is made from real sugar beet photos that the detector never saw in training. Every plant's true position is known, so each run can be scored.

## Results

One full drive over a 6.1 x 3.1 m field, in simulation:

| | Before the wheel fix | After |
|---|---|---|
| Weeds found | 23 of 58 (40 %) | 49 of 59 (83 %) |
| Weed markers correct | 23 of 161 (14 %) | 49 of 67 (73 %) |
| Crops marked as weeds | 6 of 123 (5 %) | 1 of 104 (1 %) |
| Mean position error | 5.6 cm | 0.2 cm |

The first run was driven by keyboard and the second by a fixed route, so part of the change comes from the different drive.

Detector on 772 test photos that were not used in training:

| Class | Precision | Recall | mAP50 |
|---|---|---|---|
| Crop | 0.95 | 0.93 | 0.97 |
| Weed | 0.80 | 0.72 | 0.80 |
| All | 0.88 | 0.83 | 0.88 |

## The bug that marked plants three times

In the first full run the robot marked 525 plants where 181 were in view.

1. **Suspect:** the robot's position was drifting, so it saw the same plant in a "new" place.
2. **Test:** compare the robot's own position with the true one. Each 90° turn put the heading about 9° off, but smooth spins on the spot were nearly exact.
3. **Cause:** the wheels were cylinders. Their contact points with the simulated ground jumped as the wheels rolled.
4. **Fix:** ball-shaped wheel contacts, plus acceleration limits so the wheels do not skid.
5. **Check:** the position error stayed under 1 cm over a full route with turns.

## How it works

1. **Camera:** looks straight down from a 0.75 m mast and sees about 1 x 1 m of ground.
2. **Detector:** YOLO26n finds crops and weeds in each picture.
3. **Projection:** each box centre becomes a point on the ground, using the camera's position.
4. **Merging:** sightings within 6 cm of each other count as one plant.
5. **Decision:** a plant is called a weed only if 70 % of its votes agree. Killing a crop is worse than missing a weed.

![Detections through the robot's camera](docs/images/robot_view.jpg)

The robot also carries a LiDAR and an IMU. The LiDAR was used with slam_toolbox to map a test world:

![SLAM map of the test world](docs/images/slam_map.png)

## Run it

You need Ubuntu 24.04, ROS 2 Jazzy, an NVIDIA GPU and about 25 GB of free space.

```bash
# 1. Packages
sudo apt install ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-slam-toolbox python3-colcon-common-extensions
git clone https://github.com/Abhinav2140/weed-robot.git ~/weed-robot

# 2. Dataset: download PhenoBench-v110.zip from phenobench.org and unzip it into ~/datasets

# 3. Train the detector and build the field
cd ~/weed-robot/detector
python3 -m venv .venv && source .venv/bin/activate
pip install ultralytics
python prepare_phenobench.py --src ~/datasets/PhenoBench --out ~/datasets/weeds_yolo
yolo detect train model=yolo26n.pt data=$HOME/datasets/weeds_yolo/weeds.yaml epochs=50 imgsz=1024 batch=4 project=$PWD/runs name=weeds
python ../scripts/make_field.py --yolo ~/datasets/weeds_yolo --worlds ../ros2_ws/src/weed_robot_description/worlds
deactivate

# 4. Build
source /opt/ros/jazzy/setup.bash
cd ~/weed-robot/ros2_ws && colcon build --symlink-install
```

Then use three terminals:

```bash
# Terminal 1: simulation
source ~/weed-robot/ros2_ws/install/setup.bash
ros2 launch weed_robot_description sim.launch.py

# Terminal 2: weed mapper. Press Ctrl+C when the drive is finished.
source /opt/ros/jazzy/setup.bash
python3 ~/weed-robot/scripts/weed_mapper.py --name my_run

# Terminal 3: drive the field, then score the run
source /opt/ros/jazzy/setup.bash
python3 ~/weed-robot/scripts/drive_field.py
python3 ~/weed-robot/scripts/evaluate.py --name my_run
```

## Limits

- Simulation only. The plants are flat photos, and the wheels are close to perfect, so real position errors will be larger.
- One field and one scored run after the fix. Repeated runs on different fields are the next step.
- 18 of 67 weed markers were wrong. 17 of them did not match a labelled crop and still need to be looked at.
- The robot follows a fixed route using wheel odometry. It does not avoid obstacles yet.

## Next steps

- Find the cause of the wrong markers
- Repeat runs with different fields, light and sensor noise
- Compare wheel odometry with SLAM under realistic wheel slip
- Move the software to a small Raspberry Pi rover

## Credits

- Field photos and labels: [PhenoBench](https://www.phenobench.org) (University of Bonn), CC BY-SA 4.0. Pictures here that show the field are adapted from it and shared under the same licence.
- Detector: [Ultralytics YOLO](https://github.com/ultralytics/ultralytics)
- Built with the help of an AI coding assistant.
