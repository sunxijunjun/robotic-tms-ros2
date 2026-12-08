# Robotic TMS: ROS 2 Robot-Assisted Transcranial Magnetic Stimulation with UR10e and Force Control

ROS 2 Jazzy software for robot-assisted Transcranial Magnetic Stimulation (TMS), also called robotic TMS or TMS robot coil positioning. A UR10e arm carries the TMS coil to a target pose on the head. A Robotiq FT-300S force torque sensor keeps contact force in a set band during treatment. A behaviour tree runs the session, and a Qt control panel shows the camera view, RViz, and the tree state.

![TMS robot demo, 8x speed](docs/media/tms_robot_demo.gif)

The GIF plays the demo at 8x speed. The full 3 min 23 s recording is in [docs/media/tms_robot.mp4](docs/media/tms_robot.mp4).

The demo shows one session in order:

1. Launch of the UI and the robot software.
2. Move to the "Above Head" pose.
3. Move to the target pose from the camera.
4. Start of contact treatment.
5. Auto holding treatment under force control.
6. Retract after the treatment timer ends.

## Packages

| Package | Purpose |
| --- | --- |
| `tms_robot_bringup` | Launch files, the demo operator node, the TCP pose publisher, and the desktop shortcut |
| `tms_robot_control` | Behaviour tree executor and the tree files in `tree/` |
| `tms_robot_ui` | Qt control panel with embedded RViz, AI camera view, and behaviour tree monitor |
| `tms_robot_description` | Robot cell description |
| `tms_robot_hardware` | UR robot hardware interface and calibration files |
| `tms_robot_moveit_config` | MoveIt configuration for the robot cell |
| `tms_robot_interfaces` | Messages, services, and actions for the system |
| `rq_fts_ros2_driver` | Robotiq force torque sensor driver, ported from the [ROS 1 Robotiq driver](https://github.com/ros-industrial/robotiq) |
| `uc4_adc_driver` | Driver for the UC4 analog to digital converter |

## Build

```bash
git clone https://github.com/sunxijunjun/robotic-tms-ros2.git ~/tms_ws
cd ~/tms_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

Hardware setup steps for the serial devices and the desktop shortcut are in [tms_robot_bringup/README.md](src/tms_robot/tms_robot_bringup/README.md).

Full system on real hardware:

```bash
ros2 launch tms_robot_bringup all.launch.py robot_ip:=192.168.0.2
```

Full system with mock hardware:

```bash
ros2 launch tms_robot_bringup all.launch.py use_mock_hardware:=true
```

Single parts of the system start with the `*_only.launch.py` files in `tms_robot_bringup/launch`, for example `fts_only.launch.py` or `ui_only.launch.py`.

The desktop script `run_all_launch.sh` stops any earlier stack before a new start. The script writes one time-stamped log per session to `~/tms_session_logs`.

A failure log `failures_<time>.log` is written next to each session log. It holds only errors, crashes, Python tracebacks, robot safety events, UR driver faults, and failed motions. Repeated messages are collapsed, and a summary with repeat counts is added at the end. The workspace commit is recorded in the header. This file should be read first and attached to bug reports. An older session log can be filtered the same way:

```bash
src/tms_robot/tms_robot_bringup/desktop/failure_filter.sh ~/tms_session_logs/session_<time>.log
```

The camera target pipeline is not part of this repository. `run_all_launch_with_camera.sh` expects the pipeline in `~/Documents/TMS/local_codes/camera_ros2_topic`.

## Robot PC setup and sync

The robot PC runs a native install. The Docker image is no longer used. The robot PC is set up once with:

```bash
git clone https://github.com/sunxijunjun/robotic-tms-ros2.git ~/tms_ws
bash ~/tms_ws/setup/setup_lab_pc.sh
```

The script installs the same ROS packages (dated snapshot) and Python package versions as the former Docker image. It also clones the private camera repository `ROBOTMS_Vision` with a read-only deploy key, builds the workspace, and creates the desktop icon. On the first run the script prints the deploy key, which has to be added on GitHub before the script is run again.

Code flows in one direction only: dev PC, then GitHub, then robot PC. Code is never edited on the robot PC. Data flows back with `rsync`. From the dev PC (SSH host alias `tmslab`):

```bash
./lab.sh status   # commits on the robot PC, robot stack state, last failure log
./lab.sh deploy   # git pull both repositories and rebuild; refused while the robot stack runs
./lab.sh pull     # copy logs and calibration results to ~/tms_lab_data
```

## Hand-eye calibration (developer task)

The wrist camera (D405) is calibrated against the flange by the `hand_eye_calibration` task. The task is shown in the UI task list when "Show developer tasks" is checked. A confirmation dialog lists the preparation steps before the robot moves.

The task is a ROS 2 port of the dev script `find_keypoints/0_5_calibrate_hand_eye.py`. The same waypoints and AX=XB solve are used. A ChArUco board replaces the single AprilTag, because its 70 corners give a more accurate pose and still work when the board is partly out of view. The motions are planned by MoveIt as collision-checked Cartesian paths, so the robot stays under ROS control. Waypoints that cannot be reached without collision are skipped. The flange pose is read from TF, so the pendant TCP setting does not matter.

The camera pipeline is paused during calibration and restarted afterwards. The result is written to `~/Documents/TMS/local_codes/find_keypoints/calibration/T_tcp_cam.npy`, and the previous file is backed up. A report `calib_report_<time>.md` is written next to it. "Cancel Task" stops the robot and aborts the calibration. Nothing is saved if fewer than 8 poses were captured.

The board is `src/tms_robot/tms_robot_bringup/calibration_target/charuco_260x200_8x11_20_15_DICT_5X5.pdf` (11 x 8 squares, 20 mm squares, 15 mm markers). It should be printed at 100% scale on matte paper and glued flat onto a rigid plate. The width of 10 squares should be measured with calipers, and `SQUARE_M` at the top of `tms_robot_bringup/hand_eye_calibration.py` should be set to that width divided by 10. The board must be fixed to the table during the whole run. OpenCV 4.7 or newer is required.

## Helper scripts

The scripts in the workspace root call MoveIt services only and do not move the robot.

- `capture_ready.py` computes a new "ready" pose 0.40 m above the current TCP pose.
- `plan_check.py` plans the `move_arm_ready` legs and prints the TCP distance to the head along the path.
- `retract_check.py` computes the 0.10 m retract path along TCP Z and checks the joint path for configuration jumps.

## Authors

- Koh Keng Huat, Industrial Centre, The Hong Kong Polytechnic University
- Sun Xijun, Industrial Centre, The Hong Kong Polytechnic University

The force torque sensor driver in `rq_fts_ros2_driver` comes from the [ROS 1 Robotiq driver](https://github.com/ros-industrial/robotiq) and its ROS 2 port. The original authors and licenses of that driver are kept.

## Citation

No paper on this project has been published yet. To cite the software, use the "Cite this repository" button on GitHub or the metadata in [CITATION.cff](CITATION.cff):

```bibtex
@software{koh_sun_robotic_tms_2026,
  author = {Koh, Keng Huat and Sun, Xijun},
  title  = {{Robotic TMS: ROS 2 Robot-Assisted Transcranial Magnetic Stimulation}},
  year   = {2026},
  url    = {https://github.com/sunxijunjun/robotic-tms-ros2}
}
```

## License

The software is released under the [PolyForm Noncommercial License 1.0.0](LICENSE) for academic, research, teaching, and other noncommercial use. Commercial use is not permitted without written permission from the authors. The `tms_robot` packages and `uc4_adc_driver` carry the same license.

The Robotiq driver in `rq_fts_ros2_driver` is not covered by the PolyForm license. That driver keeps its original BSD license from ROS-Industrial (see [NOTICE](NOTICE)).
