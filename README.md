# OpenManipulator-X with ROS 2

A WPI RBE 500 team project using a physical four-joint ROBOTIS OpenManipulator-X. It covers forward and inverse kinematics, Jacobian-based Cartesian velocity control, and effort-mode proportional-derivative control of joint 4.

[Hardware walkthrough](docs/portfolio/openmanipulator-demo.mp4) · [Joint 4 response plot](docs/portfolio/openmanipulator-response.webp) · [Kinematics report](RBE500_Team6_Part1_report.pdf) · [Control report](Team6_report_pt2.pdf)

The walkthrough uses the repository's recorded Y-axis hardware demo. The end-effector trace comes from the saved ROS log and is displayed independently of the edited footage. The joint 4 plot uses degrees for both reference and measured position.

## Reproduce the plots without hardware

```sh
python -m pip install matplotlib numpy
python plot_recorded_runs.py --output-dir plots
```

The script reads the two tracked CSV files and produces the end-effector position and joint 4 response plots. The zero reference before the first command is the recorder's initial value.

## ROS 2 workspace

Use a Linux ROS 2 workspace with the matched ROBOTIS controller and message packages available. The archived project files do not record the ROS 2 distribution used during the hardware runs. Source your ROS 2 environment, place this checkout under the workspace's `src/`, and check dependencies before building:

```sh
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to rbe_500_t6 pd_control
source install/setup.bash
```

The Cartesian experiment uses the ROBOTIS joint-path service, the `vel_kinematics_srv` node, and the `incremental_joint_controller_node` in `rbe_500_t6`. The `fk_node` and `ee_pose_recorder` record end-effector coordinates. The separate `pd_control` package uses a direct Dynamixel interface for the joint 4 experiment. See the linked reports for the bench configuration and recorded results. Confirm the serial interface, motor ID, controller configuration, and workspace before attempting a hardware run.

## Team

Eda Guven, Griffin Huneke, Mobeen Hameed, and Elliot Reese. The reports describe the team's experiment setup, methods, and results. The archived team coursework includes work by all contributors.
