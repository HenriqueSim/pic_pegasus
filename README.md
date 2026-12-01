# Pegasus

**Pegasus** is a quasi open-source Guidance, Navigation and Control (GNC) software package for controlling autonomous drones using ROS 2. 
It is designed to be used with the PX4 flight stack, but open enough to be used with other flight stacks as well. It is mainly written in C++ and Python.

<p align = "center">
  <a href="https://youtu.be/_11OCFwf_GE" target="_blank"><img src="docs/_static/formation.gif" alt="Pegasus GNC gif"/></a>
</p>

This work is part of the **Pegasus Project**, a semi-personal side project started by Marcelo Jacinto with the end-goal of supporting experimental validation of his Ph.D. It provides:

- A set of ROS 2 nodes with a modular state machine;

- A CAD model for a 3D printed drone used in the project;

- An interface with PX4 and Pegasus Simulator and Gazebo Classic for 3D simulations;

This project is provided as is, with no warranty or support. It is intended to be used as a reference for other researchers and developers in the field of control and robotics. It may **NOT**
be used for commercial purposes or military applications without the explicit consent from the project founder.

## Through-Window Mode

This fork adds a **`ThroughWindowMode`** to the autopilot: an aggressive manoeuvre in which the drone flies through a narrow, **tilted** window. Getting through means flying a trajectory that brings the vehicle to the window plane with its attitude matched to the window's tilt.

Main components:

- **Polynomial trajectory**: an order-11 polynomial per axis built from position, velocity and acceleration constraints at the start, the window crossing and the end of the manoeuvre (see `pegasus/config/polynomial_trajectory.yaml`).
- **Yaw-less controller**: a geometric position/attitude controller that tracks the trajectory's flat outputs (acceleration and jerk feed-forward) without tracking a yaw reference (`autopilot_controllers/yawless_controller`).
- **Delay compensation (optional)**: a predictive layer that keeps the last control actions in a queue and integrates the rigid-body dynamics forward (RK4) to make up for actuation delay (`autopilot.predictive_control.*` parameters).
- **ROS 2 service** `autopilot/set_window` (`pegasus_msgs/srv/ThroughWindow`) to set the window position `[x, y, z]` (m) and the window normal angle (deg).

The mode can be entered from `WaypointMode` and returns to `HoldMode` when the manoeuvre ends. The source is in `pegasus_autopilot/autopilot_modes/src/mode_through_window.cpp`.

### Simulation

<p align="center">
  <img src="docs/_static/through_window/simulation_window.png" alt="Simulated arena with tilted windows" width="700"/>
</p>

### Real flight

The drone (green circle) approaches, flies through the tilted window and recovers on the other side:

<p align="center">
  <img src="docs/_static/through_window/real_flight_sequence.webp" alt="Real flight through a tilted window, frame sequence" width="100%"/>
</p>

### Video

<!-- Replace VIDEO_LINK below with the YouTube link, or paste a GitHub user-attachments video URL on its own line. -->
<p align="center">
  <a href="VIDEO_LINK" target="_blank"><img src="docs/_static/through_window/real_flight_sequence.webp" alt="Watch the through-window flight video" width="100%"/></a>
</p>

## Documentation

The documentation for this project is available at [https://pegasusresearch.github.io/pegasus/](https://pegasusresearch.github.io/pegasus/).

## Citation

While an article for the Pegasus GNC project is not publicly available yet, if you find ``Pegasus GNC`` useful in your academic work, please cite the "second most adequate paper":
```
@INPROCEEDINGS{10556959,
  author={Jacinto, Marcelo and Pinto, João and Patrikar, Jay and Keller, John and Cunha, Rita and Scherer, Sebastian and Pascoal, António},
  booktitle={2024 International Conference on Unmanned Aircraft Systems (ICUAS)}, 
  title={Pegasus Simulator: An Isaac Sim Framework for Multiple Aerial Vehicles Simulation}, 
  year={2024},
  volume={},
  number={},
  pages={917-922},
  keywords={Simulation;Robot sensing systems;Real-time systems;Sensor systems;Sensors;Task analysis},
  doi={10.1109/ICUAS60882.2024.10556959}
}
```

## Main Developer Team

This simulation framework is an open-source effort, started by me, Marcelo Jacinto in January/2023. It is a tool that was created with the original purpose of serving my Ph.D. workplan for the next 4 years, which means that you can expect this repository to be mantained, hopefully at least until 2027.

* Project Founder
	* [Marcelo Jacinto](https://github.com/MarceloJacinto), under the supervision of <u>Prof. Rita Cunha</u> (IST/ISR-Lisbon)
* Architecture
  * [Marcelo Jacinto](https://github.com/MarceloJacinto)
  * [João Pinto](https://github.com/jschpinto)
* CAD Model
  * [Marcelo Jacinto](https://github.com/MarceloJacinto)
* Documentation
  * [Marcelo Jacinto](https://github.com/MarceloJacinto)
  * [João Pinto](https://github.com/jschpinto)
  * [Pedro Trindade](https://scholar.google.com/citations?hl=pt-PT&user=eFG-wQ0AAAAJ)

As the author of this work, I would like to thank the support of the following coleagues and friends (in no particular order) during the development and testing of this project.
[Pedro Trindade](https://scholar.google.com/citations?hl=pt-PT&user=eFG-wQ0AAAAJ), [João Pinto](https://github.com/jschpinto), [Gil Serrano](https://github.com/GilSerrano), [Jose Gomes](https://scholar.google.com/citations?hl=pt-PT&user=PECAagsAAAAJ), Pedro Santos and Joao Lehodey. Not only have you made this project possible, but also crashing drones an enjoyable experience! Checkout their work and contributions in the field of control and robotics.

 
## Project Sponsors
The work developed by Marcelo Jacinto and João Pinto was supported by Ph.D. grants funded by Fundação para a Ciência e Tecnologia (FCT).

<p float="left" align="center">
  <img src="docs/_static/logo_isr.png" width="200" align="center"/> 
  <img src="docs/_static/larsys_logo.png" width="200" align="center"/> 
  <img src="docs/_static/ist_logo.png" width="200" align="center"/> 
  <img src="docs/_static/logo_fct.png" width="200" align="center"/> 
</p>