# Quadrotor Trajectory Tracking and Geometric Control

This repository contains the aerial-vehicle work developed as part of the 2nd Cycle Integrated Project **"Cooperative Motion Control of Aerial and Marine Vehicles for Environmental Applications"** at Instituto Superior Técnico.

The long-term project targets cooperative operation between an unmanned aerial vehicle (UAV) and an unmanned surface vehicle (USV). The work documented here focuses on the **aerial subsystem**: modelling a quadrotor, generating dynamically feasible trajectories with prescribed attitude constraints, implementing a geometric tracking controller in the Pegasus ROS 2 autopilot pipeline, and validating the framework in simulation and laboratory flight.

> **Scope:** This repository documents the quadrotor control and trajectory-generation work. The USV identification and the cooperative UAV–USV control layer are outside the scope of the work completed so far.

## Project visualization

Click the preview below to watch a short visualization of the project:



## Main contributions

### 1. Quadrotor modelling and parameter identification

A control-oriented model was developed for the **Holybro Kopis CineWhoop (3-inch class)**. The work included:

- An inertia-identification workflow based on commanded attitude steps, motor outputs, reconstructed control moments, and angular-acceleration measurements.
- Validation of the identification method in Gazebo SITL against the simulator's known inertia.
- Identification of a per-axis linear drag model from simulation data, matching the aerodynamic effect represented in the PX4/Gazebo simulation setup.

The drag coefficients are specific to the simulator; they should not be interpreted as a complete aerodynamic model of the physical drone. The real vehicle exhibits additional, approximately quadratic drag effects that become relevant during aggressive flight.

### 2. Geometric, reduced-attitude motion controller

A cascaded controller was implemented on the quadrotor configuration space, combining:

- A translational proportional-derivative loop with acceleration, gravity, and drag feedforward, producing the required thrust magnitude and thrust direction.
- A **reduced-attitude (yaw-free) geometric inner loop** that aligns the vehicle's thrust axis with the desired direction while leaving yaw unconstrained.
- Jerk-based feedforward to track changes in the desired thrust direction during fast manoeuvres.

The controller sends thrust and body-rate references to the autopilot's high-rate inner-loop controller. The design is intended to prioritise the attitude component that directly determines translational acceleration and clearance through narrow openings.

### 3. Flatness-based trajectory optimisation

An offline trajectory generator was developed in Python using **CasADi** and the **IPOPT** nonlinear optimiser. It uses polynomial trajectories (degree 11 in the reported experiments) and minimises integrated squared snap, subject to trajectory and dynamic-feasibility constraints.

A key feature is that the optimiser can prescribe not only the vehicle's position at a selected passage point, but also its **attitude and attitude rate** at that point. These constraints are imposed through the quadrotor's differential-flatness relations.

The same formulation supports:

- A rest-to-rest trajectory through a single gap, with a prescribed attitude at the crossing.
- A multi-segment circular trajectory with repeated passages through multiple obstacles, including vertical and forward-inclined gaps.

The optimiser exports the polynomial coefficients and segment durations to a YAML file for execution by the autopilot.

### 4. Pegasus autopilot integration and identification modes

The online implementation adds flight modes to the Pegasus ROS 2 autopilot pipeline:

- **Trajectory-tracking mode:** loads the YAML trajectory, schedules its segments, evaluates the reference and its derivatives at each control step, computes the geometric control command, and publishes debug signals for monitoring and analysis.
- **Attitude-step identification mode:** commands roll and pitch steps and records the vehicle state and motor outputs in ROS 2 bags for offline inertia analysis.
- **Attitude-chirp identification mode:** provides a single-axis frequency sweep for investigating the rotational dynamics.

Foxglove Studio was used to monitor the reference path, vehicle state, attitude, body rates, and control signals during simulation and laboratory experiments.

## Software and experimental setup

| Component                        | Tool / platform                       |
| -------------------------------- | ------------------------------------- |
| Autopilot framework              | Pegasus (ROS 2)                       |
| Flight stack                     | PX4                                   |
| Simulation                       | Gazebo software-in-the-loop (SITL)    |
| Physical platform                | Holybro Kopis CineWhoop, 3-inch class |
| Offline trajectory optimisation  | Python, CasADi, IPOPT                 |
| Identification and data analysis | ROS 2 bags and MATLAB                 |
| Monitoring and visualisation     | Foxglove Studio                       |
| Laboratory state reference       | Motion-capture (MoCap) system         |

The offline optimiser and online flight mode are separated by a YAML trajectory file. This keeps trajectory design independent of the real-time control implementation and allows the same flight mode to execute both single-gap and multi-segment trajectories.

## Simulation visualisations

The report includes a Gazebo scene containing the obstacle course and a 3D view of the multi-obstacle trajectory. Add your own exported screenshots below.

\<!-- TODO: Upload the two images to the repository's docs/ folder using these exact filenames, then remove this HTML comment wrapper to display them in the README.  ![Gazebo environment with vertical and forward-inclined gap obstacles]\(docs/gazebo_environment.png)  ![Multi-obstacle trajectory: reference (blue) and simulated path (orange)]\(docs/multi_obstacle_trajectory.png) -->

## Results

### Controller comparison in simulation

The controllers were evaluated on the same gap-passage reference. The errors below are measured at the obstacle passage instant.

| Controller                                           | Position error | Thrust-direction attitude error |
| ---------------------------------------------------- | -------------: | ------------------------------: |
| PID with feedforward                                 |         0.20 m |                          13.30° |
| Geometric controller (yaw fixed)                     |         0.06 m |                           3.49° |
| **Reduced-attitude geometric controller (yaw-free)** |     **0.05 m** |                       **2.04°** |

The reduced-attitude formulation achieved the lowest attitude error at the crossing by leaving yaw unconstrained and dedicating the rotational control effort to aligning the thrust axis.

### Physical gap-passage flight

The framework was also tested on the physical Kopis. The drone passed through an opening only marginally larger than its airframe, without contact. At the passage instant, the measured tracking errors were:

- Position error: **0.058 m** (approximately 6 cm).
- Thrust-direction attitude error: **4.73°**.
- Lateral position error: **0.005 m**; vertical position error: **0.021 m**.

The position and attitude errors were evaluated using the laboratory MoCap system as ground truth.

### Multi-obstacle simulation

The circular multi-segment trajectory was validated in Gazebo over repeated passages through vertical and forward-inclined gaps. The simulated vehicle tracked the reference across multiple laps. This multi-obstacle experiment was validated in simulation; it was not yet demonstrated as a real-vehicle multi-lap flight.

## Current limitations and ongoing work

A few limitations are important when interpreting the results:

- **State estimation:** the reported experiments use Gazebo ground truth in simulation and MoCap feedback in the laboratory. The PX4 EKF was evaluated, but its position bias was too large for the narrow-gap task, so it was bypassed for the reported flight experiments. Autonomous operation without external tracking therefore remains open.
- **Aerodynamic drag:** the identified linear drag model matches the simulation environment. The physical vehicle's drag is not fully captured by this model; identifying a more representative model, including quadratic effects, remains necessary.
- **Inertia estimation:** the simulation identification was validated, but the physical-vehicle regression was noise-sensitive. The inertia used in the preliminary physical-vehicle tests was therefore based on a geometry-based estimate.
- **Cooperative and marine subsystem:** the marine vehicle has not yet been identified and integrated, and the cooperative UAV–USV controller is not part of the implementation described here.
- **Real multi-obstacle validation:** the multi-lap obstacle trajectory has been demonstrated in simulation. Transferring it reliably to the physical vehicle remains future work.

## Acknowledgements

This work builds on the **Pegasus** ROS 2 autopilot framework developed within the laboratory. The original framework and its broader GNC architecture are not my work; this repository documents the quadrotor modelling, trajectory-generation, control, identification, and experimental work carried out on top of that framework. See the [Pegasus documentation](https://pegasusresearch.github.io/pegasus/) for information about the underlying project.

Please refer to the repository's `LICENSE` file and the upstream project's terms when reusing or distributing code.
