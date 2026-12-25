# Da Vinci SP: Kinematic Simulation and Motion Planning (MATLAB)

## Project Overview

University group project by Lucilla Vianello, Valeria D’Alanno, and Martina Ventura.

**My contribution (Lucilla Vianello):** I was primarily responsible for the MATLAB implementation. I developed the original `main.m` script and `kindirDVSP.m` function, implementing the robot's forward position kinematics, motion planning, and 3D simulation.

This project implements a simplified educational kinematic model inspired by the da Vinci Single Port surgical robotic system. It is not affiliated with Intuitive Surgical and does not reproduce the actual specifications of the commercial system.

## Project Objectives

- Develop a simplified kinematic model using the Denavit–Hartenberg (DH) convention.
- Implement forward position kinematics using homogeneous transformation matrices.
- Plan point-to-point trajectories in operational space and joint space.
- Simulate robot movements in a 3D environment.
- Analyze joint position, velocity, and acceleration profiles.

## Methodology

- **Forward kinematics:** computation of homogeneous transformation matrices based on the Denavit–Hartenberg convention, including coupled wrist angles.
- **Operational-space motion planning:** point-to-point positioning of the robot cart using a third-order polynomial time law.
- **Joint-space motion planning:** sequential trajectory planning for the PRP supporting structure and robot joints 4, 5, and 8.
- **Wrist coordination:** computation of the coupled motion of joints 6 and 7 during joint 5 movement.
- **Trajectory analysis:** computation and visualization of joint position, velocity, and acceleration profiles.
- **3D simulation:** visualization and animation of the robot and operating table using MATLAB graphics.

https://github.com/luv1908/davinci-sp-kinematics/raw/main/videoDaVinciSP.mp4

## Repository Contents

| File | Description |
|---|---|
| `main.m` | Main MATLAB script for motion planning, 3D simulation, and trajectory analysis. |
| `kindirDVSP.m` | Function implementing the robot's forward position kinematics. |
| `videoDaVinciSP.mp4` | Video demonstrating the simulated robot movements. |

## Requirements and Dependencies

- MATLAB R2018b or later.

**Note:** The original project relies on supporting MATLAB functions and data files provided as course material, including transformation functions, utility functions, and 3D model data. These files are not included in this repository because they are not being redistributed.

Therefore, the project cannot be executed directly from this repository without obtaining the required supporting files through authorized channels.

## Limitations and Future Developments

- Simplified educational model, not representing the actual commercial system.
- No inverse or differential kinematics.
- No collision detection or joint-limit checking.
- No dynamic model; trajectory planning is based on prescribed polynomial time laws.
- Future development could include the implementation and numerical validation of the Remote Center of Motion (RCM) constraint, which is relevant to minimally invasive surgery.
