# PDE4431: Industrial Manipulator Kinematics Modelling

A high-fidelity MATLAB simulation of a 4-DOF Industrial Manipulator (R-P-R-R) featuring numerical Inverse Kinematics, smooth quintic trajectory planning, and a "Formal Clean" 3D visualization theme.

## Project Overview

This project implements a complete kinematics solution for a custom 4-degree-of-freedom manipulator. The robot is designed to perform pick-and-place operations, moving objects from the floor to multiple shelves at varying heights.

![Figure 1: 3D Visualization of the Manipulator in the Formal Clean Environment](images/1.png)
*Figure 1: 3D Visualization of the Manipulator in the Formal Clean Environment.*

### Key Features
- **4-DOF R-P-R-R Configuration**: Revolute-Prismatic-Revolute-Revolute kinematic chain.
- **Numerical Inverse Kinematics**: Robust solver using `fmincon` with joint constraints and floor penetration avoidance.
- **Smooth Trajectory Planning**: Quintic polynomial trajectories for C2-continuous joint motion.
- **Formal Clean Visualization**: Minimalist 3D interface with cool slate grey backgrounds and pastel-themed environment.

## Kinematic Model

The manipulator is modelled using the standard Denavit-Hartenberg (D-H) representation.

![Figure 2: Schematic of the 4-DOF R-P-R-R structure showing joint types and link lengths](images/5.webp)
*Figure 2: Schematic of the 4-DOF R-P-R-R structure showing joint types and link lengths.*

| Joint | Type | θ (theta) | d | a | α (alpha) | Range |
|-------|------|-----------|---|---|-----------|-------|
| 1 | Revolute | q1 | 0.25 | 0.0 | -π/2 | [-π, π] |
| 2 | Prismatic | 0 | q2 | 0.10 | 0.0 | [-0.15, 0.40] |
| 3 | Revolute | q3 | 0.0 | 0.35 | 0.0 | [-π, π] |
| 4 | Revolute | q4 | 0.0 | 0.30 | 0.0 | [-π, π] |

## Trajectory Planning

The system generates smooth quintic polynomial trajectories for joint-space motion:
$$q(t) = a_0 + a_1t + a_2t^2 + a_3t^3 + a_4t^4 + a_5t^5$$
This ensures zero velocity and acceleration at start/end points.

![Figure 3: Quintic polynomial trajectory profile for a single joint](images/2.png)
*Figure 3: Quintic polynomial trajectory profile for a single joint.*

![Figure 4: Synchronized joint trajectories for a coordinated 4-DOF movement](images/3.png)
*Figure 4: Synchronized joint trajectories for a coordinated 4-DOF movement.*

## Getting Started

1. Open MATLAB and navigate to the project directory.
2. Run the entry point script in the Command Window:
   ```matlab
   runManipulatorApp
   ```
3. Use the **Control Panel** to:
   - Click **Home Position** to reset the robot.
   - Click **Pick/Place** buttons for automated operations.
   - Click **Animate Full Sequence** to watch the entire automated operation.

---
*Developed for PDE4431 Industrial Manipulator Kinematics Modelling.*
