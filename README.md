# PDE4431: Industrial Manipulator Kinematics Modelling

## Module Information
- **Author:** Syeda Mubashshira Yusuff
- **MISIS:** M01141910
- **Course:** MSc Robotics
- **Module:** Industrial Manipulator Kinematics Modelling
- **Module Code:** PDE4431
- **Institution:** Middlesex University Dubai
- **Software:** MATLAB (Optimization Toolbox)

## Project Overview
This project implements a complete kinematics solution for a custom 4-degree-of-freedom manipulator. The robot is designed to perform pick-and-place operations, moving objects from the floor to multiple shelves at varying heights.

![Figure 1: 3D Visualization of the Manipulator in the Formal Clean Environment](images/1.png)
*Figure 1: 3D Visualization of the Manipulator in the Formal Clean Environment.*

---

## 1. Project Aim & Task
The aim of this assignment is to demonstrate a comprehensive understanding of robotic manipulator principles by designing and modelling a 4-DOF Industrial Manipulator capable of executing a pick-and-place task in simulation.

### Key Features
- **4-DOF R-P-R-R Configuration:** Revolute-Prismatic-Revolute-Revolute kinematic chain.
- **Numerical Inverse Kinematics:** Robust solver using `fmincon` with joint constraints and floor penetration avoidance.
- **Smooth Trajectory Planning:** Quintic polynomial trajectories for C2-continuous joint motion.
- **Formal Clean Visualization:** Minimalist 3D interface with cool slate grey backgrounds and pastel-themed environment.

### Task Specification
Design and simulate a manipulator (R-P-R-R configuration) capable of picking up three distinct objects from floor positions and placing them onto three shelves at varying heights and locations.

- **Kinematic Design:** Minimum 4 joints, including at least one prismatic joint.
- **Simulation:** Purely simulated environment (modelled as a link/joint system).
- **Validation:** Prove reachability for all required positions (floor level + three shelf levels).

---

## 2. Kinematic Model (D-H Parameters)
The manipulator uses the standard Denavit-Hartenberg (D-H) representation to define the relationship between joint angles and link geometry.

![Figure 2: Schematic of the 4-DOF R-P-R-R structure showing joint types and link lengths](images/5.webp)
*Figure 2: Schematic of the 4-DOF R-P-R-R structure showing joint types and link lengths.*

| Joint | Type | θ (theta) | d (offset) | a (length) | α (alpha) | Range |
|-------|------|-----------|------------|------------|-----------|-------|
| 1 | Revolute | q1 | 0.25 | 0.0 | -π/2 | [-π, π] |
| 2 | Prismatic | 0 | q2 | 0.10 | 0.0 | [-0.15, 0.40] |
| 3 | Revolute | q3 | 0.0 | 0.35 | 0.0 | [-π, π] |
| 4 | Revolute | q4 | 0.0 | 0.30 | 0.0 | [-π, π] |

---

## 3. Implementation Overview
- **Numerical Inverse Kinematics:** Utilizes `fmincon` for robust target reachability, incorporating joint bounds and penetration avoidance.
- **Trajectory Planning:** Implements quintic polynomial trajectories for smooth C2-continuous motion, ensuring zero velocity and acceleration at start/end points.
- **Visualization:** A 3D "Formal Clean" environment displaying 3D links, joints, and target positions.

---

## 4. Build and Run
1. Navigate to the project directory in MATLAB:
   ```matlab
   cd('C:\Users\user\Desktop\PDE4431_CW2_Industrial-Manipulator-Kinematics-Modelling-')
   ```
2. Launch the application:
   ```matlab
   runManipulatorApp
   ```
3. Use the GUI to interact with the simulation (Home Position, Pick/Place buttons, or Full Sequence Animation).

---

## 5. Demonstration Video
*A YouTube video demonstration is required for this coursework submission.*
- **[Link to YouTube Video Demonstration](https://youtu.be/PLACEHOLDER_LINK)**
- *Voice-over explanation of the kinematic design, IK approach, and animated sequence.*

---

## 6. Submission Instructions
1. **GitHub:** Ensure all code is uploaded to the repository and `@judhi` is added as a collaborator.
2. **README Export:** Export this `README.md` as a PDF.
3. **Submission:** Upload the PDF submission to the MyMDX PDE4431 CW2 submission link provided on MS Teams.

---
*Developed for PDE4431 Industrial Manipulator Kinematics Modelling.*
