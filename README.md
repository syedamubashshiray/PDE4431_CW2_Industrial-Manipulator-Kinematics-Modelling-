# PDE4431: Industrial Manipulator Kinematics Modelling

![MATLAB](https://img.shields.io/badge/MATLAB-Optimization_Toolbox-0076A8?style=flat-square&logo=mathworks&logoColor=white)
![Configuration](https://img.shields.io/badge/Configuration-4--DOF_R--P--R--R-4CAF50?style=flat-square)
![Module](https://img.shields.io/badge/Module-PDE4431-orange?style=flat-square)

## Module Information
| Field | Details |
| :--- | :--- |
| **Author** | Syeda Mubashshira Yusuff |
| **MISIS** | M01141910 |
| **Course** | MSc Robotics |
| **Module** | Robot Manipulation (`PDE4431`) |
| **Institution** | Middlesex University Dubai |
| **Software** | MATLAB (with Optimization Toolbox) |

---

## Project Overview
This project implements a complete kinematics solution for a custom **4-degree-of-freedom (4-DOF) manipulator**. The robot is designed to perform automated pick-and-place operations, smoothly transferring objects from floor-level positions onto multiple shelves at varying heights and locations.

![Figure 1: 3D Visualization of the Manipulator in the Formal Clean Environment](images/1.png)  
*Figure 1: 3D Visualization of the Manipulator in the Formal Clean Environment.*

---

## 1. Project Aim & Task
The aim of this assignment is to demonstrate a comprehensive understanding of robotic manipulator principles by designing, modelling, and simulating a 4-DOF industrial manipulator capable of executing a pick-and-place task.

### Key Features
- **4-DOF R-P-R-R Configuration:** Custom Revolute–Prismatic–Revolute–Revolute kinematic chain.
- **Numerical Inverse Kinematics:** Robust solver using `fmincon` with joint limit constraints and floor penetration avoidance.
- **Smooth Trajectory Planning:** Quintic polynomial trajectories ensuring $C^2$-continuous joint motion.
- **Formal Clean Visualization:** Minimalist 3D simulation interface featuring cool slate grey backgrounds and a pastel-themed environment.

### Task Specification
Design and simulate a manipulator capable of picking up three distinct objects from floor positions and placing them onto three shelves at varying heights and locations:
- **Kinematic Design:** Minimum of 4 joints, incorporating at least one prismatic joint.
- **Simulation:** Purely simulated environment modelled as a link/joint system.
- **Validation:** Prove reachability for all required positions (floor level + three shelf levels).

---

## 2. Kinematic Model (D-H Parameters)
The manipulator uses the standard **Denavit–Hartenberg (D-H)** convention to define the relationship between joint variables and link geometry.

![Figure 2: Schematic of the 4-DOF R-P-R-R structure showing joint types and link lengths](images/5.webp)  
*Figure 2: Schematic of the 4-DOF R-P-R-R structure showing joint types and link lengths.*

| Joint | Type | $\theta$ (theta) | $d$ (offset) | $a$ (length) | $\alpha$ (alpha) | Joint Range |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1** | Revolute | $q_1$ | $0.25$ | $0.00$ | $-\pi/2$ | $[-\pi, \pi]$ |
| **2** | Prismatic | $0$ | $q_2$ | $0.10$ | $0.00$ | $[-0.15, 0.40]$ |
| **3** | Revolute | $q_3$ | $0.00$ | $0.35$ | $0.00$ | $[-\pi, \pi]$ |
| **4** | Revolute | $q_4$ | $0.00$ | $0.30$ | $0.00$ | $[-\pi, \pi]$ |

---

## 3. Implementation Overview
- **Numerical Inverse Kinematics:** Uses MATLAB's `fmincon` to achieve robust target reachability while enforcing joint bounds and preventing floor collisions.
- **Trajectory Planning:** Generates quintic polynomial trajectories for smooth $C^2$-continuous motion, guaranteeing zero velocity and acceleration at the start and end points of each segment.
- **Visualization:** Provides an interactive 3D GUI ("Formal Clean" environment) displaying the links, joints, objects, shelves, and target positions in real time.

---

## 4. How to Run
### Prerequisites
- **MATLAB** (R2020a or later recommended)
- **Optimization Toolbox** (required for `fmincon`)

### Steps
1. **Download & Extract** the repository ZIP file to your computer.
2. Open **MATLAB** and set the **Current Folder** to the extracted project folder.
3. Run the application from the MATLAB Command Window:
   ```matlab
   runManipulatorApp
   ```
4. Use the GUI controls to interact with the simulation (**Home Position**, individual **Pick/Place** buttons, or the **Full Sequence Animation**).

---

## 5. Demonstration Video

- **[Watch the YouTube Video Demonstration](https://youtu.be/9SqVKAr8ByE?si=CTCuhhkFG3pZRC_S)**

## 6. Repository Link

- "https://github.com/syedamubashshiray/PDE4431_CW2_Industrial-Manipulator-Kinematics-Modelling-.git"

