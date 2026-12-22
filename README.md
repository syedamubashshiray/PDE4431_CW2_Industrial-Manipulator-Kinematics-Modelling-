# PDE4431: Industrial Manipulator Kinematics Modelling

![MATLAB](https://img.shields.io/badge/MATLAB-R2020a%2B-blue.svg)
![Toolbox](https://img.shields.io/badge/Toolbox-Optimization%20Toolbox-orange.svg)
![DOF](https://img.shields.io/badge/DOF-4%20(R--P--R--R)-success.svg)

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

* **4-DOF R-P-R-R Configuration:** Custom Revolute–Prismatic–Revolute–Revolute kinematic chain.
* **Numerical Inverse Kinematics:** Robust solver using `fmincon` with joint limit constraints and floor penetration avoidance.
* **Smooth Trajectory Planning:** Quintic polynomial trajectories ensuring C<sup>2</sup>-continuous joint motion.
* **Formal Clean Visualization:** Minimalist 3D simulation interface featuring cool slate grey backgrounds and a pastel-themed environment.

### Task Specification

Design and simulate a manipulator capable of picking up three distinct objects from floor positions and placing them onto three shelves at varying heights and locations:

* **Kinematic Design:** Minimum of 4 joints, incorporating at least one prismatic joint.
* **Simulation:** Purely simulated environment modelled as a link/joint system.
* **Validation:** Prove reachability for all required positions (floor level + three shelf levels).

---

## 2. Kinematic Model (D-H Parameters)

The manipulator uses the standard **Denavit–Hartenberg (D-H)** convention to define the relationship between joint variables and link geometry.

![Figure 2: Schematic of the 4-DOF R-P-R-R structure showing joint types and link lengths](images/5.webp)
*Figure 2: Schematic of the 4-DOF R-P-R-R structure showing joint types and link lengths.*

| Joint | Type | θ (theta) | d (offset) | a (length) | α (alpha) | Joint Range |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **1** | Revolute | q<sub>1</sub> | 0.25 | 0.00 | -π/2 | [-π, π] |
| **2** | Prismatic | 0 | q<sub>2</sub> | 0.10 | 0.00 | [-0.15, 0.40] |
| **3** | Revolute | q<sub>3</sub> | 0.00 | 0.35 | 0.00 | [-π, π] |
| **4** | Revolute | q<sub>4</sub> | 0.00 | 0.30 | 0.00 | [-π, π] |

---

## 3. Implementation Overview

* **Numerical Inverse Kinematics:** Uses MATLAB's `fmincon` to achieve robust target reachability while enforcing joint bounds and preventing floor collisions.
* **Trajectory Planning:** Generates quintic polynomial trajectories for smooth C<sup>2</sup>-continuous motion, guaranteeing zero velocity and acceleration at the start and end points of each segment.

![Figure 3: Quintic trajectory profile for a single joint](images/2.png)
*Figure 3: Quintic trajectory profile for a single joint (0 s to 1 s), demonstrating smooth start and stop transitions.*

![Figure 4: Coordinated joint trajectories](images/3.png)
*Figure 4: Coordinated joint trajectories (q<sub>1</sub>, d<sub>2</sub>, q<sub>3</sub>, and q<sub>4</sub>) over a 2 s motion segment.*

* **Visualization:** Provides an interactive 3D GUI ("Formal Clean" environment) displaying the links, joints, objects, shelves, and target positions in real time.

---

## 4. How to Run

### Prerequisites

* **MATLAB** (R2020a or later recommended)
* **Optimization Toolbox** (required for `fmincon`)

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

* [**Watch the YouTube Video Demonstration**](https://youtu.be/9SqVKAr8ByE?si=CTCuhhkFG3pZRC_S)

## 6. Repository Link

* "https://github.com/syedamubashshiray/PDE4431_CW2_Industrial-Manipulator-Kinematics-Modelling-.git"
