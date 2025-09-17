# Kuka Arm 7DoF 🤖

A MATLAB-based toolkit for simulating, controlling, and analyzing a 7-degree-of-freedom (7DoF) KUKA robotic arm in an industrial scenario. This project demonstrates kinematic modeling, coordinated control, and integration with a simulation environment for robotics research and education.

## Features
- **Forward and Inverse Kinematics**: Calculate the position and orientation of the arm's end-effector.
- **Coordinated Control**: Implement and test control strategies for complex, multi-joint movements.
- **Simulation Integration**: Interact with a virtual KUKA arm in a simulated industrial environment (e.g., CoppeliaSim).
- **Reachability Analysis**: Visualize and compute the arm's reachable workspace.

## Quick Start
1. **Requirements:**
   - MATLAB (recommended: latest version) with Robotics Toolbox and other necessary toolboxes.
   - [CoppeliaSim](https://www.coppeliarobotics.com/) or compatible simulator for `.ttt` files.
2. **Setup:**
   - Clone this repository and open the project folder in MATLAB.
   - Open `Supermercado_Kuka7dof.ttt` in your simulator.
3. **Run the Simulation:**
   - Execute `main_program.m` in MATLAB to start the simulation and control routines.

## Key Components
- **Core Files:**
  - `main_program.m` – Entry point for running the simulation and control loop.
  - `armkinematics.m` – Functions for kinematic calculations (forward/inverse).
  - `combined_arm_control.m` – Implements coordinated movement and control strategies.
- **Support Files:**
  - `Supermercado_Kuka7dof.ttt` – Simulation scenario for the KUKA arm.
  - `reachable_range.m` – Analyze and visualize the arm's reachability.
  - `arm_interface.m`, `simulator_interface.m`, `remApi.m` – Interfaces for communication with the simulator.

## How it Works
1. **Simulation Setup:** The `.ttt` file defines the virtual environment and robot in the simulator.
2. **MATLAB Control:** MATLAB scripts connect to the simulator, send commands, and receive feedback using the remote API.
3. **Kinematics & Control:** The provided scripts calculate joint positions and control the arm to perform tasks, demonstrating both basic and advanced robotic manipulation.

## Contributing
Contributions, bug reports, and suggestions are welcome! Please open an issue or submit a pull request.

## License
This project is for educational and research purposes. See the repository for license details or contact the author for more information.

---

These programs serve as an introduction and stepping stone for further development. While not perfect, they illustrate the potential for future enhancements and were invaluable for learning.
