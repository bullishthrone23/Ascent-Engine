# Ascent Engine

**Ascent Engine** is a robust, high-precision C-based software designed for the preliminary design, sizing, and performance optimization of multi-stage launch vehicles. By integrating the Tsiolkovsky rocket equation with a simulated ascent model, it allows engineers to evaluate mission feasibility, structural requirements, and cost-efficiency.

## Key Features

* **Multi-Stage Modeling:** Supports simulations of up to 5 stages, with user-defined specifications for Isp, structural efficiency (Epsilon), thrust, and component reliability.
* **Atmospheric & Gravity Simulation:** Features a built-in 2D trajectory simulator that calculates real-time gravity and drag losses, providing a more accurate mission profile than theoretical vacuum calculations.
* **Cost & Risk Analysis:** Automatically estimates total mission costs, including hardware (engines), integration, and propellant, while assessing combined mission reliability.
* **Iterative Optimization:** Automatically optimizes Delta-V distribution across stages to minimize total launch mass and identify feasible mission configurations.
* **Safety Constraints:** Enforces critical aerospace safety parameters, such as maximum acceleration (G-limit) and minimum Thrust-to-Weight (T/W) ratios.

## Getting Started

### Prerequisites
* A C compiler (e.g., `gcc`).
* Python 3.x (optional, for use with the GUI interface).

### Compilation
Compile the core engine using your terminal:
```bash
gcc AscentEngine.c -o AscentEngine -lm

usage
* Run the application directly via the CLI:
  ./AscentEngine

  Follow the interactive prompts to input your mission parameters. If utilizing the GUI (gui.py), ensure the interface is configured to stream data to AscentEngine in the exact sequence requested by the CLI prompts.

Project Structure

    AscentEngine.c: The core calculation engine, physics models, and simulation logic.

    gui.py: Graphical user interface for simplified mission configuration.

    preliminary_report.txt: Automated output report generated upon successful mission evaluation.

Methodology
The software utilizes an iterative approach to converge on mission losses (gravity/drag). It calculates performance constraints based on:

    Mass Fractions: Utilizing standard rocket equations with structural margins.

    Trajectory Dynamics: Approximating atmospheric ascent through a simplified 2D gravity-turn model.

    Monte Carlo Sampling: (Optional) Allows for robust design verification by simulating variations in performance metrics (Isp, structural mass, thrust).

License

This project is open-source and intended for academic, research, and preliminary aerospace design purposes.
