# 2D-Ball-Aerodynamics-Trajectory-Simulator
A pure C 2D ball trajectory simulator modeling the Magnus effect, Reynolds drag crisis, dynamic air resistance, wind, and spin-coupled ground bounces

## Key Features

* **High-Precision Numerical Integration:** Simulates motion step-by-step using configurable micro-time steps (`dt`, down to `0.000001 s`) to minimize numerical drift.
* **Dynamic Aerodynamics (`Cd(Re)`):** Calculates the Reynolds number at every step and smoothly transitions the drag coefficient between subcritical (laminar) and supercritical (turbulent) airflow regimes.
* **Magnus Effect & Spin Dynamics:** Computes perpendicular lift forces from ball rotation (`ω`), as well as aerodynamic torque caused by surface asymmetry (seams/roughness).
* **Impulse Ground Collisions:** Models realistic bouncing (`e`) and Coulomb sliding friction (`μ`), converting forward speed into topspin and transitioning smoothly into rolling equilibrium.
* **Presets & Custom Mode:** Includes built-in presets for **5 balls** (Baseball, Basketball, Golf Ball, Volleyball, Ping-Pong Ball), **5 celestial bodies** (Earth, Moon, Mars, Saturn, Sun), and **4 gases** (Air, Helium, Carbon Dioxide, Mars Atmosphere)—or full manual parameter input.
* **Terminal Braille Graphics:** Renders the full flight and bounce trajectory directly in the console using Unicode Braille characters, alongside detailed telemetry for every bounce (`zero points`) and peak (`max points`).

## Physics Model Overview

At each time step `dt`, the engine evaluates all forces acting on the ball relative to the surrounding gas velocity (`v_rel = v_ball - v_wind`):

1. **Launch Impulse:** Applies the throwing force over `time_force_applied` using sub-stepped `applied_dt`.
2. **Reynolds Number & Drag Crisis:**
   \[Re = \frac{\rho \cdot v_{\text{rel}} \cdot 2r}{\mu_{\text{gas}}}\]
   Uses a logistic transition between `d_c_low` and `d_c_high` around `critical_Reynolds_number`.
3. **Quadratic Air Drag:**
   \[F_d = \frac{1}{2} \rho v_{\text{rel}}^2 C_d A\]
4. **Magnus Force (90° Perpendicular Lift):**
   \[F_m = \frac{1}{2} \rho A r \omega v_{\text{rel}}\]
5. **Ground Impact & Friction Impulse:**
   Uses vertical restitution (`v_new = -e * v_old`) and tangential friction impulse clamped by `μ * J_y` and the ball's moment of inertia (`I = 2/5 m r²`).

## How to Compile and Run

### Local Compilation (GCC)
Make sure you have `gcc` installed, then compile with the `-lm` flag to link the standard math library:

```bash
gcc main.c -o sim -lm
```

Run the simulation:
```bash
# Windows (Git Bash / CMD)
./sim.exe

# Linux / macOS
./sim
```

*(Note: For best visual results with the Unicode Braille trajectory plot, run in a terminal with UTF-8 support such as Windows Terminal, VS Code Terminal, or a modern Linux/macOS terminal).*

## Example Output

Testing a **Baseball** on **Earth** (`G = 9.81 m/s²`, `Air`) with `Force = 140 N`, `Angle = 35°`, and a `-4 m/s` headwind:

```text
zero point number 1: x = 228.06258036m, y = 0.00000000m, v_velocity = 14.62436844m/s, h_velocity = 11.45360220m/s, rotation = -312.93995071rad/sec time = 7.18100000s
zero point number 2: x = 250.87694934m, y = 0.00000000m, v_velocity = 6.81971776m/s, h_velocity = 8.80714612m/s, rotation = -240.63240773rad/sec time = 9.35000000s
...
end x = 269.00 , end y = 0.00, max_velocity = 77.12m/s calculated 11674 times
```
