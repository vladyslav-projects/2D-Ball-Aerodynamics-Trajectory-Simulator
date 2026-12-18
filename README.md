# 2D-Ball-Aerodynamics-Trajectory-Simulator
A pure C 2D ball trajectory simulator modeling the Magnus effect, Reynolds drag crisis, dynamic air resistance, wind, and spin-coupled ground bounces

A C-based physics simulation that models the flight of a ball through air, including drag, wind, spin, the Magnus effect, and ground collisions.

The simulation runs directly in the terminal and visualizes the ball's trajectory using Unicode Braille characters.

## Features

- **Configurable time steps:** Simulates motion in small time steps (`dt`), down to `0.000001 s`, to improve numerical accuracy.
- **Dynamic drag coefficient:** Calculates the Reynolds number at every step and adjusts the drag coefficient (`Cd`) using a smooth transition between subcritical and supercritical flow regimes.
- **Magnus effect and spin:** Models the lift force caused by ball rotation, as well as aerodynamic torque associated with surface asymmetry.
- **Ground collisions:** Simulates bouncing using the coefficient of restitution (`e`) and Coulomb friction (`μ`). Friction can transfer horizontal motion into rotational motion.
- **Presets and custom settings:** Includes presets for five balls (Baseball, Basketball, Golf Ball, Volleyball, and Table Tennis Ball), five celestial bodies (Earth, Moon, Mars, Saturn, and Sun), and four gases (Air, Helium, Carbon Dioxide, and Mars Atmosphere). Individual parameters can also be entered manually.
- **Terminal visualization:** Displays the complete flight and bounce trajectory using Unicode Braille characters, together with information about every ground-contact point (`zero point`) and trajectory peak (`max point`).

## Physics Model

At each time step, the simulation calculates the forces acting on the ball using its velocity relative to the surrounding air:

`v_rel = v_ball - v_wind`

### 1. Launch Force

The throwing force is applied for a specified duration (`time_force_applied`). If the force stops during a time step, the actual application interval (`applied_dt`) is calculated separately.

### 2. Reynolds Number and Drag Coefficient

The Reynolds number is recalculated at every step:

`Re = (rho * v_rel * 2 * r) / mu_gas`

The drag coefficient transitions smoothly between its low-Reynolds-number and high-Reynolds-number values using a logistic function:

`Cd = d_c_high + (d_c_low - d_c_high) / (1 + exp((Re - Re_crit) / 30000))`

### 3. Air Resistance

The aerodynamic drag force depends on the square of the relative air velocity:

`F_d = 0.5 * rho * v_rel^2 * Cd * A`

It acts in the opposite direction to the relative airflow.

### 4. Magnus Effect and Aerodynamic Torque

The Magnus force acts perpendicular to the relative air velocity. Its magnitude is calculated using the ball's spin (`w`):

`|F_m| = 0.5 * rho * A * r * |w| * v_rel`

The simulation also includes an aerodynamic torque term based on the ball's asymmetry coefficient.

### 5. Ground Collisions

When the ball hits the ground, its vertical velocity is updated using the coefficient of restitution:

`v_new = -e * v_old`

Tangential friction is modelled using an impulse limited by Coulomb's friction law:

`|J_t| <= mu * J_y`

The collision calculation also accounts for the ball's moment of inertia:

`I = (2 / 5) * m * r^2`

This allows friction during a collision to change both the horizontal velocity and the ball's spin.

## How to Compile and Run

### Requirements

- GCC compiler
- A terminal with UTF-8 support for Braille graphics
- Standard C math library

### Compile
## In web browser
Just copy the code and paste it into https://www.onlinegdb.com/online_c_compiler

## Manual
Run the following command in the project directory:

```bash
gcc -std=c99 -Wall -Wextra main.c -o sim -lm
./sim.exe
```
(In Linux/MacOS just ./sim instead of ./sim.exe)
