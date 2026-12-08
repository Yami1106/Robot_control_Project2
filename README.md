# RBE 502 Project 2: computed torque, robust and workspace control on the OpenManipulator-X

This repository contains:
- the course code base (`Communication_Code`, `generated_dynamics`, `Identification`, ...);
- our Project 2 code (`project2/code`).

Logged runs are not in the repo. Each run is saved locally in `project2/data/`, which the scripts create the first time they run (and which `.gitignore` keeps out of git).

The TA's original README is kept in [README_original.md](README_original.md).

| Task | Simulation | Robot | Controller |
|---|---|---|---|
| Task 1: inverse dynamics (computed torque) | `problem_1.m` | `problem_1_robot.m` | `inverse_controller.m` |
| Task 2: robust control | `problem_2.m` | `problem_2_robot.m` | `robust_controller.m` |
| Bonus 1: workspace control (circle) | `bonus_1.m` | `bonus_1_robot.m` | `workspace_controller.m` |

---

## 1. Requirements

- **MATLAB** (developed on R2025b). No extra toolboxes are needed.
- **Simulations** run on any computer: no robot, no SDK.
- **Robot runs** need:
  - **Windows** with 64-bit MATLAB. The connection code in `project2_windows_patch/` is Windows-only.
  - The **DYNAMIXEL SDK** at `C:\DynamixelSDK`, containing `c\build\win64\output\dxl_x64_c.dll`, `c\include` and `matlab`. If yours is elsewhere, change `DXL_SDK_ROOT` in `project2/code/robot_start.m` and `project2/code/ping_motors.m`.
  - The **U2D2** adapter on USB, and the arm's **12 V supply switched on**.

---

## 2. Folder layout

```
Communication_Code/        Robot class (TA)
project2_windows_patch/    Windows versions of OM_X_arm.m, DX_XM430_W350.m, init_libraries.m
generated_dynamics/        M_fun, C_fun, G_fun, FK_fun, ViscousFriction_fun (TA)
Identification/            identification_result.mat = model parameters p, pf (TA)
torque_to_current.m        Nm -> A,  current_to_torque.m  A -> Nm (TA)
project2/
  code/                    all our scripts (run everything from here)
  data/                    created when you run something: logged runs, simulation results, figures (not in git)
  report_notes.md          everything we tried for Tasks 1-2, with numbers
  bonus.md                 the same for Bonus 1
```

All scripts find the repo folders themselves (`setup_project2.m`), so the only thing you have to do is `cd` into `project2/code`.

---

## 3. One-time robot setup (Windows)

1. **Set the latency timer to 1 ms.** Without this, the control loop runs at about 48 ms instead of 20 ms.
   - Device Manager → Ports (COM & LPT) → right-click the U2D2's COM port → Properties → Port Settings → Advanced → **Latency Timer = 1** → OK.
   - Replug the U2D2.
   - This is stored **per COM port**, so redo it if the U2D2 shows up on a new port.
2. **Check the port.** With only the U2D2 plugged in:
   ```matlab
   serialportlist("available")
   ```
   It should list exactly one port. The scripts pick it automatically (`find_port.m`).
3. **Check that all motors answer.** This is read-only: it sends no motion commands.
   ```matlab
   cd('<path to repo>/project2/code')
   ping_motors
   ```
   IDs 11–15 should all answer. If only some do, it's a cable or power problem: reseat the cable after the last motor that answered.

---

## 4. How every task is run

The **gains live only in the simulation script**. Each robot script loads the gains saved by the last simulation run, so every gain set is checked in simulation before it reaches the robot.

```
edit Kp/Kd in problem_1.m  ->  run problem_1  ->  run problem_1_robot
```

- If you edit `problem_1.m` and forget to rerun it, `problem_1_robot` refuses to start ("edited after the last simulation"). The same applies to Task 2 and Bonus 1.
- After cloning or pulling, **run the simulation script once** before its robot script.

### What a robot run does

1. It moves the arm to the start position in position mode (3 s).
2. It prints the measured start configuration and asks: **"SUPPORT THE ARM by hand, then press Enter"**. Hold the arm, press Enter, and it switches to current mode with the gravity-holding current.
3. It runs the controller for 10 s with a 20 ms tic/toc loop and a 2 Nm torque cap.
4. At the end it asks you to **support the arm again and press Enter**. Then it sets the currents to zero and closes the port.
5. It saves `project2/data/<task>_robot_<date>_<time>.mat` and plots robot vs simulation.

**Always press Enter, never Ctrl+C,** at the prompts. Ctrl+C skips saving the run and leaves the port open.

### Safety stops (`safety_check.m`)

A run stops by itself, holds the arm against gravity and saves the data if:
- any joint goes past ±1.6 rad (±1.8 rad for joint 4);
- any joint moves faster than 3 rad/s;
- any joint's torque stays at the cap for 0.2 s;
- any reading or torque is NaN;
- (Bonus 1 only) |det Jₐ| drops below 5e-4, meaning a singularity is near.

If the run crashes, for example on a communication error, it saves what it has as `..._CRASH_<time>.mat`, then asks you to support the arm.

---

## 5. Task 1: inverse dynamics control

Controller (`inverse_controller.m`):

    τ = M(q)·(q̈_d + Kd·ė + Kp·e) + C(q,q̇)·q̇ + g(q) + Fv·q̇,   e = q_d − q

- Start q(0) = [0.1 0.1 0.1 0], target q_d = [0.50 −0.35 0.30 0.15] rad.
- Gains are set in `problem_1.m`, one per joint:
  ```matlab
  Kp = [100; 63.5; 220; 1100];
  Kd = [8; 11; 20; 45];
  ```
- Run:
  ```matlab
  cd('<path to repo>/project2/code')
  problem_1          % simulation, saves data/problem_1_sim.mat
  problem_1_robot    % robot, uses the gains from problem_1
  ```
- On the robot, viscous friction compensation is off (`pf_ctrl = zeros(4,1)` in `problem_1_robot.m`). The identified Fv mostly reflects static friction, and compensating it made joint 2 run away.
- **Tuning tips** (what we learned):
  - Joints 3 and 4 have tiny modelled inertias, so they need large Kp to overcome friction.
  - Too much Kd makes joints buzz, because the servo's velocity reading lags 40–60 ms.
  - Raise gains one joint at a time.

## 6. Task 2: robust control

Controller (`robust_controller.m`):

    τ = M̂·y + n̂,   y = q̈_d + Kd·ė + Kp·e + w,   w = ρ·z/‖z‖,   z = Dᵀ·Q·ξ,   ξ = [e; ė]

- Q solves HᵀQ + QH = −I, with H = [0 I; −Kp −Kd] and D = [0; I]. It's solved with `kron`, so no Control System Toolbox is needed.
- Inside the boundary layer, ‖z‖ < ε, the robust term is w = ρ·z/ε.
- In simulation, the plant's inertia is `M_scale = 1.2` times the model's. The controller uses the nominal model.
- Settings in `problem_2.m`:
  ```matlab
  Kp = [100; 63.5; 220; 1100];
  Kd = [8; 11; 20; 45];
  rho     = 5.0;     % size of w [rad/s^2]
  epsilon = 0.001;   % boundary layer
  ```
- Run:
  ```matlab
  problem_2          % simulation, also plots w
  problem_2_robot
  ```
- **ε matters a lot** on the robot. With these gains, ‖z‖ is only about 1e-3 near the target. ε = 0.05 makes w almost zero; ε = 0.001 gives a real push, but some chattering on joint 1.

## 7. Bonus 1: workspace control (horizontal circle)

- **Kinematics** (`workspace_kinematics.m`): x = [p; φ] with φ = q2 + q3 + q4, plus analytic Jₐ and J̇ₐ.
- **Controller** (`workspace_controller.m`): F = M̃·(ẍ_d + Kd·ė + Kp·e) + C̃·ẋ + Ñ, and τ = Jₐᵀ·F.
- Start q(0) = [0 0 0 π/4]. The target is a circle of radius 5 cm traced twice in 10 s, at height 0.10 m, with pitch π/4.
- Gains are **per workspace coordinate [px py pz φ]**, not per joint. Set them in `bonus_1.m`:
  ```matlab
  Kp = [45; 25; 50; 100];
  Kd = 2*sqrt(Kp);
  ```
- Run:
  ```matlab
  bonus_1            % simulation: prints the position RMSE over 5-10 s and min |det Ja|
  bonus_1_robot
  ```
- **Warning:** raising the pz and φ gains (e.g. [45 25 200 1000]) made joint 2 oscillate and hit the speed stop within 0.3 s on the robot. Those gains look fine in simulation, because the simulation has no velocity lag. Raise them only in small steps.

---

## 8. Plots and result tables

- **Every robot run** plots itself at the end and prints the file it saved, e.g. `Saved ...\project2\data\problem_1_robot_20261209_101500.mat`. To redraw a saved run later, use that file name:
  ```matlab
  plot_robot_run('../data/problem_1_robot_<date>_<time>.mat', '../data/problem_1_sim.mat')   % Tasks 1, 2
  plot_bonus1_run('../data/bonus_1_robot_<date>_<time>.mat', '../data/bonus_1_sim.mat')      % Bonus 1
  ```
- **All report figures and tables:**
  ```matlab
  save_results
  ```
  - First edit the run lists at the top of `save_results.m` (`runs` and `bonus_runs`) to name **your** saved run files in `project2/data/`. It also needs the three simulation files, so run `problem_1`, `problem_2` and `bonus_1` once beforehand.
  - It redraws those runs and the simulations, and saves PNGs to `project2/data/figures/<run>/`, plus `results_table.csv` and `bonus_1_results_table.csv`.
  - It doesn't touch the robot.

---

## 9. Troubleshooting

| Message | Cause, and what to do |
|---|---|
| `No free serial port` / `Set DXL_PORT to the verified U2D2 COM port` | The port is still held by a crashed run: **restart MATLAB**. Or the U2D2 isn't plugged in. |
| `Several ports available` | Unplug other serial devices, so only the U2D2 is left. |
| `There is no status packet!` | A motor didn't answer. Short dropouts are retried automatically (`read_joints.m`). If it keeps happening: switch the 12 V off and on, reseat the motor cables, restart MATLAB, and run `ping_motors`. |
| `... was edited after the last simulation` | Run the simulation script (`problem_1`, `problem_2` or `bonus_1`) first. |
| `Mean sample time` about 0.048 s instead of 0.020 s | Set the latency timer to 1 ms for that COM port (section 3). |
| Warnings about `g_used_port_num`, `g_is_using`, `packetData` | Harmless SDK warnings. Ignore them. |

## 10. Safety

- Keep a hand near the arm during every robot run, and be ready to switch off the 12 V supply.
- Support the arm by hand at both prompts. Zero current means the arm falls.
- Check every new gain set in simulation first, and raise gains in small steps.
- `system_ID.m` (the TA's identification run) moves the arm aggressively. We did not use it.
