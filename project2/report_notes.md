# Project 2: notes for the report

Facts collected on 2026-12-06, to help write the report. All numbers come from
the saved `.mat` files in `project2/data/`; run names are `problem_X_robot_<date>_<HHMMSS>`.
Errors are e = q_des − q, in rad.

Task (PDF §2.2 and §4.6):
- Start at q(0) = [0.1 0.1 0.1 0] and go to q_des = [0.50 −0.35 0.30 0.15].
- q̇_des = q̈_des = 0, tf = 10 s.
- Ts = 0.01 s in simulation.

---

## 1. Controllers as implemented

**Task 1, computed torque (`inverse_controller.m`)**

    τ = M(q)·(q̈_des + Kd·ė + Kp·e) + C(q,q̇)·q̇ + g(q) + Fv·q̇

- This gives the error dynamics ë + Kd·ė + Kp·e = 0.
- Each joint is critically damped when Kd = 2√Kp.
- The Fv·q̇ term uses `pf`:
  - In simulation, `pf` is the identified value, because the simulated plant has viscous friction.
  - On the robot, `pf_ctrl = 0`. Section 4 explains why.

**Task 2, robust control (`robust_controller.m`, Siciliano §8.5.3)**

    τ = M̂·y + n̂,     y = q̈_des + Kd·ė + Kp·e + w

- M̂ and n̂ are the nominal model (M_fun, C_fun, G_fun).
- ξ = [e; ė], H = [0 I; −Kp −Kd], D = [0; I].
- Q solves HᵀQ + QH = −P with P = I. It is solved as a linear system with `kron`, because the Control System Toolbox isn't installed.
- z = DᵀQξ.
- w = ρ·z/‖z‖ when ‖z‖ > ε, and w = ρ·z/ε inside the boundary layer.

**Simulation (`problem_1.m`, `problem_2.m`)**
- Same structure as `forward_dynamics.m`: RK4 with Ts = 0.01, and the torque computed once per sample and held for the step.
- Task 2: the simulated plant has the true inertia 1.2·M(q), while the controller uses the nominal M(q). This is the mismatch §3.2 asks for.

**Robot (`problem_1_robot.m`, `problem_2_robot.m`)**
- Same structure as `example_current_control.m`.
- The arm moves to q(0) in position mode (3 s), then switches to current mode while supported by hand. The gravity-holding current is written right after the switch.
- Each sample: `getJointsReadings` (measured q and q̇, the servo's own velocity), the same controller function as in simulation, saturation at ±2 Nm, `torque_to_current`, mA, `writeCurrents`.
- tic/toc loop with Ts = 0.02 s. The achieved dt is logged at every sample.
- Every run is logged to a `.mat` file: time, dt, q, q̇, measured current, commanded τ, gains (and w for Task 2).
- The robot scripts load Kp, Kd, ρ and ε from the simulation's saved file, so every gain set was run in simulation first (§4.5) and plotted against the simulation for the same gains (§4.7).
- Safety (`safety_check.m`): the run stops on a joint limit (|q| > 1.6 rad, 1.8 for joint 4), |q̇| > 3 rad/s, the torque at the cap for 0.2 s, or a NaN.

---

## 2. Model numbers that explain most of the behaviour

From `identification_result.mat`, at q(0):

| | Joint 1 | Joint 2 | Joint 3 | Joint 4 |
|---|---|---|---|---|
| M_ii [kg·m²] | 0.0111 | 0.0465 | 0.0076 | 0.0008 |
| G(q0) [Nm] | 0 | −0.57 | −0.45 | −0.12 |
| Identified Fv | 0 | 0.81 | 0.14 | 0 |

- Gearbox static friction on the real arm is roughly [~0.02, 0.26, 0.18, 0.035] Nm.
- The controller's push on top of gravity is M·Kp·e. Because M33 and M44 are tiny, the push on joints 3 and 4 stays below static friction unless Kp is very large, so a joint stops wherever M_ii·Kp·|e| < friction.
- Fv/M has a fast mode: the eigenvalues of M⁻¹·Fv are about 250 and 21 1/s. That's faster than 1/Ts = 100 1/s.

---

## 3. Simulation results

**3.1 Effect of holding the torque for 10 ms.** Kp = [16 20 20 20], Kd = 2√Kp:
- **Held for 10 ms, as in the template:** joints 1 and 2 follow the ideal critically damped curve. Joints 3 and 4 deviate by up to 0.067 and 0.18 rad, with overshoot of 0.06 and 0.13 rad.
- **Recomputed at every RK4 stage, as a test:** all four joints match the ideal curve to 1e-7 rad.
- **Plant without friction:** joints 3 and 4 match to within 0.005 rad.
- **Conclusion:** with a held torque, the friction cancellation in the fast Fv/M mode (~250 1/s) is wrong within the step. The held version is the one used, because it follows the template.

**3.2 Final gains** Kp = [100 63.5 220 1100], Kd = [8 11 20 45], held torque, Ts = 0.01:

| | Overshoot j1–j4 [rad] | 2% settling [s] | RMSE [rad] | Peak τ [Nm] |
|---|---|---|---|---|
| Task 1 (`problem_1_sim.mat`) | 0.11 / 0.035 / 0.083 / 0.068 | 0.82 / 0.80 / 1.6 / 1.5 | 0.041 / 0.053 / 0.027 / 0.012 | 0.44 / 2.2 / 0.60 / 0.19 |
| Task 2, ρ = 5, ε = 0.001, plant 1.2·M (`problem_2_sim.mat`) | 0.07 / 0 / 0.057 / 0.057 | 2.6 / 0.55 / 0.81 / 0.85 | 0.043 / 0.056 / 0.023 / 0.010 | 0.47 / 2.1 / 0.55 / 0.18 |

Both simulations end with zero error.

**3.3 Robust term vs ρ and ε.** Final gains, plant 1.2·M, scratch simulations:

| ρ | ε | Overshoot j1–j4 [rad] |
|---|---|---|
| 0 (plain computed torque) | — | 0.12 / 0.047 / 0.061 / 0.059 |
| 1 | 0.05 | 0.11 / 0.038 / 0.061 / 0.059 |
| 5 | 0.05 | 0.071 / 0.009 / 0.057 / 0.057 |
| 20 | 0.05 | 0 / 0 / 0.036 / 0.049 |
| 5 | 0.001 | 0.07 / 0 / 0.057 / 0.057 |
| 10 | 0.001 | 0.02 / 0 / 0.050 / 0.055 |
| 20 | 0.001 | 0 / 0 / 0.031 / 0.050 |

Larger ρ removes the overshoot caused by the inertia error. All cases were stable.

---

## 4. Robot experiments, Task 1: what was tried and what happened

Runs were done on three arms (A, B, C).
- A: COM6, runs 16:24 to 17:16.
- B: COM7, runs 17:34 to 18:22.
- C: COM9, runs 20:36 to 21:16.
- One more arm (COM8) had a cable fault: only motor ID 11 answered a ping, so it wasn't used.
- The 16:10 file is not a valid run (unsupervised), so leave it out.

**4.1 First runs, uniform gains (arm A, velocity from position differences).**

| Run | Kp | Kd | Final e |
|---|---|---|---|
| 162440 | [16 25 64 64] | [8 10 16 16] | [0.19 −0.25 0.18 0.16] |
| 163031 | [9 16 49 49] | [6 8 14 14] | [0.21 −0.49 0.17 0.19] |

- Joint 1 moved part-way. Joint 2 barely moved or didn't move at all. Joint 3 never moved. Joint 4 drifted the wrong way.
- At the end of 163031, the push beyond gravity was 0.27 Nm on joint 2 (about its friction, 0.26), 0.02 Nm on joint 3 (friction ≈ 0.18) and 0.008 Nm on joint 4 (friction ≈ 0.035).

**4.2 Viscous friction compensation (pf_ctrl = identified Fv).**

| Run | Kp | Kd | Result |
|---|---|---|---|
| 164236 | [9 16 49 49] | [6 8 14 14] | Final e [0.067 −0.49 0.19 0.14]: joint 2 still didn't move |
| 164501 | [16 28 50 50] | — | Joint 2 ran away backward past its target to −1.68 rad in 0.5 s; the joint-limit stop ended the run |

- In 164501 joint 2 reached q̇ ≈ −6 rad/s. The compensation term Fv2·q̇ ≈ −4.9 Nm outweighed the Kd braking (≈ +2.9 Nm), so the torque stayed saturated at −1.5 Nm.
- The real arm accelerated freely, so its real viscous friction is much smaller than 0.81. The identified Fv mostly reflects static friction.
- The compensation works like negative damping: the effective damping is M_ii·Kd − Fv.
- **Decision:** `pf_ctrl = 0` on the robot for all later runs.

**4.3 Velocity signal.**
- Early runs computed q̇ from position differences over 20 ms. At rest that reading jumps by ±0.077 rad/s, which is exactly one encoder count (2π/4096 rad) per 20 ms. Each jump puts ~0.03 Nm of noise on joint 2's torque.
- In the same run, the servo's velocity reading was exactly 0 at rest.
- Switched to the measured velocity from `getJointsReadings`, as PDF §4.6 requires. That removes the jitter at rest, but the servo velocity lags 2–3 samples, which matters for high Kd (see 4.6).

**4.4 Arm A, servo velocity, uniform gains.**

| Run | Kp | Final e |
|---|---|---|
| 165911 | [16 20 20 20] | [0.078 −0.29 0.20 0.19] |
| 171036 | [16 20 20 20] | [0.015 −0.32 0.20 0.23] |
| 171242 | [16 22 25 25] | [0.018 −0.30 0.20 0.22] |
| 171625 | [20 30 80 80] | [0.034 −0.30 0.20 0.15] |

Same pattern: joint 1 reaches the target, joint 2 stops about 0.3 rad short, joint 3 doesn't move, and joint 4 sags.

**4.5 Sample time (arm B).**
- Runs 173405 to 180428 looped at **48 ms instead of 20 ms**, so each run lasted 24 s.
- The cause was the USB-serial adapter's 16 ms latency timer. Each sample does three bus reads, and 3 × 16 = 48 ms.
- Setting the latency timer to 1 ms (Device Manager, COM port, Advanced) gave 20.0 ms from run 181034 onward. Max dt was 20.0–20.4 ms.

**4.6 Joint-by-joint tuning (arm B), the other joints at Kp = 1.**

Joint 1 (Kp₂₋₄ = 1):

| Kp₁ | 15 | 20 | 30 | 35 | 45 | 55 | 70 | 90 |
|---|---|---|---|---|---|---|---|---|
| Final e₁ | 0.16 | 0.11–0.12 | 0.081 | 0.063 | 0.034 | 0.021–0.029 | 0.015 | 0.011 |

Joint 2 (Kp₁ = 80–100), 20 ms runs:

| Kp₂ | 15 | 17.5 | 20 | 30 | 35 | 40 | 55 |
|---|---|---|---|---|---|---|---|
| Final e₂ | −0.17 | −0.088 / −0.12 | −0.16 | −0.080 | −0.059 | −0.054 | −0.039 |

- **Joints 3 and 4 get thrown around:** with Kp₃ = Kp₄ = 1 they have almost no holding force, so joint 2's motion moves them. In 181735, e₃ grew to 0.42; in 175734, e₃ reached 1.3.
- **Startup lurch:** the q_des step gives a large initial torque (joint 2: −1.7 to −1.8 Nm). Joint 2 lurches at up to 2 rad/s, and its torque flips sign several times in the first ~0.6 s (−1.8, +0.2, −0.8, +0.1 Nm). That's the stop-start "jitter".
- **Why the torque flips:** the servo velocity lags 40–60 ms, so the Kd braking arrives late.
- **After the lurch:** every joint stands still. Position stays within 1 encoder count and the current is steady.

**4.7 Final tuning (arm C).** Joint 1 at Kp = 100, then joints 2, 3 and 4 raised in turn:

| Run | Kp | Kd | Final e |
|---|---|---|---|
| 203639 | [100 1 1 1] | [20 2 2 2] | [0.0045 −0.46 0.18 0.20] |
| 204209 | [100 50 1 1] | 2√Kp | [0.0015 −0.057 0.33 1.4] (joint 4 flopped, Kp₄ = 1) |
| 204432 | [100 50 15 1] | 2√Kp | [0.003 −0.074 0.30 0.28] |
| 204906 | [100 50 100 100] | 2√Kp | [0.0015 −0.12 0.16 0.18] |
| 205133 | [100 60 200 250] | 2√Kp | [−0.0016 −0.11 0.051 0.17] |
| 205636 | [100 63.2 220 400] | 2√Kp | [0.003 −0.095 0.0024 0.16] |
| 205948 | [100 63.2 220 700] | 2√Kp | [0.0015 −0.048 −0.11 0.20] |
| 210157 | [100 63.2 220 1000] | 2√Kp | [−0.0016 −0.074 −0.067 0.11] |
| 210515 | [100 63.2 220 1100] | 2√Kp | [0.0091 −0.10 −0.0022 0.063] |
| **210559** | [100 63.5 220 1100] | [20 15.9 29.7 66.3] (2√Kp) | **[0.0061 −0.029 −0.033 0.063]**, RMSE [0.048 0.069 0.037 0.063] |
| **211024** | [100 63.5 220 1100] | **[8 11 20 45]** | **[0.0015 −0.080 −0.047 0.087]**, RMSE [0.045 0.096 0.049 0.088] |

- **Kp₃ ≈ 200–220** brought e₃ from ~0.3 down to ~0.03. Above that, joint 3 overshot and stopped on the other side (e₃ < 0).
- **Kp₄** only helped in the hundreds to thousands (0.16 at Kp₄ = 400, 0.063 at 1100), because M44 is tiny.
- **210559 (Kd = 2√Kp):**
  - Joint 1 kept a small steady oscillation for the whole run (q̇ about ±0.1 rad/s, roughly 2 Hz).
  - Joints 2–4 buzzed at about 6–8 Hz for the first ~0.8 s before friction stopped them.
  - Cause: high Kd acting on the lagged servo velocity. Joint 1 has almost no friction to stop it.
- **211024 (Kd lowered to [8 11 20 45]):** joint 1's oscillation went away (final e₁ = 0.0015). Joints 2–4 ended a bit farther away, because the run stops inside the friction band and lands somewhat differently each time. **This is the run used for the Task 1 vs Task 2 comparison.**
- **Torque, robot vs simulation, at rest:** joints 3 and 4 hold with less torque on the robot than the model predicts (−0.36 vs −0.45 Nm, and −0.09 vs −0.12 Nm). So the model's gravity on those joints is higher than the real arm's.
- **Torque mapping check:** the commanded torque and the torque from measured current (`current_to_torque`) match closely.

---

## 5. Robot experiments, Task 2: robust control

All three runs: same gains, Kp = [100 63.5 220 1100], Kd = [8 11 20 45], 20 ms loop.

**Final error [rad]**

| Joint | Task 1 (211024) | Task 2, ρ 5, ε 0.05 (211419) | Task 2, ρ 5, ε 0.001 (211654) | Task 2 (ε 0.001) vs Task 1 |
|---|---|---|---|---|
| 1 | 0.0015 | 0.0015 | 0.0061 | worse (still small) |
| 2 | −0.080 | −0.077 | −0.072 | −10% |
| 3 | −0.047 | −0.031 | 0.022 | −53% |
| 4 | 0.087 | 0.083 | 0.053 | −39% |

**RMSE [rad]**

| Joint | Task 1 | Task 2, ε 0.05 | Task 2, ε 0.001 | Task 2 (ε 0.001) vs Task 1 |
|---|---|---|---|---|
| 1 | 0.045 | 0.044 | 0.045 | same |
| 2 | 0.097 | 0.095 | 0.098 | same |
| 3 | 0.049 | 0.035 | 0.027 | −44% |
| 4 | 0.088 | 0.083 | 0.054 | −39% |

Observations:
- **With ε = 0.05 the robust term was almost off at the end.** Final ‖w‖ = 0.06 rad/s², worth about 0.003 Nm on joint 2.
  - With these gains, ‖z‖ was only about 6·10⁻⁴ at the remaining errors, far inside the boundary layer.
  - Inside the layer, w = ρ·z/ε ≈ 1% of ρ.
- **With ε = 0.001, w stayed at its full size** (‖w‖ = 5) until the end. Joints 3 and 4 then improved clearly. These are the joints with the largest model error relative to their tiny inertia, which is the uncertainty η that w is designed to counter.
- **Joint 2 improved only slightly:** M22·ρ ≈ 0.0465 × 5 ≈ 0.23 Nm, which is still below its ~0.26 Nm static friction.
- **Cost of the small ε, chattering:**
  - Joint 1 kept moving in the second half (q̇ spread 0.13 rad/s, torque spread 0.04 Nm).
  - Joint 2's torque fluctuated (spread 0.03 Nm).
  - The cause is w flipping direction as z changes sign. That's the usual trade-off of the boundary layer: small ε gives a stronger push but more chatter.
- **Not tried yet:** ε = 0.005, and ρ = 10 or 20.

---

## 6. Points for the analysis section (§5 of the PDF)

- **RMSE and final error, both controllers, robot vs simulation:** in sections 3.2, 4.7 and 5. The simulation ends at zero error. The robot stops inside each joint's friction band.
- **Why the robot differs from the simulation:**
  - **Static friction:** not in the model, and the main cause of the remaining errors.
  - **Tiny modelled inertias:** M33 and M44 make M·Kp·e small, so Kp has to be very large on joints 3 and 4.
  - **Gravity mismatch:** see section 4.7.
  - **Identified Fv:** it's really static friction, and compensating it made joint 2 run away.
  - **Sample time:** 20 ms on the robot vs 10 ms in simulation, plus the servo velocity lag, which limits Kd (oscillation in 210559).
  - **Startup lurch:** from the step set point.
- **Gain changes on the robot and why:** joint-by-joint tuning (4.6–4.7), Kp raised until each joint broke free of friction, and Kd lowered to stop the oscillation.
- **Computed torque vs robust:** robust is better on joints 3 and 4 (about 40–50% lower error) but chatters with a small ε. Section 5 has the details.
- **Torque-to-current mapping:** the commanded torque and the torque from measured current agree, so the mapping wasn't changed.
- **Model:** not re-identified. `system_ID.m` was not run.

## 7. Files

- **Code (`project2/code/`):**
  - Controllers: `inverse_controller.m`, `robust_controller.m`.
  - Scripts: `problem_1.m`, `problem_2.m`, `problem_1_robot.m`, `problem_2_robot.m`.
  - Helpers: `setup_project2`, `robot_start`, `robot_stop`, `read_joints`, `find_port`, `check_gains`, `safety_check`, `plot_results`, `plot_robot_run`, `save_results`, `ping_motors`.
- **Data (`project2/data/`):** every run's `.mat` file and `results_table.csv`.
- **Figures (`project2/data/figures/<run>/`):** made with `save_results.m`.

---

## 8. Bonus Task 1: workspace control

Collected 2026-12-07. Robot runs are on arm C (COM9), 20 ms loop.

**8.1 Kinematics (`workspace_kinematics.m`)**
- x = [p; φ], with φ = q2 + q3 + q4. Geometry from p(1:6) = [a0 d1 a1 d2 a2 ℓe] = [0.012 0.0595 0.024 0.128 0.124 0.126] m.
- FK_fun simplified with angle-sum identities:
  - r = a1·c2 + d2·s2 + a2·c23 + ℓe·c234 (horizontal reach)
  - px = a0 + c1·r, py = s1·r
  - pz = d1 − a1·s2 + d2·c2 − a2·s23 − ℓe·s234
- Jₐ and J̇ₐ are written out analytically (chain rule).
  - Check, done only as a test: they match central finite differences to about 1e-9 over 200 random states, and x matches FK_fun to 1e-16.
- At q(0) = [0 0 0 π/4], the end effector is at [0.2491 0 0.0984], 1.83 mm from x_d(0).

**8.2 Singularities (hand derivation, checked numerically to 4e-18)**

    det Jₐ = r · a2 · (a1·sin q3 + d2·cos q3)

1. **r = 0:** the end effector is on the vertical axis of joint 1, so q1 doesn't move it.
2. **a1·sin q3 + d2·cos q3 = 0, i.e. q3 = −1.385 rad (−79.4°) or 1.756 rad (100.6°):** links 2 and 3 are lined up, stretched or folded back, so the arm can't move the wrist along that line. It doesn't depend on q4, because φ is a coordinate.

At either one, Jₐ⁻¹ doesn't exist, so neither do M̃, C̃ or Ñ, and the control law is undefined.

**8.3 Controller (`workspace_controller.m`)**, from the lecture notes, with J† = Jₐ⁻¹ because Jₐ is square:
- M̃ = Jₐ⁻ᵀ·M·Jₐ⁻¹
- C̃ = Jₐ⁻ᵀ·(M·d/dt(Jₐ⁻¹) + C·Jₐ⁻¹), with d/dt(Jₐ⁻¹) = −Jₐ⁻¹·J̇ₐ·Jₐ⁻¹
- Ñ = Jₐ⁻ᵀ·(G + Fv·q̇)
- F = M̃·(ẍ_d + Kd·ė + Kp·e) + C̃·ẋ + Ñ, and τ = Jₐᵀ·F
- Error dynamics: ë + Kd·ė + Kp·e = 0.

Kp and Kd are per workspace coordinate [px py pz φ], **not per joint**.

**8.4 Simulation (`bonus_1.m`, Ts = 0.01, held torque)**

| Kp | Kd | Position RMSE, 5–10 s | Other |
|---|---|---|---|
| [100 100 100 100] | 20 | 0.23 mm | Max error after 1 s: px 0.36 mm, py 0.05, pz 0.10, φ 5.3 mrad. det Jₐ between 2.0e-3 and 3.8e-3 |
| [45 25 5 5] | [13.4 10 20 20] | 0.70 mm | φ error never settles (−0.022 to +0.012 rad). With Kd ≫ 2√Kp, the slow root is at −0.25 1/s (≈4 s time constant) |
| [45 25 30 30] | 2√Kp | 0.53 mm | |
| **[45 25 50 100]** | **2√Kp** | **0.50 mm** | **Final gains.** Max φ error 0.005 rad; peak torques ≤ 0.75 Nm |
| [45 25 200 1000] | 2√Kp | 0.47 mm | Fine in this simulation, but see 8.6 |

The joints stay well inside the limits: q1 −0.30 to 0.27, q2 −0.79 to 0.03, q3 −0.03 to 0.61, q4 0.58 to 1.1 rad. The fastest joint moves at 0.5 rad/s.

**Why Task 1's controller can't track the circle:** it regulates joint angles. It would need inverse kinematics to turn x_d(t) into q_d(t), q̇_d and q̈_d.

**8.5 Robot runs.** RMSE is over the second revolution, 5–10 s.

| Runs | Kp [px py pz φ] | Result |
|---|---|---|
| 15:33–15:45 | px 1→45, py 1→25, pz and φ = 1 | Ran 10 s. RMSE 107–192 mm. **Joint 3 never moved** (0.00–0.03 rad); φ error up to 0.7–1.4 rad (the wrist folds) |
| 15:47 | [45 25 75 1] | Joint 4 stuck (q̇₄ ≈ 0), so the φ error grew. Joint 2 lurched (up to 2.3 rad/s) to −1.6 rad; **joint-limit stop at 2.5 s** |
| 15:49, 15:50 | [45 25 2 1], [45 25 2 2] | RMSE 163 and 167 mm; joint 3 stuck |
| 15:59 | [45 25 50 100] | Joint 3 stuck, joint 4 sagged from 0.79 to 0.25, joint 2 leaned back to −1.1 rad. **Singularity stop at 7.0 s** (det Jₐ = 4.1e-4) |
| 16:03 | [45 25 200 1000] | Joint 2's torque swung between ±2 Nm from the first sample; joint 3 hit −3 rad/s. **Speed stop at 0.30 s** |
| 16:05 | [45 25 200 500] | Speed stop at 0.4 s (joints 2 and 3 above 3 rad/s) |
| **16:07** | **[45 25 50 100]** | **Full 10 s. RMSE 125 mm.** Position error mean 92 mm, max 190 mm. Max φ error 1.07 rad. Joint 3 −0.01 to 0.02 rad |
| 16:18 | [45 25 50 100], with gravity on joints 3 and 4 scaled by 0.75 and 0.65 | **The arm dropped:** joint 3 fell to −0.56 rad at 2.6 rad/s; stop at 0.4 s. The scale was removed |
| 16:22:40 | [45 25 50 100] | Stopped at 0.5 s: joint 3 dropped to −0.41 rad |
| **16:23:52** | **[45 25 50 100]** | **Full 10 s. RMSE 105 mm (best robot run).** Final error [−0.024 0.011 −0.043] m, φ 0.38 rad; max φ error 0.82 rad |

What happens in a full run (16:07):
- The position error rises and falls with each lap: 14, 130 (2.5 s), 35 (5 s), 190 (8 s), then 59 mm.
- The error at t = 10 s is small only because the circle returns near its start point there. The RMSE is the number to report.
- Joints 1 and 2 do all the moving. Joint 3 stays still, and joint 4 sags (0.79 → 0.38 rad).

**8.6 Why the robot is so far from the simulation**

1. **Joint 3 is held by static friction** (~0.18 Nm). At stable gains, the joint-space push from the workspace PD (M·Jₐ⁻¹·Kp·e) is small on joints 3 and 4, because M33 and M44 are tiny. The same mechanism as Task 1.
2. **Gain ceiling from delay and coupling.** pz and φ = q2 + q3 + q4 both involve joint 2, so high pz and φ gains put large, high-Kd feedback on joint 2. With the 20 ms loop and the servo velocity lagging about 40 ms, that feedback arrives late and drives an oscillation (16:03, 16:05).
   - **Delay-aware simulation** (20 ms loop, velocity 2 samples late, 2 Nm cap, no friction):
     - [45 25 50 100] is stable.
     - [45 25 200 1000] is unstable at 0.20 s (the robot stopped at 0.30 s).
     - [45 25 200 500] is unstable at 0.60 s; [45 25 100 300] at 0.64 s; [45 25 50 200] at 0.66 s.
   - **Lower Kd doesn't help:** [45 25 200 1000] with Kd = [13.4 10 5 10] is still unstable at 0.24 s. The high Kp itself is the problem.
   - **A 10 ms loop (20 ms lag) doesn't help either:** [45 25 200 1000] is unstable at 0.33 s.
3. **Friction is the main limit.** Delay-aware simulation with Coulomb friction ≈ [0.02 0.26 0.18 0.035] Nm in the plant:

   | Kp | Loop | Position RMSE, 5–10 s | Joint 3 range |
   |---|---|---|---|
   | [45 25 50 100] | 20 ms | 63 mm | stuck |
   | [45 25 50 100] | 10 ms | 64 mm | stuck |
   | [45 25 25 25] | 20 ms | 99 mm | stuck |
   | [45 25 100 300] | 10 ms | 78 mm | 0–0.22 rad, joints up to 2.1 rad/s |

   Without friction, the error is 0.5 mm. With friction, it's 63 mm, and halving the sample time doesn't change it.
4. **Wrist gravity.** In Task 1, the robot held joints 3 and 4 with about 0.75× and 0.63× the model's gravity torque (median of 17 settled runs; the spread is wide because of friction). So the model over-compensates the wrist, which fits the sag on joint 4.

**8.7 Tried and dropped**
- **Coulomb friction compensation** (Fc·tanh(e_q/0.01) in Ñ, with Fc = [0.01 0.18 0.13 0.05] Nm).
  - In the delay-aware simulation with friction, RMSE went from 63 to 38 mm and joint 3 reached 0.35 rad.
  - Dropped by decision (it changes the model). None of the saved robot logs includes it.
- **Gravity scaling** of joints 3 and 4 (0.75 / 0.65): the arm dropped (16:18). Removed.
- **Re-identifying the model with `system_ID.m`:** considered, not done. The TA's estimator needs CasADi (not installed). It also wouldn't model static friction.
- **10 ms loop:** no improvement in the friction simulation (see table 8.6).

**8.8 Files**
- **Code:** `workspace_kinematics.m`, `workspace_controller.m`, `bonus_1.m`, `bonus_1_robot.m`, `plot_bonus1_run.m`, `plot_bonus1_sim.m`.
- **Data:** every run in `data/bonus_1_robot_*.mat`.
- **Figures and table:** `data/figures/bonus_1_sim/`, `data/figures/bonus_1_robot_20261207_160711/`, `data/figures/bonus_1_robot_20261207_162352/` and `data/bonus_1_results_table.csv`, all from `save_results.m`.
