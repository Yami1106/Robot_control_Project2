# Bonus Task 1: workspace control (notes for the report)

Collected 2026-12-07. Robot runs are on arm C (COM9), 20 ms loop.

**1. Kinematics (`workspace_kinematics.m`)**
- x = [p; φ], with φ = q2 + q3 + q4. Geometry from p(1:6) = [a0 d1 a1 d2 a2 ℓe] = [0.012 0.0595 0.024 0.128 0.124 0.126] m.
- FK_fun simplified with angle-sum identities:
  - r = a1·c2 + d2·s2 + a2·c23 + ℓe·c234 (horizontal reach)
  - px = a0 + c1·r, py = s1·r
  - pz = d1 − a1·s2 + d2·c2 − a2·s23 − ℓe·s234
- Jₐ and J̇ₐ are written out analytically (chain rule).
  - Check, done only as a test: they match central finite differences to about 1e-9 over 200 random states, and x matches FK_fun to 1e-16.
- At q(0) = [0 0 0 π/4], the end effector is at [0.2491 0 0.0984], 1.83 mm from x_d(0).

**2. Singularities (hand derivation, checked numerically to 4e-18)**

    det Jₐ = r · a2 · (a1·sin q3 + d2·cos q3)

1. **r = 0:** the end effector is on the vertical axis of joint 1, so q1 doesn't move it.
2. **a1·sin q3 + d2·cos q3 = 0, i.e. q3 = −1.385 rad (−79.4°) or 1.756 rad (100.6°):** links 2 and 3 are lined up, stretched or folded back, so the arm can't move the wrist along that line. It doesn't depend on q4, because φ is a coordinate.

At either one, Jₐ⁻¹ doesn't exist, so neither do M̃, C̃ or Ñ, and the control law is undefined.

**3. Controller (`workspace_controller.m`)**, from the lecture notes, with J† = Jₐ⁻¹ because Jₐ is square:
- M̃ = Jₐ⁻ᵀ·M·Jₐ⁻¹
- C̃ = Jₐ⁻ᵀ·(M·d/dt(Jₐ⁻¹) + C·Jₐ⁻¹), with d/dt(Jₐ⁻¹) = −Jₐ⁻¹·J̇ₐ·Jₐ⁻¹
- Ñ = Jₐ⁻ᵀ·(G + Fv·q̇)
- F = M̃·(ẍ_d + Kd·ė + Kp·e) + C̃·ẋ + Ñ, and τ = Jₐᵀ·F
- Error dynamics: ë + Kd·ė + Kp·e = 0.

Kp and Kd are per workspace coordinate [px py pz φ], **not per joint**.

**4. Simulation (`bonus_1.m`, Ts = 0.01, held torque)**

| Kp | Kd | Position RMSE, 5–10 s | Other |
|---|---|---|---|
| [100 100 100 100] | 20 | 0.23 mm | Max error after 1 s: px 0.36 mm, py 0.05, pz 0.10, φ 5.3 mrad. det Jₐ between 2.0e-3 and 3.8e-3 |
| [45 25 5 5] | [13.4 10 20 20] | 0.70 mm | φ error never settles (−0.022 to +0.012 rad). With Kd ≫ 2√Kp, the slow root is at −0.25 1/s (≈4 s time constant) |
| [45 25 30 30] | 2√Kp | 0.53 mm | |
| **[45 25 50 100]** | **2√Kp** | **0.50 mm** | **Final gains.** Max φ error 0.005 rad; peak torques ≤ 0.75 Nm |
| [45 25 200 1000] | 2√Kp | 0.47 mm | Fine in this simulation, but see 6 |

The joints stay well inside the limits: q1 −0.30 to 0.27, q2 −0.79 to 0.03, q3 −0.03 to 0.61, q4 0.58 to 1.1 rad. The fastest joint moves at 0.5 rad/s.

**Why Task 1's controller can't track the circle:** it regulates joint angles. It would need inverse kinematics to turn x_d(t) into q_d(t), q̇_d and q̈_d.

**5. Robot runs.** RMSE is over the second revolution, 5–10 s.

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

**6. Why the robot is so far from the simulation**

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

**7. Tried and dropped**
- **Coulomb friction compensation** (Fc·tanh(e_q/0.01) in Ñ, with Fc = [0.01 0.18 0.13 0.05] Nm).
  - In the delay-aware simulation with friction, RMSE went from 63 to 38 mm and joint 3 reached 0.35 rad.
  - Dropped by decision (it changes the model). None of the saved robot logs includes it.
- **Gravity scaling** of joints 3 and 4 (0.75 / 0.65): the arm dropped (16:18). Removed.
- **Re-identifying the model with `system_ID.m`:** considered, not done. The TA's estimator needs CasADi (not installed). It also wouldn't model static friction.
- **10 ms loop:** no improvement in the friction simulation (see table 6).

**8. Files**
- **Code:** `workspace_kinematics.m`, `workspace_controller.m`, `bonus_1.m`, `bonus_1_robot.m`, `plot_bonus1_run.m`, `plot_bonus1_sim.m`.
- **Data:** every run in `data/bonus_1_robot_*.mat`.
- **Figures and table:** `data/figures/bonus_1_sim/`, `data/figures/bonus_1_robot_20261207_160711/`, `data/figures/bonus_1_robot_20261207_162352/` and `data/bonus_1_results_table.csv`, all from `save_results.m`.
