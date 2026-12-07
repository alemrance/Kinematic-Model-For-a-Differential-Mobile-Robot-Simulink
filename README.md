# Differential Drive Mobile Robot – Simulink Test Kit

A step-by-step Simulink test kit for differential drive mobile robots. The goal is to model kinematics, actuators, sensors, localization, planning and control in simulation, so that real-world behavior can be anticipated **before working on hardware**.

> **Status:** Work in progress. Task 1 (robot model) and Task 2 (localization with EKF) are complete; see the [Roadmap](#roadmap).

---

## Requirements

- MATLAB & Simulink **R2026a**
- Robotics System Toolbox (Differential Drive Kinematic Model block)
- Navigation Toolbox (planned for later tasks)

## Getting Started

1. Clone the repository and open the folder in MATLAB (keep it as the *Current Folder*).
2. Load the parameters:
   ```matlab
   init_robot
   ```
   > Tip: set *Model Settings → Model Properties → Callbacks → InitFcn* to `init_robot` so it runs automatically before every simulation.
3. Run the model and generate the result figures:
   ```matlab
   out = sim('mobile_robot_model');
   plot_results
   ```
   `plot_results` prints an error summary table, the EKF consistency (±1/2/3σ) table and the gyro bias estimate, and saves all figures to `images/`.
4. Optional – EKF Q/R tuning study (about 10 simulations):
   ```matlab
   tune_ekf
   ```

## Parameters (`init_robot.m`)

| Parameter | Value | Description |
|---|---|---|
| `r` | 0.045 m | Wheel radius |
| `L` | 0.2194 m | Track width (distance between wheels) |
| `x0` | [0; 0; 0] | Initial pose [x; y; θ] |
| `Ts` | 0.01 s | Base sample time: simulation, encoders, gyro, EKF (fixed-step, ode4) |
| `posSensor` | `'demo'` | Absolute position sensor profile (see below) |
| `sig_pos` | profile | Position sensor noise σ [m] |
| `Ts_pos` | profile | Position sensor sample time [s] |
| `ekf_sig_v` | 0.02 m/s | Forward velocity noise the EKF assumes (Q) |
| `ekf_sig_w` | 0.02 rad/s | Gyro white noise the EKF assumes (Q) |
| `ekf_sig_b` | 1e-4 rad/s/√s | Gyro bias random walk the EKF assumes (Q) |
| `ekf_sig_pos` | `sig_pos` | Position sensor noise the EKF assumes (R); kept separate from the true `sig_pos` so mismatch can be tested |

**Position sensor profiles** – the sensor is modeled generically as *true position + Gaussian noise, sampled every `Ts_pos`*, so one block covers several real technologies:

| Profile | σ | Rate | Represents |
|---|---|---|---|
| `demo` | 0.10 m | 1 Hz | Teaching setting – drift between updates is clearly visible |
| `uwb` | 0.10 m | 10 Hz | UWB indoor positioning |
| `rtk` | 0.02 m | 10 Hz | RTK-GNSS (outdoor) |
| `lidar_loc` | 0.03 m | 10 Hz | Lidar map-based localization (AMCL / scan matching) |

## Model Overview

The model is split into five subsystems connected through ports (no Goto/From blocks), and the logged signals are written to the workspace at the top level:

```
Command ──v, ω──► Robot ──state, stateDot, wL, wR──► Sensors ──wL_meas, wR_meas, w_gyro, pos_meas──► Estimation
                    │                                                                                    │
                    └──state──────────────────────► Analysis ◄──pose_odom, pose_gyro, pose_ekf───────────┘
```

Signal flow inside the subsystems:

```
v, ω ─► Inverse kinematics ─► Motor lag + saturation ─► Diff Drive Kinematic Model ─► ground-truth pose
                                     │                                    │
                           encoders + noise                 gyro (ω + noise + bias)      position sensor
                                     │                                    │            (x, y + noise, every Ts_pos)
                                     ▼                                    ▼                       │
              Odometry (encoders) │ Odometry + gyro │ EKF (encoders + gyro + position sensor) ◄─────┘
                                     └──────── estimated poses ─► error vs. ground truth
```

| Block | Purpose |
|---|---|
| Inverse kinematics (MATLAB Function) | Converts linear/angular velocity (v, ω) into left/right wheel speeds |
| Transfer Fcn + Saturation | First-order motor response (τ = 0.2 s) and wheel speed limits (±20 rad/s) |
| Differential Drive Kinematic Model | Ground-truth robot motion |
| Encoder model | Wheel speed + Gaussian noise (σ = 0.5 rad/s) |
| Gyro model | True ω + Gaussian noise (σ = 0.02 rad/s) + constant bias (−0.005 rad/s) |
| Absolute position sensor | True x, y + Gaussian noise, sampled every `Ts_pos` |
| Odometry / Odometry + gyro | Dead-reckoning pose estimates (MATLAB Function + Integrator) |
| **EKF** | State [x, y, θ, b] – pose plus **gyro bias**. Fuses encoders + gyro (prediction, every `Ts`) with the position sensor (correction, every `Ts_pos`); also outputs the bias estimate and the NIS consistency value – see [docs/EKF.md](docs/EKF.md) |

## Verification Tests (Task 1)

Wheel speeds in rad/s, 20 s simulation:

| Test | Left | Right | Expected result |
|---|---|---|---|
| A – straight | 11.111 | 11.111 | Straight line, x = 10 m at t = 20 s |
| B – left circle | 9.892 | 12.330 | Circle, R = 1 m, center (0, 1), period ≈ 12.6 s |
| C – spin | −1.219 | 1.219 | Rotation in place |
| D – right circle | 12.330 | 9.892 | Circle, R = 1 m, clockwise |

For constant v and ω the robot follows a circle with radius **R = v/ω** and period **T = 2π/ω**.

## Results (Task 2 – Localization)

Scenario: v = 0.5 m/s, ω = 0.5 rad/s (1 m circle), 60 s, `demo` sensor profile. Errors are *ground truth − estimate*, RMS over t > 5 s:

| Method | RMS position error | RMS heading error | Behaviour |
|---|---|---|---|
| Encoders only | 0.204 m | 0.178 rad | Heading drifts as a random walk; position error grows without bound |
| Encoders + gyro | 0.200 m | 0.199 rad | Noise removed, but gyro bias causes linear heading drift |
| EKF, 3 states (no bias) | 0.060 m | 0.052 rad | Error stays bounded, but heading is overconfident (bias not modeled) |
| **EKF, 4 states (with gyro bias)** | **0.044 m** | **0.041 rad** | **Error stays bounded**; bias is estimated, uncertainty is consistent |

Key takeaways:
- Dead reckoning alone **always drifts**, regardless of sensor quality.
- An absolute position sensor does not drift but is noisy and slow; the EKF combines the strengths of both.
- The EKF also corrects heading, even though the position sensor does not measure θ (via the x/y–θ correlation in the covariance matrix).
- The gyro bias is **not measured directly**, yet the EKF estimates it: bias → heading → position → measurement. It settles near the true −0.005 rad/s after about 25–30 s (the robot has to move for the bias to be observable).

### EKF consistency

A good filter is not only accurate, its own uncertainty estimate (σ = √P) must also be right. For a consistent filter the error stays inside ±1σ / ±2σ / ±3σ about 68 / 95 / 99.7 % of the time (t > 5 s):

| Heading θ | ±1σ | ±2σ | ±3σ |
|---|---|---|---|
| EKF, 3 states (no bias) | 24 % | 72 % | 100 % |
| EKF, 4 states (with bias) | 52 % | 91 % | 100 % |

Without the bias state the filter is **overconfident** in heading: a constant bias is not white noise, so it cannot be covered by Q.

![Gyro bias estimate](images/gyro_bias_estimate.png)

### Q/R tuning (`tune_ekf.m`)

The noise the EKF *assumes* is scaled while the true sensor noise stays the same (Q: α·σ for velocity, gyro and bias; R: β·σ_pos). Consistency is checked with the **NIS** (normalized innovation squared, yᵀS⁻¹y), which needs no ground truth and therefore also works on a real robot. Its mean should be 2 (2-D measurement); 95 % band for 55 measurements: [1.51, 2.56].

| Case | RMS position | RMS heading | Mean NIS | NIS test |
|---|---|---|---|---|
| Q ×0.1 | 0.043 m | 0.041 rad | 2.18 | pass |
| **Q ×1, R ×1** | **0.044 m** | **0.041 rad** | **2.15** | **pass** |
| Q ×10 | 0.071 m | 0.054 rad | 1.80 | pass |
| R ×0.3 | 0.054 m | 0.047 rad | 22.35 | overconfident |
| R ×3 | 0.043 m | 0.041 rad | 0.25 | too cautious |

Findings:
- A wrong **R** is clearly detected: the mean NIS follows ≈ 2/β².
- A wrong **Q** is almost invisible in the NIS here: before an update the prior covariance is only about 9 % of S = HPHᵀ + R, so the NIS mainly tests R.
- Accuracy and consistency are different: with R ×3 the RMS barely changes, but the filter reports about 2–3× too much uncertainty, which matters for planners and safety margins that use σ.
- The true noise values (α = β = 1) give the best balance and are kept.

![EKF Q/R tuning](images/ekf_tuning.png)

![XY paths](images/xy_paths.png)
![EKF pose error with 3-sigma bounds](images/error_ekf.png)
![Heading error comparison](images/heading_error_comparison.png)

<details>
<summary>Dead-reckoning error plots</summary>

![Pose error - encoders only](images/error_odometry.png)
![Pose error - gyro](images/error_gyro.png)
</details>

## Roadmap

- [x] **Task 1 – Robot model:** kinematics, inverse kinematics, motor lag, saturation
- [x] **Task 2 – Localization:** odometry, gyro, absolute position sensor, EKF
  - [x] Q/R tuning study with NIS consistency test
  - [x] Gyro bias as an EKF state
  - [ ] Replace custom sensors with MATLAB IMU / GPS blocks
- [ ] **Task 3 – Map, lidar & obstacle detection:** occupancy map, lidar simulation, clustering, Kalman tracking, lidar localization
- [ ] **Task 4 – Path planning:** A*, RRT*, Hybrid A* on occupancy maps
- [ ] **Task 5 – Control:** PID, Pure Pursuit, Stanley, LQR, MPC comparison

## Repository Structure

```
├── init_robot.m              # parameters and sensor profiles
├── mobile_robot_model.slx    # Simulink model
├── plot_results.m            # result figures + error summary
├── tune_ekf.m                # EKF Q/R tuning sweep (RMS, NIS)
├── docs/
│   └── EKF.md                # EKF theory and code walkthrough
├── images/                   # figures used in this README
├── .gitignore
└── .gitattributes
```
