# Extended Kalman Filter (EKF) for a Differential Drive Robot

This document explains the EKF used in `mobile_robot_model.slx` (block `Estimation/EKF`) from the ground up: the intuition, the equations, every matrix and its size, a line-by-line walkthrough of the code, and how the filter is tuned and checked for consistency.

---

## 1. The problem: no source can be fully trusted

The true pose of the robot is unknown. We have two imperfect sources of information:

| Source | Strength | Weakness |
|---|---|---|
| **Motion model** (encoders + gyro) | Smooth, fast (100 Hz) | Errors accumulate → drift |
| **Absolute position sensor** (UWB, RTK-GPS, lidar localization …) | Does not drift | Noisy, slow (1–10 Hz), does not measure heading |

The Kalman filter answers one question: **how do we combine two imperfect estimates in the best possible way?**
The key idea is to carry, next to every estimate, **how reliable it is** – expressed as a variance σ². Small variance = trustworthy.

## 2. One-dimensional intuition (the whole idea in two lines)

A robot moves along a line; we only care about x.

- Odometry says **x = 2.0 m** with σ = 0.2 m → variance **P = 0.04**
- The sensor says **z = 2.3 m** with σ = 0.1 m → variance **R = 0.01**

The sensor is more reliable, so the answer should lie closer to 2.3. The Kalman gain decides how much closer:

```
K     = P / (P + R)        = 0.04 / 0.05      = 0.8
x_new = x + K·(z − x)      = 2.0 + 0.8·0.3    = 2.24 m
P_new = (1 − K)·P          = 0.2·0.04         = 0.008   → σ ≈ 0.09 m
```

Two important observations:
1. The result leans towards the more reliable source.
2. **The new uncertainty (0.09 m) is smaller than either source alone.** Fusing is better than choosing.

The full EKF is exactly these two lines, generalised to several states and a **nonlinear** motion model. Sections 3–6 build the core filter with the pose (x, y, θ); Section 7 adds the **gyro bias** as a fourth state, which is the version used in the model.

---

## 3. Vectors and matrices

### State vector x̂ (3×1)
```
x̂ = [ x ; y ; θ ]
```
The hat (^) means "estimate".

### Covariance matrix P (3×3)
With several variables, uncertainty becomes a matrix:
```
      ┌ σx²   σxy   σxθ ┐
P  =  │ σxy   σy²   σyθ │
      └ σxθ   σyθ   σθ² ┘
```
- **Diagonal:** uncertainty of each variable on its own.
- **Off-diagonal:** how errors are **coupled**. σyθ ≠ 0 means "a heading error also shows up as a y error".
  These terms are what allow the EKF to correct θ although the sensor never measures it (Section 6).

### Input vector u (2×1)
```
u = [ v ; ω ]      v = r·(ωR + ωL)/2   (encoders)      ω = ω_gyro   (gyro)
```

### Measurement vector z (2×1)
```
z = [ x_measured ; y_measured ]
```

---

## 4. Prediction step (every Ts = 0.01 s)

### 4.1 Propagate the state
Discretised kinematics (forward Euler):
```
x ← x + v·cos(θ)·Ts
y ← y + v·sin(θ)·Ts
θ ← θ + ω·Ts
```
Written compactly as **x̂ ← f(x̂, u)**. This is identical to the dead-reckoning odometry.

### 4.2 Why linearisation is needed
Propagating the estimate is easy; propagating its **uncertainty** P is the hard part.
For a linear 1-D model x_new = a·x the variance becomes P_new = a²·P. Our model contains cos θ and sin θ, so it is **nonlinear**.
The EKF linearises the model around the current estimate – that is the "Extended" in Extended Kalman Filter. The multivariable derivative is called the **Jacobian**.

### 4.3 F – how state errors propagate (3×3)
F = ∂f/∂x̂ (each new state differentiated with respect to each old state):
```
          ∂/∂x   ∂/∂y   ∂/∂θ
x_new  [  1      0      −v·sin(θ)·Ts ]
y_new  [  0      1       v·cos(θ)·Ts ]
θ_new  [  0      0       1           ]
```
The top-right terms say: **a heading error leaks into x and y as the robot drives.** This is exactly the oscillating x/y error observed in the odometry experiments.

### 4.4 G – how input errors propagate (3×2)
G = ∂f/∂u:
```
          ∂/∂v          ∂/∂ω
x_new  [  cos(θ)·Ts     0  ]
y_new  [  sin(θ)·Ts     0  ]
θ_new  [  0             Ts ]
```
An error in v moves the robot along its heading; an error in ω only changes the heading.

### 4.5 Q – uncertainty added at every step (3×3)
Input noise is described by a 2×2 matrix and mapped into state space through G:
```
M = diag(σv², σω²)              (2×2)
Q = G · M · Gᵀ                  (3×2)(2×2)(2×3) = 3×3
```

### 4.6 Prediction equations
```
x̂ ← f(x̂, u)
P ← F·P·Fᵀ + Q
```
- **F·P·Fᵀ** – carry the old uncertainty along with the motion (e.g. heading uncertainty turns into position uncertainty).
- **+ Q** – add the new uncertainty of this step.

**P grows at every prediction step.**

---

## 5. Correction step (only when a measurement arrives, every Ts_pos)

### 5.1 Measurement model H (2×3)
"If the state were x̂, what would the sensor read?"
```
H = [ 1 0 0 ]        H·x̂ = [ x ; y ]
    [ 0 1 0 ]
```
Already linear, so no Jacobian is needed here.

### 5.2 Measurement noise R (2×2)
```
R = σpos² · I₂
```

### 5.3 Correction equations – side by side with the 1-D case

| Step | Matrix form | Size | 1-D equivalent |
|---|---|---|---|
| Innovation | y = z − H·x̂ | 2×1 | z − x |
| Innovation covariance | S = H·P·Hᵀ + R | 2×2 | P + R |
| Kalman gain | K = P·Hᵀ·S⁻¹ | 3×2 | P / (P + R) |
| State update | x̂ ← x̂ + K·y | 3×1 | x + K·(z − x) |
| Covariance update | P ← (I − K·H)·P | 3×3 | (1 − K)·P |

Same formulas – division becomes a matrix inverse, products become matrix products.

---

## 6. How θ is corrected without being measured

K is 3×2; its rows tell how much x, y and θ are corrected. The **third row** comes from

```
K = P·Hᵀ·S⁻¹
```

P·Hᵀ selects the first two columns of P, whose third row contains **σxθ and σyθ** – the coupling between heading and position. While the robot drives, F creates this coupling. When a measurement then reports an x/y deviation, the third row of K concludes *"part of this deviation must come from a heading error"* and corrects θ as well.

> When the robot stands still (v = 0) no coupling is created and θ cannot be corrected – which makes sense: a heading error of a stationary robot does not show up in its position.

---

## 7. Estimating the gyro bias (4th state)

### 7.1 Why
The gyro measures

```
ω_m = ω + b + n_g        b = bias (−0.005 rad/s in the model), n_g ~ N(0, 0.02²)
```

The 3-state filter uses ω = ω_m, so every step adds a **systematic** heading error b·Ts. Q only describes zero-mean white noise, so it cannot represent a constant offset. The 3-state filter worked around this by inflating `sig_w` from the true 0.02 to 0.1 rad/s:

| `sig_w` [rad/s] (3-state filter) | RMS position | RMS heading | Mean heading error |
|---|---|---|---|
| 0.03 | 0.119 m | 0.116 rad | 0.110 rad |
| **0.10** | **0.060 m** | **0.052 rad** | **0.045 rad** |
| 0.20 | 0.063 m | 0.045 rad | 0.023 rad |
| 0.50 | 0.084 m | 0.057 rad | 0.007 rad |

Even at the best setting, the heading stayed **overconfident**: only 24 % of the heading errors were inside ±1σ (68 % expected). The proper fix is to estimate the bias (*state augmentation*).

### 7.2 Augmented state and motion model
```
x̂ = [ x ; y ; θ ; b ]                    (4×1)

x ← x + v·cos(θ)·Ts
y ← y + v·sin(θ)·Ts
θ ← θ + (ω_m − b)·Ts                     gyro reading minus estimated bias
b ← b + w_b,   w_b ~ N(0, σb²·Ts)        random walk: "almost constant, may drift slowly"
```

For a random walk the variance grows linearly with time (σb²·t), so one step adds σb²·Ts.

### 7.3 Jacobians (4×4 and 4×3)
```
          ∂/∂x  ∂/∂y  ∂/∂θ           ∂/∂b
x_new  [  1     0     −v·sin(θ)·Ts    0   ]
y_new  [  0     1      v·cos(θ)·Ts    0   ]        F (4×4)
θ_new  [  0     0      1             −Ts  ]  ← new: heading depends on the bias
b_new  [  0     0      0              1   ]

          n_v          n_g    w_b
       [  cos(θ)·Ts    0      0     ]
G   =  [  sin(θ)·Ts    0      0     ]              G (4×3)
       [  0            Ts     0     ]
       [  0            0      √Ts   ]

Q = G · diag(σv², σω², σb²) · Gᵀ                   (4×4)
```

Measurement model (the sensor still measures only x and y):
```
H = [ 1 0 0 0 ]
    [ 0 1 0 0 ]
```

### 7.4 How an unmeasured bias becomes observable
The bias column of H is zero, yet the bias is estimated through a chain:

```
b  ──F(3,4) = −Ts──►  θ  ──F(1,3), F(2,3)──►  x, y  ──H──►  z
```

P = F·P·Fᵀ + Q turns this chain into cross-covariances P(θ,b), P(x,b), P(y,b). The fourth row of K = P·Hᵀ·S⁻¹ is therefore non-zero, and **a position error is converted into a bias correction**. As in Section 6, this needs v ≠ 0: a stationary robot's heading error – and therefore its bias – does not show up in its position. Real robots calibrate the gyro bias while standing still for the same reason.

### 7.5 Result
| | 3 states (no bias) | 4 states (with bias) |
|---|---|---|
| RMS position | 0.060 m | **0.044 m** |
| RMS heading | 0.052 rad | **0.041 rad** |
| Heading error inside ±1σ / ±2σ / ±3σ | 24 / 72 / 100 % | **52 / 91 / 100 %** |

The bias estimate jumps during the first ~10 s (its variance is still large), then settles near −0.005 rad/s after about 25–30 s while its σ shrinks from 0.02 to below 0.001 rad/s. The true value stays inside the ±3σ band (`images/gyro_bias_estimate.png`).

---

## 8. Consistency: is the filter's σ correct?

A filter can be accurate and still wrong about its own uncertainty. Two checks are used:

**Normalized error squared (simulation only):** ε_i = e_i² / P_ii per state, where e = true − estimate. For a consistent filter its mean is ≈ 1; > 1 means overconfident, < 1 means too cautious. It needs the ground truth, so it only works in simulation.

**NIS – normalized innovation squared (also works on a real robot):**
```
ε_ν = yᵀ · S⁻¹ · y          y = z − H·x̂,  S = H·P·Hᵀ + R
```
If the filter is consistent, y ~ N(0, S), so ε_ν is the sum of squares of m independent standard normal variables: **ε_ν ~ χ²(m)** with mean m = 2 (x and y are measured). For the mean of N measurements, N·ε̄_ν ~ χ²(N·m); with N = 55 (t > 5 s) the 95 % band is **[1.51, 2.56]**. NIS uses only quantities the filter already computes – no ground truth – which makes it the practical tuning check on hardware.

---

## 9. Code walkthrough

```matlab
function [pose, Pdiag, bias, nis] = ekf(wL, wR, w_gyro, z, t, r, Ts, Ts_pos, x0, ...
                                        ekf_sig_v, ekf_sig_w, ekf_sig_b, ekf_sig_pos)
```
- **Inputs (ports):** `wL`, `wR` (noisy encoders), `w_gyro`, `z` (2×1 position measurement), `t` (time from a Digital Clock)
- **Parameters** (Scope = *Parameter*, read from `init_robot.m`): `r`, `Ts`, `Ts_pos`, `x0` and the noise the filter **assumes**: `ekf_sig_v`, `ekf_sig_w`, `ekf_sig_b`, `ekf_sig_pos`. These are kept separate from the true sensor noise (`sig_pos` etc.), so a mismatch between model and reality can be tested.
- **Outputs:** `pose` (3×1), `Pdiag` (3×1 variances of x, y, θ), `bias` ([b̂; P_bb]), `nis` (NIS of the latest measurement, held between measurements)
- **Block settings:** *Update method = Discrete*, *Sample time = Ts* (otherwise the block may run several times per step and corrupt its persistent memory)

```matlab
persistent xh P nis_last
if isempty(xh)
    xh = [x0; 0];
    P  = diag([1e-4 1e-4 1e-4 0.02^2]);
    nis_last = 0;
end
```
- `persistent` variables keep their values between time steps – the filter's memory.
- The start pose is well known (σ = 1 cm, 0.01 rad). The bias is unknown: b̂₀ = 0 with σ = 0.02 rad/s, i.e. ±0.06 rad/s at 3σ, which covers typical MEMS gyros.

```matlab
v  = r*(wR + wL)/2;
w  = w_gyro - xh(4);
th = xh(3);
xh = xh + [v*cos(th); v*sin(th); w; 0]*Ts;
```
State prediction (Section 7.2). The gyro reading is corrected with the current bias estimate. `th` holds the heading **before** the update; F and G must be evaluated at that point.

```matlab
F = [1 0 -v*sin(th)*Ts   0;
     0 1  v*cos(th)*Ts   0;
     0 0  1            -Ts;
     0 0  0              1];
G = [cos(th)*Ts 0   0;
     sin(th)*Ts 0   0;
     0          Ts  0;
     0          0   sqrt(Ts)];
Q = G*diag([ekf_sig_v^2 ekf_sig_w^2 ekf_sig_b^2])*G';
P = F*P*F' + Q;
```
Covariance prediction (Section 7.3).

```matlab
if abs(t/Ts_pos - round(t/Ts_pos)) < 1e-6
```
"Is this a measurement instant?" – true when t is an integer multiple of Ts_pos. A tolerance is used instead of `== 0` because values like 0.01 are not exactly representable in floating point.

```matlab
    H = [1 0 0 0; 0 1 0 0];
    R = ekf_sig_pos^2*eye(2);
    y = z - H*xh;
    S = H*P*H' + R;
    nis_last = y'*(S\y);
    K = P*H'/S;
    xh = xh + K*y;
    P  = (eye(4) - K*H)*P;
end
```
Correction step (Section 5.3) plus the NIS (Section 8). `P*H'/S` and `S\y` avoid an explicit `inv(S)`, which is numerically safer.

```matlab
pose  = xh(1:3);
Pdiag = diag(P(1:3,1:3));
bias  = [xh(4); P(4,4)];
nis   = nis_last;
```
`pose` and `Pdiag` stay 3×1, so the analysis and `plot_results` work unchanged. `sqrt(Pdiag)` is the filter's own 1σ estimate; `plot_results` draws ±3σ around the EKF error and prints the ±1/2/3σ shares.

---

## 10. Summary of all quantities

| Symbol | Size | Meaning | Source |
|---|---|---|---|
| x̂ | 4×1 | Estimate [x; y; θ; b] | Filter memory |
| P | 4×4 | Estimate covariance | Filter memory, initial P₀ |
| u | 2×1 | [v; ω_m] | Encoders + gyro |
| F | 4×4 | State error propagation | ∂f/∂x̂ |
| G | 4×3 | Noise propagation (n_v, n_g, w_b) | ∂f/∂noise |
| M | 3×3 | diag(σv², σω², σb²) | **Tuning:** `ekf_sig_v`, `ekf_sig_w`, `ekf_sig_b` |
| Q | 4×4 | Process noise per step | G·M·Gᵀ |
| z | 2×1 | Measured [x; y] | Position sensor |
| H | 2×4 | State → measurement | Sensor measures x, y |
| R | 2×2 | Measurement noise | **Tuning:** `ekf_sig_pos` |
| y | 2×1 | Innovation | z − H·x̂ |
| S | 2×2 | Innovation covariance | H·P·Hᵀ + R |
| K | 4×2 | Kalman gain | P·Hᵀ·S⁻¹ |
| ε_ν | 1×1 | NIS | yᵀ·S⁻¹·y |

## 11. Tuning (`tune_ekf.m`)

| Change | Filter's interpretation | Effect |
|---|---|---|
| Q ↑ | "I trust my motion model less" | Follows measurements more closely; estimate becomes jumpier |
| Q ↓ | "My motion model is excellent" | Smooth, but overconfident; may diverge on unmodeled events (wheel slip, bumps) |
| R ↑ | "The sensor is poor" | Smaller corrections, too cautious |
| R ↓ | "The sensor is perfect" | Estimate snaps to each measurement, overconfident |

`tune_ekf.m` scales the assumed noise while the true sensor noise stays the same (Q: α·σ for velocity, gyro and bias; R: β·σ_pos) and reports RMS, normalized error and NIS (t > 5 s):

| Case | RMS position | RMS heading | ε̄_x | ε̄_y | ε̄_θ | Mean NIS | NIS test |
|---|---|---|---|---|---|---|---|
| Q ×0.1 | 0.043 m | 0.041 rad | 1.22 | 1.28 | 1.50 | 2.18 | pass |
| Q ×0.3 | 0.043 m | 0.041 rad | 1.20 | 1.26 | 1.50 | 2.18 | pass |
| **Q ×1, R ×1** | **0.044 m** | **0.041 rad** | **1.09** | **1.16** | **1.47** | **2.15** | **pass** |
| Q ×3 | 0.050 m | 0.044 rad | 0.89 | 1.05 | 1.34 | 2.04 | pass |
| Q ×10 | 0.071 m | 0.054 rad | 0.70 | 0.99 | 0.89 | 1.80 | pass |
| R ×0.3 | 0.054 m | 0.047 rad | 10.07 | 12.08 | 15.05 | 22.35 | overconfident |
| R ×0.5 | 0.048 m | 0.043 rad | 4.05 | 4.33 | 5.67 | 8.31 | overconfident |
| R ×2 | 0.043 m | 0.041 rad | 0.31 | 0.38 | 0.39 | 0.55 | too cautious |
| R ×3 | 0.043 m | 0.041 rad | 0.16 | 0.22 | 0.18 | 0.25 | too cautious |

**A wrong R is clearly detected.** The expected NIS is tr(S⁻¹·S_true). When S is dominated by R (see below), S ≈ β²·σpos²·I and S_true ≈ σpos²·I, so E[ε_ν] ≈ 2/β². That gives 22.2 / 8.0 / 0.50 / 0.22 for β = 0.3 / 0.5 / 2 / 3, against measured values of 22.35 / 8.31 / 0.55 / 0.25.

**A wrong Q is almost invisible in the NIS.** Just before an update the prior variance is P⁻xx ≈ 0.00093 m² (σ ≈ 3 cm), while R = 0.01 m² (σ = 10 cm). P is only about 9 % of S = H·P·Hᵀ + R, so the NIS mainly tests R. In general, the NIS reveals errors in whichever term dominates S.

**Accuracy and consistency are different.** With R ×2 or ×3 the RMS is unchanged, but the filter reports 2–3× too much uncertainty; a planner or safety layer that uses σ would keep unnecessarily large margins. A small Q causes no harm here only because the simulated motion model is perfect (no slip); on a real robot Q is chosen slightly conservative.

The true noise values (α = β = 1) give the best balance and are used in the model. The remaining ε̄_θ ≈ 1.47 (heading slightly overconfident) is attributed to the first-order linearisation and the slow settling of the bias estimate.

**On a real robot:** R from logging the position sensor at standstill; σω and σb from a long standstill gyro log (Allan variance); then check that the mean NIS of real drives lies inside its χ² band – fix R first, then Q.

> The normalized error has no strict χ² band here: consecutive 100 Hz samples are strongly correlated. NIS samples (1 Hz) are close to independent, so their band is valid.

## 12. Lessons learned (pitfalls)

- **Timing matters more than the equations.** The `t` input must come from a Digital Clock with sample time `Ts`. With a 1 s clock, `t` was held constant for a whole second, the "measurement instant" condition stayed true for 100 consecutive steps, and the filter kept pulling the estimate back to a stale measurement. Result: the estimate trailed the robot by ~0.25 rad.
- **XY plots hide timing errors.** An estimate that lies on the correct path but at the wrong time looks fine in an XY plot; the error-vs-time plot reveals it. Always check both.
- **Use a fixed-step solver.** With a variable-step solver the simulation time may never land exactly on the measurement instants.
- **Rate Transition blocks** (default settings) add one slow-rate sample of delay between a slow sensor and a fast filter – avoid them in this path or disable *Ensure deterministic data transfer*.
- **"100 % inside ±3σ" is not enough.** A filter that overestimates its σ also passes. Check the ±1σ share (≈ 68 %), the normalized error (≈ 1) or the NIS.
- **Do not hide a systematic error in Q.** Inflating `sig_w` masked the gyro bias but left the heading overconfident; modelling the bias as a state fixed both accuracy and consistency.
