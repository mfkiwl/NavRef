# Coordinate, Attitude and Error-State Conventions

Status: draft v0.1 — proposed for review. Identifiers are descriptive working labels, not final code names.

## 1. Reference frames

Use right-handed frames and column vectors. R^a_b maps coordinates from b to a; R^a_c = R^a_b R^b_c. The superscript denotes the resolving frame. Define [x]_cross y = x cross y.

- i: inertial frame (conceptual for mechanization).
- e: ECEF, Earth-fixed Cartesian coordinates. Use WGS 84 as the initial ellipsoid; retain realization/epoch metadata when known, and do not assume all constellation or reference products are exactly identical.
- n: local NED (north, east, down), defined at an explicit geodetic origin.
- u: local ENU (east, north, up), defined at an explicit geodetic origin.
- b: calibrated IMU body frame, initially aligned to documented native IMU axes after any axis mapping; navigation state reference point is the IMU measurement origin.
- s: native sensor axes before calibration.
- v: vehicle frame (forward, right, down). Do not assume b and v coincide.
- a: GNSS antenna reference point, distinct from the IMU origin.

Use ECEF for mechanization and primary PVA state. Use local frames for interpretation, constraints and output. Latitude and longitude are geodetic, heights ellipsoidal unless explicitly marked otherwise. Use radians internally, degrees only in explicitly labeled interfaces.

## 2. Nominal state

Represent the INS state as position r^e [m], Earth-relative velocity v^e [m/s], R^e_b (body to ECEF), gyro bias b_g^b [rad/s], accelerometer bias b_a^b [m/s^2]. The quaternion is Hamilton, unit norm, with scalar-first serialization [w,x,y,z]. Eigen's internal coeffs() ordering is [x,y,z,w]; do not serialize it directly. Composition follows the matrix convention. Quaternion signs represent the same rotation; use sign continuity where needed for output and interpolation.

Define Exp(phi) = exp([phi]_cross), Log(R) as the principal rotation vector. Never subtract quaternion coefficients to compute a 3D attitude error. Yaw, pitch and roll, if exported, use explicitly documented local NED/vehicle conventions; not an internal attitude state.

## 3. ECEF mechanization

Let Omega = [omega_ie^e]_cross, omega_ie^e = [0,0,omega_E]^T. The initial model uses constant nominal Earth rotation. Gyro measures body relative to inertial, resolved in body. Accelerometer measures specific force, not gravity-removed linear acceleration.

    omega = omega_m^b - b_g^b
    f = f_m^b - b_a^b
    r_dot = v
    v_dot = R f + g^e(r) - 2 Omega v
    R_dot = R [omega]_cross - Omega R

Here effective gravity g^e(r) = gravitational attraction gamma^e(r) - Omega^2 r includes centrifugal acceleration. If a gravity library returns effective gravity, do not add centrifugal acceleration again. Gravity and its gradient must be consistent between nominal and error models.

For constant body angular rate and constant Earth rotation over dt:

    R_next = Exp(-omega_ie^e dt) R Exp(omega dt)

This is an attitude propagation identity under those assumptions, not a complete translational mechanization. Use midpoint integration as the initial baseline, with consistent frame/force evaluation; verify against analytical cases and higher-order references. Coning/sculling and more advanced gravity may be added after baseline validation. For stationary Earth-fixed IMU, omega = R^T omega_ie^e and f = -R^T g^e.

## 4. Error-state convention

Choose right multiplicative (local/body) attitude perturbation. True = nominal boxplus error:

    r_true = r + delta_r
    v_true = v + delta_v
    R_true = R Exp(delta_theta)
    bg_true = bg + delta_bg
    ba_true = ba + delta_ba

The 15D error ordering is [delta_r^e, delta_v^e, delta_theta^b, delta_bg^b, delta_ba^b], each 3D. Define boxminus as true relative to nominal: attitude component Log(R_nominal^T R_true). Keep this definition identical in filtering, smoothing, tests and factor adapters. GNSS and optional blocks have separately documented identities and tangent coordinates.

## 5. Continuous-time error dynamics

For the bias random walk baseline, with corrected nominal omega and f, constant Earth rate, and effective gravity gradient Gamma = d g^e / d r^e:

    delta_r_dot = delta_v
    delta_v_dot = Gamma delta_r - 2 Omega delta_v
                  - R [f]_cross delta_theta - R delta_ba - R n_a
    delta_theta_dot = -[omega]_cross delta_theta - delta_bg - n_g
    delta_bg_dot = w_g
    delta_ba_dot = w_a

The attitude block uses inertial-relative corrected body angular rate, not Earth-relative rate: the common left Earth rotation cancels under the chosen right perturbation. The noise signs follow the measurement models omega_m = omega_true + bg_true + n_g and f_m = f_true + ba_true + n_a. The 15D baseline excludes scale/misalignment states and gravity model uncertainty; add them explicitly if required.

Use continuous spectral densities Qc and noise mapping L. For frozen linearization, Phi = exp(F dt) and Qd = integral exp(F tau) L Qc L^T exp(F^T tau) d tau over [0,dt]. An initial approximation must be explicitly documented and tested against an accurate reference (e.g., Van Loan). Preserve cross-covariances with GNSS states and distinguish continuous noise density from sampled variance.

## 6. Measurement and correction conventions

For measurement y = h(x_true) + noise, innovation r = y - h(x_nominal), H = d h(x_nominal boxplus delta)/d delta at zero. Thus r approximately H delta + noise. The residual derivative in an optimizer using y-h is -H. A factor adapter must declare residual sign and tangent convention; whitening follows the noise covariance. GNSS clock bias/drift are positive receiver clock errors in meters and m/s. Normalize Doppler sign in the decoder/model boundary and verify range-rate correspondence (RINEX conventional range rate = -wavelength * Doppler, subject to signal and source conventions).

Inject estimated correction d into the nominal state with boxplus. Set the error mean to zero and transform posterior covariance with reset Jacobian G_reset:

    P_reset = G_reset P_post G_reset^T

For the attitude block, G_theta = J_r(d_theta), the SO(3) right Jacobian, since Log(Exp(-d_theta) Exp(d_theta + epsilon)) approximately J_r(d_theta) epsilon. For small corrections J_r approximately I - 0.5 [d_theta]_cross. Apply the full reset to cross-covariances. Use a numerically stable covariance update (Joseph form for baseline KF); do not confuse covariance correction, error injection, and reset.

## 7. Lever arm and installation

Let l^b be the vector from IMU origin to GNSS antenna reference point resolved in body axes.

    r_a^e = r^e + R l^b
    omega_eb^b = omega - R^T omega_ie^e
    v_a^e = v^e + R (omega_eb^b cross l^b)

The attitude Jacobian of antenna position under the right perturbation is -R [l^b]_cross. If estimating lever arm, its position Jacobian is R. Derive velocity sensitivities including gyro bias and Earth rotation before Doppler coupling; avoid reusing gyro noise as independent measurement noise without checking correlations. The antenna phase center and frequency-dependent corrections may need additional modeling.

Keep fixed sensor-to-body and body-to-vehicle mounting rotations separate from the dynamic body-to-ECEF attitude. Vehicle constraints operate in v; receiver-specific auto-alignment fields are diagnostic/optional calibration information until verified. Reference trajectory metadata must specify whether PVA refers to IMU origin or antenna; compare solutions at the same physical point and epoch.

## 8. Estimator and smoother compatibility

Store nominal states and tangent conventions with history, including transition/cross-covariance, reset maps and state identities. Compute manifold differences with boxminus and corrections with boxplus. When tangent frames change or states are augmented/reset, explicitly map covariance and cross-covariance before smoothing. Factor graph libraries may use different tangent ordering, signs and perturbations; convert in adapters and finite-difference-test them.

## 9. Acceptance tests

- Rotation composition, inverse, Exp/Log round trip, quaternion ordering and sign equivalence.
- ECEF/geodetic/local frame round trips, including high latitudes and explicit origins.
- Earth-fixed stationary IMU: gravity cancellation, Earth-rate cancellation, no drift in a noiseless synthetic test.
- Constant angular rate and synthetic translation compared with analytical/high-accuracy integration.
- Finite-difference tests using boxplus for F and H, including gravity, attitude and lever-arm blocks.
- Covariance reset finite differences and cross-covariance consistency, PSD/symmetry checks, noise discretization checks.
- Rigid lever-arm rotation: compare antenna velocity to numerical derivative of antenna position.
- Equivalent filter and factor residual predictions for identical physical state.
- Explicitly verify F9K native axes, units, measurement semantics and time mapping using actual logs.

## References

- Joan Sola, Quaternion kinematics for the error-state Kalman filter: https://arxiv.org/abs/1711.02508
- On inertial navigation and attitude initialization in polar areas: https://doi.org/10.1186/s43020-019-0002-4

## Deferred decisions

Exact gravity model, integration and discretization fidelity, initial attitude and bias estimation, IMU noise parameters, actual F9K mounting/axes, GNSS time/clock and signal-specific models, and final expressive naming remain to be specified. This draft is a mathematical baseline, not a validated implementation.
