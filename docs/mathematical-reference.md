# NavRef Mathematical Reference

Living theoretical reference — v0.1. INS and manifold conventions are accepted; GNSS models in Section 7 are proposed for review. This document is the source of truth for equations, assumptions, signs, derivations, and mathematical explanations. Update it alongside algorithm code, including changes to approximations and validation. Engineering documents describe responsibilities and interfaces and link here rather than duplicating equations.

## 1. Notation and time

All vectors are columns. Frames: inertial $i$, ECEF $e$, NED $n$, ENU $u$, native sensor $s$, calibrated body $b$, vehicle $v$, antenna reference point $a$. See [engineering conventions](navigation-conventions.md).

$$
x^a=R_b^a x^b,\qquad R_c^a=R_b^aR_c^b,\qquad R_a^b=(R_b^a)^T.
$$

The skew operator satisfies $[x]_\times y=x\times y$. All angular quantities are in radians internally. Use SI units except native carrier phase (cycles) and Doppler (Hz).

GPST is stored as signed integer nanoseconds since the GPS epoch. Compute integer timestamp differences before converting to seconds. For a sensor clock counter $u$ in a valid clock segment:

$$
t=t_0+\alpha(u-u_0).
$$

$\alpha$ is seconds per tick (or nanoseconds per tick if $t$ is expressed in nanoseconds); use consistent units and round only on the final conversion. Clock offset and scale are identified from valid timing anchors, not packet arrival order. Clock resets and ambiguous counter wraps require segment boundaries.

For instantaneous IMU rate samples at $t_0,t_1$, interpolate at an intervening measurement time $t_m$:

$$
\eta=\frac{t_m-t_0}{t_1-t_0},\qquad
z_m=(1-\eta)z_0+\eta z_1.
$$

The two subinterval durations sum to the original duration. For a piecewise linear rate, trapezoidal integration conserves its integral under this split. This does not imply that finite rotations commute or that discrete sample errors in the two segments are independent. Interval-average or integrated measurements require different semantics. See [data pipeline](data-pipeline.md).

## 2. SO(3) and state manifold

Define $\operatorname{Exp}(\phi)=\exp([\phi]_\times)$ and $\operatorname{Log}$ as the principal rotation vector (not globally unique at angle $\pi$). Use Hamilton unit quaternions, scalar-first serialization, with the body-to-ECEF rotation direction. Eigen's coeffs() storage is scalar-last.

The nominal INS state belongs to a product of Euclidean spaces and SO(3):

$$
x=(r^e,v^e,R_b^e,b_g^b,b_a^b).
$$

The 15-dimensional tangent vector is

$$
\delta x=(\delta r^e,\delta v^e,\delta\theta^b,\delta b_g^b,\delta b_a^b).
$$

Use right perturbations, true = nominal boxplus error. Euclidean blocks add or subtract; the rotation block is

$$
R\boxplus d=R\operatorname{Exp}(d),\qquad
R_1\boxminus R_2=\operatorname{Log}(R_2^TR_1).
$$

The operations express local mathematical semantics, not a requirement for a universal estimator class. The state difference is locally defined and must respect state identity and tangent frame. Discrete integer ambiguity decisions are not continuous manifold coordinates.

Numerical measurement Jacobian in local coordinates:

$$
H_{:,j}\approx\frac{h(x\boxplus\epsilon e_j)-h(x\boxplus(-\epsilon e_j))}{2\epsilon}.
$$

For SO(3), with $A=[\phi]_\times$ and $\theta=\|\phi\|$,

$$
J_r(\phi)=I-\frac{1-\cos\theta}{\theta^2}A+
\frac{\theta-\sin\theta}{\theta^3}A^2.
$$

Use a series near zero. This follows from the first-order identity $\operatorname{Exp}(\phi+\epsilon)\approx\operatorname{Exp}(\phi)\operatorname{Exp}(J_r(\phi)\epsilon)$.

## 3. ECEF inertial mechanization

Let $R=R_b^e$, $\Omega=[\omega_{ie}^e]_\times$, $\omega_{ie}^e=(0,0,\omega_E)^T$. Use constant nominal Earth rotation initially. Gyro measures body relative to inertial; accelerometer measures specific force.

$$
\omega=\omega_m^b-b_g^b,\qquad f=f_m^b-b_a^b.
$$

$$
\dot r=v,\qquad \dot v=Rf+g^e(r)-2\Omega v,\qquad
\dot R=R[\omega]_\times-\Omega R.
$$

Derivation: transforming the inertial acceleration into a rotating Earth-fixed frame contributes Coriolis and centrifugal terms. Effective gravity is

$$
g^e(r)=\gamma^e(r)-\Omega^2 r,
$$

where $\gamma^e$ is gravitational attraction. Do not count centrifugal acceleration twice. The selected gravity model and its gradient must agree.

For constant corrected body angular rate and Earth rotation in an interval, the solution of the attitude ODE is

$$
R_{k+1}=\operatorname{Exp}(-\omega_{ie}^e\Delta t)R_k\operatorname{Exp}(\omega\Delta t).
$$

This follows by removing the left Earth rotation with an integrating factor; it is not a complete translational integration algorithm. Midpoint integration is the proposed initial translational baseline. Validate against analytic and higher-order numerical results. A noiseless stationary Earth-fixed sensor satisfies $\omega=R^T\omega_{ie}^e$ and $f=-R^Tg^e$.

## 4. INS error propagation

Measurement models: $\omega_m=\omega_{\rm true}+b_{g,\rm true}+n_g$, $f_m=f_{\rm true}+b_{a,\rm true}+n_a$. Biases follow random walks initially.

From $R_{\rm true}=R\operatorname{Exp}(\delta\theta)\approx R(I+[\delta\theta]_\times)$,

$$
\delta(Rf)=-R[f]_\times\delta\theta-R\delta b_a-Rn_a.
$$

Linearize gravity using $\Gamma=\partial g^e/\partial r^e$. Differentiating $R^TR_{\rm true}$ cancels the common left Earth rotation, giving the local attitude dynamics. Thus

$$
\begin{aligned}
\delta\dot r&=\delta v,\\
\delta\dot v&=\Gamma\delta r-2\Omega\delta v-R[f]_\times\delta\theta-R\delta b_a-Rn_a,\\
\delta\dot\theta&=-[\omega]_\times\delta\theta-\delta b_g-n_g,\\
\delta\dot b_g&=w_g,\quad\delta\dot b_a=w_a.
\end{aligned}
$$

In the accepted tangent ordering,

$$
F=\begin{bmatrix}
0&I&0&0&0\\
\Gamma&-2\Omega&-R[f]_\times&0&-R\\
0&0&-[\omega]_\times&-I&0\\
0&0&0&0&0\\
0&0&0&0&0
\end{bmatrix},\qquad
L=\begin{bmatrix}
0&0&0&0\\
-R&0&0&0\\
0&-I&0&0\\
0&0&I&0\\
0&0&0&I
\end{bmatrix}.
$$

Noise ordering is $(n_a,n_g,w_g,w_a)$. The baseline excludes scale/misalignment states and gravity uncertainty. With continuous spectral density $Q_c$, define $S=LQ_cL^T$. For frozen linearization,

$$
\Phi=e^{F\Delta t},\qquad Q_d=\int_0^{\Delta t}e^{F\tau}Se^{F^T\tau}\,d\tau.
$$

Van Loan reference calculation:

$$
\exp\left(\begin{bmatrix}F&S\\0&-F^T\end{bmatrix}\Delta t\right)
=\begin{bmatrix}\Phi&B\\0&\Phi^{-T}\end{bmatrix},\qquad Q_d=B\Phi^T.
$$

The covariance propagation is $P^-=\Phi P^+\Phi^T+Q_d$; preserve INS/GNSS cross-covariance using the full transition. Continuous noise density is not sampled measurement variance. Approximate discretization must be documented and compared with the reference.

## 5. Innovation, injection and reset

Let $y=h(x_{\rm true})+n$. Define

$$
r=y-h(x),\quad H=\left.\frac{\partial h(x\boxplus\delta)}{\partial\delta}\right|_0,
\quad r\approx H\delta+n.
$$

For an optimizer residual $y-h(x)$ the derivative is $-H$. Keep signs explicit. With independent prior error and measurement noise and zero prior error mean,

$$
K=PH^T(HPH^T+R_m)^{-1},\quad d=Kr.
$$

Here $R_m$ denotes measurement covariance, distinct from a rotation matrix. Use linear solves, not explicit inverses. Joseph covariance update:

$$
P_{\rm post}=(I-KH)P(I-KH)^T+KR_mK^T.
$$

Inject $x^+=x\boxplus d$. For a residual attitude error $\epsilon$ around the estimated correction,

$$
\operatorname{Log}(\operatorname{Exp}(-d_\theta)\operatorname{Exp}(d_\theta+\epsilon))
\approx J_r(d_\theta)\epsilon.
$$

Therefore the reset Jacobian has attitude block $J_r(d_\theta)\approx I-\tfrac12[d_\theta]_\times$ and identity on additive blocks. Reset the error mean and transform the entire posterior covariance:

$$
P^+=G_{\rm reset}P_{\rm post}G_{\rm reset}^T.
$$

The derivation assumes additive coordinates for the pre-reset correction. Other state reparameterizations need their own mappings.

## 6. Rigid antenna lever arm

The nominal state reference point is the IMU origin. Let $l^b$ point from the IMU to the GNSS antenna reference point.

$$
r_a=r+Rl^b,\quad \omega_{eb}^b=\omega-R^T\omega_{ie}^e,\quad
v_a=v+R(\omega_{eb}^b\times l^b).
$$

Position follows rigid translation; velocity is its Earth-fixed time derivative. Equivalently $v_a=v+R(\omega\times l^b)-\Omega Rl^b$. Position Jacobians are $I,-R[l^b]_\times,R$ with respect to position, right attitude error and lever arm. Velocity Jacobians (holding measured gyro fixed):

$$
\begin{aligned}
\frac{\partial v_a}{\partial v}&=I,\\
\frac{\partial v_a}{\partial\delta\theta}&=-R[\omega\times l^b]_\times+\Omega R[l^b]_\times,\\
\frac{\partial v_a}{\partial\delta b_g}&=R[l^b]_\times,\\
\frac{\partial v_a}{\partial\delta l}&=R[\omega]_\times-\Omega R.
\end{aligned}
$$

Gyro noise may be shared with state propagation; do not assume its induced velocity measurement noise is independent without justification. Antenna phase-center corrections may depend on frequency. Mounting rotations are distinct from dynamic attitude.

## 7. GNSS observations — proposed baseline

### 7.1 Geometry and clocks

Use reception time $t_r$ and transmission time $t_s$. Compute satellite state at transmission and express it in reception-time ECEF:

$$
\tilde r_s=\operatorname{Exp}(-\omega_{ie}^e(t_r-t_s))r_s(t_s),\quad
\rho=\|\tilde r_s-r_a(t_r)\|,\quad
u=\frac{\tilde r_s-r_a}{\rho}.
$$

Iterate transmit time and account for receiver/satellite clock conventions. Do not apply an extra first-order Sagnac correction if this rotation is already used. Satellite clock models include the required relativistic correction and signal-dependent bias handling appropriate to the ephemeris product; avoid double counting. Coordinate/time scale transformations are explicit.

For constellation $q$, define a receiver clock state in meters:

$$
b_r^q=b_r^{GPS}+\beta_q,\qquad \beta_{GPS}=0.
$$

If GPS is absent, explicitly choose an active reference or estimate observable per-system clocks; avoid an unobservable common clock plus unconstrained ISBs. ISBs may include inter-system receiver hardware effects after time-scale normalization. Treat clock drift and ISB drift according to data observability, not automatically identical.

### 7.2 Undifferenced, uncombined observation equations

For satellite $s$, signal $j$ in constellation $q$, use native code $P$ (m), phase $\varphi$ (cycles), wavelength $\lambda_j=c/f_j$, phase range $L_j=\lambda_j\varphi_j$ (m).

$$
\begin{aligned}
P_j^s&=\rho+b_r^q-b_s+T^s+I_j^s+B_{P,j}^s+\epsilon_P,\\
L_j^s&=\rho+b_r^q-b_s+T^s-I_j^s+\lambda_jN_j^s+B_{L,j}^s+\epsilon_L.
\end{aligned}
$$

$B_P,B_L$ are net signal-dependent bias/correction terms under the selected convention (including applicable antenna and phase-windup corrections). First-order ionosphere has opposite sign for group delay and phase advance, $I_j\propto f_j^{-2}$. A raw undifferenced phase ambiguity cannot in general be fixed as an integer without a consistent phase-bias model; track continuous phase arcs.

Doppler convention after decoding: range rate observation $D_m=-\lambda_jD_{Hz}$. For the initial approximate prediction,

$$
h_D\approx u^T(v_s-v_a)+\dot b_r^q-\dot b_s+\dot T-\dot I_j+\dot B_L.
$$

Here satellite velocity must be consistent with the geometry convention. The exact derivative of corrected geometry includes transmit-time and Earth-rotation dependencies; do not present the approximation as an exact derivative. Validate against numerical differentiation and real receiver data. Receiver-specific Doppler sign is verified at ingestion.

With fixed satellite state and corrections, geometric position sensitivity is $-u^T$, and attitude sensitivity via lever arm is $u^TR[l^b]_\times$. Clock sensitivity is +1. Include state-dependent corrections and transmit-time derivatives when required and document approximations.

### 7.3 Differencing

Construct single differences rover minus base, then double differences target satellite minus reference satellite within a compatible constellation/signal group. With stacked raw observations $y$, predictions $h$, Jacobian $H$ and full measurement covariance $R_m$, define a differencing matrix $A$:

$$
y_d=Ay,\qquad h_d=Ah,\qquad H_d=AH,\qquad R_d=AR_mA^T.
$$

Differencing is an observation-composition operation; the shared physical prediction is unchanged. Satellite clocks cancel only to the modeled degree (e.g. account for different transmit times), and same-system receiver clocks cancel in synchronized double differences. Differential atmospheric and hardware terms need modeling. Base position and time alignment are explicit.

For independent equal-variance undifferenced measurements with variance $\sigma^2$ at both receivers, same-reference double differences have diagonal $4\sigma^2$ and off-diagonal $2\sigma^2$. In general use the full covariance. For correlated observations or rank-deficient transformations use a rank-aware factorization; do not invert a singular covariance.

A phase double-difference ambiguity is integer only under compatible signals, continuous arcs and appropriate hardware bias handling. GLONASS FDMA wavelength/inter-frequency biases require dedicated treatment; exclude unsupported cases from the initial fixing baseline. Changing the reference satellite requires a consistent ambiguity basis transformation and covariance/cross-covariance mapping, or explicit reinitialization.

## 8. Smoothing baseline

For a linear Gaussian model (or a consistent local linearization), store the filtered and predicted means/covariances and transition cross-covariance:

$$
C_k=P_{k|k}\Phi_k^T,\qquad A_k=C_k(P_{k+1|k})^{-1}.
$$

$$
\begin{aligned}
x_{k|N}&=x_{k|k}+A_k(x_{k+1|N}-x_{k+1|k}),\\
P_{k|N}&=P_{k|k}+A_k(P_{k+1|N}-P_{k+1|k})A_k^T.
\end{aligned}
$$

These Euclidean equations are a reference, not a complete manifold/dynamic-state RTS implementation. For rotations, compute differences and injections through boxminus/boxplus and transport covariances to consistent tangent spaces. For changing state sets retain cross-covariance and identity maps, including reset transforms. Derive and validate these mappings before coding the smoother. Do not treat two filters that share observations as independent; derive a consistent information combination.

## 9. Validation and references

Every implemented model should record assumptions, units, sign conventions, derivation, numerical approximations, implementation location and corresponding tests here. Add test references alongside code; this document is not evidence of a validated implementation.

Initial references:
- Joan Sola, Quaternion kinematics for the error-state Kalman filter: https://arxiv.org/abs/1711.02508
- Existing project engineering documents: [architecture](architecture.md), [data pipeline](data-pipeline.md), [navigation conventions](navigation-conventions.md), [GNSS conventions](gnss-conventions.md).

Further model-specific references and test evidence will be added when implementation begins.
