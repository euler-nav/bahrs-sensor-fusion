\page page_design_decisions Design decisions

\section p_dd_sec_bahrs_filter_documentation BAHRS filter documentation

This section describes the state and prediction models and the barometric and gravity
observation equations implemented by `CBahrsFilter`.

**Notation.**
- \f$\mathbf{R}_{ns}\f$ is the rotation matrix from the sensor frame to the NED frame.
- \f$[\mathbf{a}\times]\f$ is the skew-symmetric matrix of \f$\mathbf{a}\f$.
- \f$\mathbf{f}_s\f$ is the specific force and \f$\boldsymbol\omega_{is}\f$ the angular rate of the sensor relative to the
  inertial frame, both resolved in the sensor frame. A subscript \f$n\f$ denotes resolution in the NED frame.
- \f$\tilde{\ }\f$ is a raw sensor reading, \f$\hat{\ }\f$ is a filter estimate, \f$\delta\f$ is an estimation error
  ("true = estimate + error").
- Height \f$h\f$ is positive up, velocity \f$v_d\f$ is positive down.
- The filter runs at half of the IMU rate: nominal epoch \f$\Delta t = 10\f$ ms for a 200 Hz IMU.

\subsection p_dd_subsec_closed_loop_error_state_kf Closed loop error state Kalman filter introduction

The filter follows the generic design of a
<a href="https://navigation-expert.com/integrated_multisensor_navigation">closed loop error state Kalman filter</a>.
Two layers run in parallel:

1. A **nominal state** \f$\hat{\mathbf{x}}\f$ is integrated with the nonlinear model driven by the IMU
   (\ref p_dd_subsec_nonlinear_state_prediction).
2. A **linear Kalman filter** estimates the small error \f$\delta\mathbf{x}\f$ of the nominal state from the
   covariance \f$\mathbf{P}\f$ and aiding measurements, and feeds it back.

Errors are additive for all states except attitude, which uses a small rotation vector
\f$\boldsymbol\psi\f$ resolved in the NED frame:

@f{equation}{
\mathbf{R}_{ns} = \left(\mathbf{I} + [\boldsymbol\psi\times]\right)\hat{\mathbf{R}}_{ns},
\qquad \boldsymbol\psi = (\psi_N, \psi_E, 0)^T .
@f}

Only the tilt components \f$\psi_N,\psi_E\f$ are estimated. The third component \f$\psi_D\f$ is a rotation about the
down axis (heading error) and is omitted, because it does not contribute to the leveling of the sensor frame.
A rotation about the down axis by \f$\psi_D\f$ is

@f{equation}{
\mathbf{R}_z(\psi_D) = \begin{pmatrix} \cos\psi_D & -\sin\psi_D & 0 \\ \sin\psi_D & \cos\psi_D & 0 \\ 0 & 0 & 1 \end{pmatrix}.
@f}

Its third row is \f$\begin{pmatrix} 0 & 0 & 1 \end{pmatrix}\f$ regardless of \f$\psi_D\f$, i.e.
\f$\begin{pmatrix} 0 & 0 & 1 \end{pmatrix} \cdot \mathbf{R}_z(\psi_D) = \begin{pmatrix} 0 & 0 & 1 \end{pmatrix}\f$.
Hence for any \f$\psi_D\f$, however large,

@f{equation}{
\begin{pmatrix} 0 & 0 & 1 \end{pmatrix} \cdot \mathbf{R}_{ns} = \begin{pmatrix} 0 & 0 & 1 \end{pmatrix} \cdot \mathbf{R}_z(\psi_D) \cdot \hat{\mathbf{R}}_{ns}
= \begin{pmatrix} 0 & 0 & 1 \end{pmatrix} \cdot \hat{\mathbf{R}}_{ns}.
@f}

The third row of \f$\mathbf{R}_{ns}\f$ is the down direction resolved in the sensor frame, and it alone determines roll
and pitch. In addition, heading is not observable with the available measurements.

The state has 21 elements (the quaternion has 4), and the error state has 19.

One filter epoch (`CClosedLoopErrorStateKf::Step()`) consists of:

1. **State prediction**
2. **Covariance prediction**
3. **Measurement update**
4. **Closed loop correction and reset**
5. **Divergence checks**

\subsection p_dd_subsec_nonlinear_state_prediction Nonlinear state prediction

\subsubsection p_dd_subsubsec_state_vector State vector

The nominal state has 21 elements:

@f{equation}{
\mathbf{x} = \left(h,\ v_d,\ \mathbf{q}^T,\ \mathbf{b}_f^T,\ \mathbf{b}_\omega^T,\ \mathbf{s}_f^T,\ \mathbf{s}_\omega^T,\ \mathbf{a}_n^T\right)^T .
@f}

- Height \f$h\f$
- Velocity down \f$v_d\f$
- Attitude quaternion \f$\mathbf{q}\f$, sensor to NED
- Accelerometer bias \f$\mathbf{b}_f\f$
- Gyroscope bias \f$\mathbf{b}_\omega\f$
- Accelerometer scale factor \f$\mathbf{s}_f\f$
- Gyroscope scale factor \f$\mathbf{s}_\omega\f$
- NED acceleration \f$\mathbf{a}_n\f$

\subsubsection p_dd_subsubsec_imu_error_model IMU error model

The true specific force \f$\mathbf{f}_s\f$ and angular rate \f$\boldsymbol\omega_{is}\f$ (sensor relative to the
inertial frame, resolved in the sensor frame) relate to the raw IMU readings
\f$\tilde{\mathbf{f}}_s\f$ and \f$\tilde{\boldsymbol\omega}_{is}\f$ through the true scale factors \f$\mathbf{s}\f$, biases
\f$\mathbf{b}\f$ and white noise \f$\mathbf{w}\f$:

@f{equation}{
\mathbf{f}_s = \mathrm{diag}(\mathbf{s}_f)\,\tilde{\mathbf{f}}_s + \mathbf{b}_f + \mathbf{w}_f, \qquad
\boldsymbol\omega_{is} = \mathrm{diag}(\mathbf{s}_\omega)\,\tilde{\boldsymbol\omega}_{is} + \mathbf{b}_\omega + \mathbf{w}_\omega .
@f}

The filter replaces the unknown scale factors and biases by their estimates, which gives the compensated signals
used by the state ODE:

@f{equation}{
\hat{\mathbf{f}}_s = \mathrm{diag}(\hat{\mathbf{s}}_f)\,\tilde{\mathbf{f}}_s + \hat{\mathbf{b}}_f, \qquad
\hat{\boldsymbol\omega}_{is} = \mathrm{diag}(\hat{\mathbf{s}}_\omega)\,\tilde{\boldsymbol\omega}_{is} + \hat{\mathbf{b}}_\omega .
@f}

Consequently, the residual errors of the compensated signals are
\f$\mathbf{f}_s - \hat{\mathbf{f}}_s = \mathrm{diag}(\tilde{\mathbf{f}}_s)\,\delta\mathbf{s}_f + \delta\mathbf{b}_f + \mathbf{w}_f\f$
and
\f$\boldsymbol\omega_{is} - \hat{\boldsymbol\omega}_{is} = \mathrm{diag}(\tilde{\boldsymbol\omega}_{is})\,\delta\mathbf{s}_\omega + \delta\mathbf{b}_\omega + \mathbf{w}_\omega\f$.

Biases, scale factors and the NED acceleration are first-order Gauss-Markov processes. For each axis \f$i\f$ of
\f$x \in \{\mathbf{b}_f, \mathbf{b}_\omega, \mathbf{s}_f, \mathbf{s}_\omega, \mathbf{a}_n\}\f$:

@f{equation}{
\dot x_i = -\frac{x_i - x_{\infty}}{\tau_{x,i}} + w_{x,i}, \qquad
x_\infty = \begin{cases} 1 & x \in \{\mathbf{s}_f, \mathbf{s}_\omega\} \\ 0 & \text{otherwise} \end{cases}
@f}

with white noise \f$w_{x,i}\f$ of power spectral density \f$\sigma^2_{w_x,i} = 2\sigma_{x,i}^2/\tau_{x,i}\f$, where
\f$\sigma_{x,i}\f$ is the desired steady-state standard deviation. The IMU noises \f$\mathbf{w}_f, \mathbf{w}_\omega\f$
have per-axis power spectral densities \f$\sigma^2_{w_f,i}, \sigma^2_{w_\omega,i}\f$. The values for each
IMU model are in `CBahrsFilter::CKfTuningParamsDatabase`.

\subsubsection p_dd_subsubsec_state_ode State ODE and integration

The nominal state evolves according to the noise-free ODE \f$\dot{\mathbf{x}} = F(\mathbf{x}, \tilde{\mathbf{f}}_s, \tilde{\boldsymbol\omega}_{is})\f$:

@f{equation}{
\begin{aligned}
\dot h &= -v_d, \\
\dot v_d &= \mathbf{e}_3^T\,\mathbf{R}_{ns}(\mathbf{q})\,\hat{\mathbf{f}}_s + g, \\
\dot{\mathbf{q}} &= \tfrac12\,\mathbf{q}\otimes(0,\hat{\boldsymbol\omega}_{is}), \\
\dot{\mathbf{b}}_f &= -\mathrm{diag}(\boldsymbol\tau_{b_f})^{-1}\,\mathbf{b}_f, \\
\dot{\mathbf{b}}_\omega &= -\mathrm{diag}(\boldsymbol\tau_{b_\omega})^{-1}\,\mathbf{b}_\omega, \\
\dot{\mathbf{s}}_f &= -\mathrm{diag}(\boldsymbol\tau_{s_f})^{-1}\,\left(\mathbf{s}_f - (1,1,1)^T\right), \\
\dot{\mathbf{s}}_\omega &= -\mathrm{diag}(\boldsymbol\tau_{s_\omega})^{-1}\,\left(\mathbf{s}_\omega - (1,1,1)^T\right), \\
\dot{\mathbf{a}}_n &= -\mathrm{diag}(\boldsymbol\tau_{a_n})^{-1}\,\mathbf{a}_n,
\end{aligned}
@f}

where \f$\mathbf{R}_{ns}(\mathbf{q})\f$ is the rotation matrix of the quaternion
\f$\mathbf{q}\f$. Earth rotation, transport rate and the variation of gravity with height are neglected.

The ODE is integrated once per epoch by the classical Runge-Kutta 4 method
(`CBahrsFilter::predictStateRk4()`). The step spans two IMU samples; the samples at the beginning, middle and end
of the step are the inputs of the four stages, so no input interpolation is needed. The IMU signals are
compensated with the state at the beginning of the step and held fixed during the step.
The quaternion is normalised afterwards.

**Handling IMU data gaps** (`CBahrsFilter::predictState()`). Let \f$t_0 < t_1 < t_2\f$ be the timestamps of the three
buffered IMU samples, with sample 2 the latest. The RK4 inputs and the step length depend on how many samples are new:

- Two new samples (nominal): samples 0, 1, 2 are the inputs, the step spans \f$t_2 - t_0\f$.
- One new sample: sample 1, the mean of samples 1 and 2, and sample 2 are the inputs, the step spans \f$t_2 - t_1\f$.
- No new samples (IMU outage): sample 2 is held constant for all inputs and the state is extrapolated to the call time.
  Gravity updates are disabled while extrapolating.
- First samples after an outage: sample 2 is held constant for all inputs, the step spans the time from the previous
  filter time to \f$t_2\f$.

If the extrapolation lasts longer than 0.2 s, or timestamps are not monotonic, the filter is reset.

\subsection p_dd_subsec_covariance_prediction Covariance prediction

\subsubsection p_dd_subsubsec_error_state Error state

The error state has 19 elements (`CBahrsFilter::CErrorStateMap`):

@f{equation}{
\delta\mathbf{x} = \left(\delta h,\ \delta v_d,\ \psi_N,\ \psi_E,\ \delta\mathbf{b}_f^T,\ \delta\mathbf{b}_\omega^T,\ \delta\mathbf{s}_f^T,\ \delta\mathbf{s}_\omega^T,\ \delta\mathbf{a}_n^T\right)^T .
@f}

- Height error \f$\delta h\f$
- Velocity down error \f$\delta v_d\f$
- Tilt errors \f$\psi_N, \psi_E\f$
- Errors of the accelerometer and gyroscope biases \f$\delta\mathbf{b}_f, \delta\mathbf{b}_\omega\f$
- Errors of the accelerometer and gyroscope scale factors \f$\delta\mathbf{s}_f, \delta\mathbf{s}_\omega\f$
- NED acceleration error \f$\delta\mathbf{a}_n\f$

\subsubsection p_dd_subsubsec_error_ode Error ODE

Substituting the true state \f$\mathbf{x} = \hat{\mathbf{x}} + \delta\mathbf{x}\f$ and the IMU errors of
\ref p_dd_subsubsec_imu_error_model into the state ODE and retaining only first-order terms yields the linear
error ODE

@f{equation}{
\delta\dot{\mathbf{x}} = \mathbf{A}\,\delta\mathbf{x} + \mathbf{G}\,\mathbf{w}.
@f}

The system matrix \f$\mathbf{A}\f$ has the block structure

@f{equation}{
\mathbf{A} =
\begin{pmatrix}
0 & A_{hv} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} \\
A_{vh} & 0 & \mathbf{A}_{v\psi} & \mathbf{A}_{v,b_f} & \mathbf{0} & \mathbf{A}_{v,s_f} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{A}_{\psi,b_\omega} & \mathbf{0} & \mathbf{A}_{\psi,s_\omega} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{A}_{b_f} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{A}_{b_\omega} & \mathbf{0} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{A}_{s_f} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{A}_{s_\omega} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{A}_{a_n}
\end{pmatrix},
@f}

where the row and column order follows the error state \f$\delta\mathbf{x}\f$, and the non-zero blocks are

@f{equation}{
\begin{aligned}
A_{hv} &= -1, &
A_{vh} &= -2\omega_s^2, \\
\mathbf{A}_{v\psi} &= \left(\hat f_{n,E},\ -\hat f_{n,N}\right), &
\mathbf{A}_{v,b_f} &= \mathbf{e}_3^T\hat{\mathbf{R}}_{ns}, \\
\mathbf{A}_{v,s_f} &= \mathbf{e}_3^T\hat{\mathbf{R}}_{ns}\,\mathrm{diag}(\tilde{\mathbf{f}}_{s,lp}), &
\mathbf{A}_{\psi,b_\omega} &= \mathbf{E}\,\hat{\mathbf{R}}_{ns}, \\
\mathbf{A}_{\psi,s_\omega} &= \mathbf{E}\,\hat{\mathbf{R}}_{ns}\,\mathrm{diag}(\tilde{\boldsymbol\omega}_{is}), &
\mathbf{A}_{x} &= -\mathrm{diag}(\boldsymbol\tau_{x})^{-1}
  \quad \text{for } x \in \{b_f, b_\omega, s_f, s_\omega, a_n\} .
\end{aligned}
@f}

Here

@f{equation}{
\mathbf{e}_3^T = \begin{pmatrix} 0 & 0 & 1 \end{pmatrix}, \qquad
\mathbf{E} = \begin{pmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{pmatrix}
@f}

select the third row and the first two rows of \f$\hat{\mathbf{R}}_{ns}\f$, respectively. The vector
\f$\hat{\mathbf{f}}_n = \hat{\mathbf{R}}_{ns}\hat{\mathbf{f}}_s\f$ is the compensated specific force in the NED frame, where
\f$\hat{\mathbf{f}}_s\f$ is the mean of the three compensated IMU samples of the epoch,
\f$\tilde{\boldsymbol\omega}_{is}\f$ is the latest raw angular rate and \f$\tilde{\mathbf{f}}_{s,lp}\f$ is the raw
specific force low-pass filtered at 2 Hz. The term \f$A_{vh}\f$ is the gravity gradient, with the squared Schuler
frequency \f$\omega_s^2 \approx g/R_E \approx 1.56\cdot 10^{-6}\ \mathrm{s}^{-2}\f$: gravity decreases with height,
which makes the vertical channel unstable without aiding. The heading error is neither estimated nor coupled
into the other states, hence it does not appear in \f$\mathbf{A}\f$.

The noise input matrix \f$\mathbf{G}\f$ collects all white-noise terms of the error ODE. The noise vector is

@f{equation}{
\mathbf{w} = \left(\mathbf{w}_f^T,\ \mathbf{w}_\omega^T,\ \mathbf{w}_{b_f}^T,\ \mathbf{w}_{b_\omega}^T,\
\mathbf{w}_{s_f}^T,\ \mathbf{w}_{s_\omega}^T,\ \mathbf{w}_{a_n}^T\right)^T, \qquad \dim(\mathbf{w}) = 7\cdot 3 = 21,
@f}

and \f$\mathbf{G}\f$ is the \f$19\times 21\f$ matrix with the same row order as \f$\mathbf{A}\f$ and the column blocks
in the order of \f$\mathbf{w}\f$:

@f{equation}{
\mathbf{G} =
\begin{pmatrix}
\mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T \\
\mathbf{e}_3^T\hat{\mathbf{R}}_{ns} & \mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T & \mathbf{0}^T \\
\mathbf{0} & \mathbf{E}\,\hat{\mathbf{R}}_{ns} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{I} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I} & \mathbf{0} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I}
\end{pmatrix}.
@f}

The \f$\delta h\f$ row is zero because the height ODE is purely kinematic and contains no IMU noise. The noise
\f$\mathbf{w}\f$ is zero-mean white. Its power spectral density matrix is block-diagonal,

@f{equation}{
\mathbf{Q}_c = \mathrm{blockdiag}\left(\mathbf{Q}_f,\ \mathbf{Q}_\omega,\ \mathbf{Q}_{b_f},\ \mathbf{Q}_{b_\omega},\
\mathbf{Q}_{s_f},\ \mathbf{Q}_{s_\omega},\ \mathbf{Q}_{a_n}\right),
\qquad \mathbf{Q}_\cdot = \mathrm{diag}\left(\sigma^2_{w_{\cdot},1},\ \sigma^2_{w_{\cdot},2},\ \sigma^2_{w_{\cdot},3}\right),
@f}

where \f$\sigma^2_{w_{\cdot},i}\f$ are the per-axis power spectral densities described in \ref p_dd_subsubsec_imu_error_model.

\subsubsection p_dd_subsubsec_discretisation Discretisation

The Kalman filter operates in discrete time, so the continuous error ODE is converted into the prediction model
\f$\delta\mathbf{x}_{k} = \boldsymbol\Phi_{k,k-1}\,\delta\mathbf{x}_{k-1} + \boldsymbol\eta_k\f$, with the state transition
matrix \f$\boldsymbol\Phi_{k,k-1}\f$ over one epoch and the accumulated process noise \f$\boldsymbol\eta_k\f$.
The exact transition matrix is \f$\exp(\mathbf{A}\Delta t)\f$, and the covariance of \f$\boldsymbol\eta_k\f$ is

@f{equation}{
\mathbf{Q}_d = \int_{t_{k-1}}^{t_k}\boldsymbol\Phi(t_k,\tau)\,\mathbf{G}\,\mathbf{Q}_c\,\mathbf{G}^T\,\boldsymbol\Phi(t_k,\tau)^T\,d\tau .
@f}

Because \f$\Delta t\f$ is much smaller than any time constant of the system, both are approximated to the first order:

@f{equation}{
\boldsymbol\Phi_{k,k-1} \approx \mathbf{I} + \mathbf{A}\,\Delta t, \qquad
\mathbf{Q}_d \approx \mathbf{G}\,\mathbf{Q}_c\,\mathbf{G}^T\,\Delta t .
@f}

The covariance prediction is

@f{equation}{
\mathbf{P}^-_k = \boldsymbol\Phi_{k,k-1}\,\mathbf{P}_{k-1}\,\boldsymbol\Phi_{k,k-1}^T + \mathbf{Q}_d .
@f}

The sparsity of \f$\mathbf{A}\f$ is exploited by block-wise matrix products (`CBlockMatrixMap`).
The matrices are implemented in `CBahrsFilter::systemMatrixTimesDeltaTime()` and
`CBahrsFilter::noiseCovarianceMatrix()`.

\subsection p_dd_subsec_measurement_equations Measurement equations

Each observation is scalar. The Kalman update uses the unscaled noise value \f$r\f$ divided by the nominal
sample interval \f$\Delta t_{meas}\f$; the chi-square gate uses \f$r\f$ without this scaling.

\subsubsection p_dd_subsubsec_pressure_altitude Pressure altitude

The barometric pressure \f$p\f$ is converted to altitude above MSL, \f$y_{baro} = h_{baro}(p)\f$, with the
ICAO standard atmosphere (`NNavigationUtilities::HeightFromPressure()`). The altitude measurement model is

@f{equation}{
y_{baro} = h + r_{baro},
@f}

where \f$r_{baro}\f$ is zero-mean white noise. The innovation and the measurement matrix are

@f{equation}{
\Delta y_{baro} = y_{baro} - \hat h, \qquad \mathbf{H} = \begin{pmatrix} 1 & 0 & \dots & 0 \end{pmatrix}.
@f}

The implementation forms the unscaled noise value from the linearised pressure-to-altitude
conversion and a heuristic offset for slow pressure-error variation:

@f{equation}{
r = \left(\frac{\partial h_{baro}}{\partial p}\right)^2 \sigma^2_{w_p} + 2.25, \qquad
\Delta t_{meas} = 0.04\ \mathrm{s},
@f}

where \f$\sigma^2_{w_p}\f$ is the barometer pressure-noise power spectral density in Pa²/Hz. The offset is a tuning value, not
an independently measured noise variance.
Each sample is used once, and samples older than 0.3 s are discarded.

\subsubsection p_dd_subsubsec_gravity_update Gravity update

The gravity update is based on Newton's second law. The NED acceleration \f$\mathbf{a}_n\f$ of the sensor is the sum
of the measured specific force and gravity \f$\mathbf{g}_n = (0, 0, g)^T\f$:

@f{equation}{
\mathbf{a}_n = \mathbf{R}_{ns}\,\mathbf{f}_s + \mathbf{g}_n .
@f}

Moving \f$\mathbf{a}_n\f$ to the right-hand side and keeping the horizontal components with the matrix \f$\mathbf{E}\f$
(see \ref p_dd_subsubsec_error_ode) gives an identity with zero on the left:

@f{equation}{
\mathbf{0}_{2\times 1} = \mathbf{E}\left(\mathbf{R}_{ns}\,\mathbf{f}_s + \mathbf{g}_n - \mathbf{a}_n\right)
= \mathbf{E}\left(\mathbf{R}_{ns}\,\mathbf{f}_s - \mathbf{a}_n\right),
@f}

because gravity has no horizontal component. The zero is the virtual measurement \f$\mathbf{y}_{g}\f$, the right-hand side
is the measurement function \f$\mathbf{h}_g(\mathbf{x})\f$ of the filter state, and the two rows (north, east) are
processed as two scalar observations. The innovation is obtained by evaluating \f$\mathbf{h}_g\f$ at the estimated state,
with the latest compensated specific force \f$\hat{\mathbf{f}}_s\f$:

@f{equation}{
\Delta\mathbf{y}_{g} = \mathbf{0}_{2\times 1} - \mathbf{h}_g(\hat{\mathbf{x}}) = -\mathbf{E}\left(\hat{\mathbf{R}}_{ns}\,\hat{\mathbf{f}}_s - \hat{\mathbf{a}}_n\right).
@f}

The measurement matrix follows from linearising \f$\mathbf{h}_g\f$ with
\f$\mathbf{R}_{ns} = (\mathbf{I} + [\boldsymbol\psi\times])\hat{\mathbf{R}}_{ns}\f$,
\f$\mathbf{f}_s = \hat{\mathbf{f}}_s + \delta\mathbf{b}_f + \mathrm{diag}(\tilde{\mathbf{f}}_s)\,\delta\mathbf{s}_f\f$ and
\f$\mathbf{a}_n = \hat{\mathbf{a}}_n + \delta\mathbf{a}_n\f$:

@f{equation}{
\mathbf{H} = \begin{pmatrix}
\mathbf{0}_{2\times 1} & \mathbf{0}_{2\times 1} & \mathbf{H}_\psi & \mathbf{E}\,\hat{\mathbf{R}}_{ns} & \mathbf{0}_{2\times 3} &
\mathbf{E}\,\hat{\mathbf{R}}_{ns}\,\mathrm{diag}(\tilde{\mathbf{f}}_{s,lp}) & \mathbf{0}_{2\times 3} & -\mathbf{E}
\end{pmatrix}, \qquad
\mathbf{H}_\psi = \begin{pmatrix} 0 & \tilde f_{n,D}^{lp} \\ -\tilde f_{n,D}^{lp} & 0 \end{pmatrix},
@f}

where the column blocks follow the order of the error state. The block \f$\mathbf{H}_\psi\f$ is the north and east
rows of \f$-[\hat{\mathbf{f}}_n\times]\f$ restricted to \f$\psi_N, \psi_E\f$, which makes roll and pitch observable.
In the implementation the instantaneous specific force in \f$\mathbf{H}\f$ is replaced by the low-pass filtered raw
specific force \f$\tilde{\mathbf{f}}_{s,lp}\f$, and \f$\tilde f_{n,D}^{lp} = \mathbf{e}_3^T\hat{\mathbf{R}}_{ns}\tilde{\mathbf{f}}_{s,lp} \approx -g\f$
is its down component in the NED frame.

The measurement noise variance and the sample interval are

@f{equation}{
r = \sigma_g^2 + \sigma_a^2, \qquad \Delta t_{meas} = \Delta t = 0.01\ \mathrm{s},
@f}

where \f$\sigma_g^2\f$ is a tuning parameter of the IMU model and \f$\sigma_a^2\f$ is a heuristic term that accounts for
the horizontal acceleration that the Gauss-Markov model of \f$\mathbf{a}_n\f$ does not capture. It is derived from the norm
constraint \f$\|\mathbf{a}_n - \mathbf{f}_n\| = \|\mathbf{g}_n\| = g\f$. Linearising the norm at zero acceleration gives
\f$\|\mathbf{f}_n\| - g + a_D \approx 0\f$, and the residual of this relation is the second-order term
\f$(a_N^2 + a_E^2)/(2g)\f$. The residual, evaluated with the low-pass filtered specific force and scaled by \f$g\f$, is used as
additional variance:

@f{equation}{
\sigma_a^2 = g\,\left|\,\|\tilde{\mathbf{f}}_{s,lp}\| - g + \hat a_D\right|, \qquad
\hat a_D = \mathbf{e}_3^T\hat{\mathbf{R}}_{ns}\hat{\mathbf{f}}_{s,lp} + g,
@f}

where \f$\hat{\mathbf{f}}_{s,lp}\f$ is \f$\tilde{\mathbf{f}}_{s,lp}\f$ compensated with the estimated scale factors
and biases.

The update is applied only if the vehicle is not accelerating much, i.e. if all of the following hold:
- the IMU is not being extrapolated,
- \f$\left|\|\tilde{\mathbf{f}}_s\| - g\right| \le \gamma_1\f$ for the latest raw sample,
- \f$\left|\|\tilde{\mathbf{f}}_{s,lp}\| - g\right| \le \gamma_2\f$ for the low-pass filtered specific force,

where \f$\gamma_1,\gamma_2\f$ are tuning parameters of the IMU model.

\subsection p_dd_subsec_initialization Initialization

The filter stays in the INIT mode until all buffers are full and the vehicle is quasi-static:

- \f$\left|\|\tilde{\mathbf{f}}_s\| - \|\tilde{\mathbf{f}}_{s,lp}\|\right| < 0.5\f$ m/s² for at least 100
  consecutive epochs (about 1 s), and
- \f$\left|\|\tilde{\mathbf{f}}_{s,lp}\| - g\right| \le 0.8\f$ m/s², and
- the pressure measurement can be converted to an altitude (`NNavigationUtilities::HeightFromPressure()` is
  defined only for pressures corresponding to about -2 km to 11 km).

Roll and pitch are then computed from the mean raw specific force \f$\bar{\mathbf{f}}_s\f$ of the buffer,
yaw is set to zero (arbitrary, heading is not estimated):

@f{equation}{
\varphi = \mathrm{atan2}(-\bar f_{s,y},\,-\bar f_{s,z}), \qquad \vartheta = \arcsin\left(\bar f_{s,x} / \|\bar{\mathbf{f}}_s\|\right), \qquad \psi = 0,
@f}

and \f$\mathbf{q}\f$ is the quaternion of these aerospace Euler angles (see \ref p_ccc_subsec_euler_angles).
Height is initialised from the pressure, \f$h = h_{baro}(p)\f$; velocity, biases and the NED acceleration are
zero, scale factors are one. \f$\mathbf{P}\f$ is diagonal with the squares of the initial standard deviations
from `CKfTuningParamsDatabase`.

\subsection p_dd_subsec_divergence_handling Divergence handling

**Altitude reset** (`CBahrsFilter::handleHeightDivergence()`). The vertical channel is declared diverged
when \f$P_{hh} \ge 10^4\ \mathrm{m}^2\f$, which happens when barometric updates are missing for a long time.
It is declared healthy again when \f$P_{hh}\f$ falls below the same threshold. While diverged:

- \f$h\f$ and \f$v_d\f$ are forced to zero after every state prediction,
- the \f$h\f$ and \f$v_d\f$ rows of \f$\mathbf{A}\f$ and \f$Q_{d,v_dv_d}\f$ are zero, so the channel is not propagated,
- after every update the correlations of \f$h\f$ and \f$v_d\f$ with all other states are removed, and
  \f$P_{hh} = 9\cdot10^6\ \mathrm{m}^2\f$ (3000 m), \f$P_{v_dv_d} = 9\cdot10^4\ \mathrm{m}^2/\mathrm{s}^2\f$ (300 m/s).

With this huge prior the first accepted pressure update practically resets the height to the barometric
value and clears the flag. The remaining states are not affected. The flag is reported in
`SOutputData::bVerticalChannelDiverged_`.

**Full reset** (`CBahrsFilter::handleAttitudeDivergence()`). If \f$P_{\psi_N\psi_N}\f$ or \f$P_{\psi_E\psi_E}\f$
exceeds 0.0305 rad² (standard deviation \f$\pi/18\f$, i.e. 10°), the filter returns to the INIT mode and discards
the buffers and the divergence flag. The same happens on the timing violations listed in
\ref p_dd_subsubsec_state_ode. The filter then has to wait for a quasi-static period again
(\ref p_dd_subsec_initialization).

\section p_dd_sec_sensor_monitors Sensor monitors

\subsection p_dd_subsec_parity_space Parity space method

The monitors exploit the sensor redundancy: the BAHRS has three sensors of each kind, so each scalar signal
(for example the specific force along the x axis) is measured by up to three sensors. A monitor checks every scalar
signal independently with the parity space method (`CParityMonitor`), which detects a failure and, if possible,
isolates the faulty sensor, without a model of the measured signal.

Consider \f$m \in \{2, 3\}\f$ sensors that measure the same scalar quantity \f$x\f$. The measurements are
collected in the vector \f$\mathbf{y}\f$:

@f{equation}{
\mathbf{y} = \mathbf{H}\,x + \mathbf{r} + \boldsymbol\beta, \qquad
\mathbf{H} = \begin{pmatrix} 1 & \dots & 1 \end{pmatrix}^T, \qquad
\mathbf{r} \sim \mathcal{N}\left(\mathbf{0}, \boldsymbol\Sigma\right), \qquad
\boldsymbol\Sigma = \mathrm{diag}\left(\sigma_1^2, \dots, \sigma_m^2\right),
@f}

where \f$\mathbf{r}\f$ is zero-mean Gaussian white noise with sensor-specific variances \f$\sigma_i^2\f$, and
\f$\boldsymbol\beta\f$ is the fault vector, which is zero if all sensors are healthy.

\subsubsection p_dd_subsubsec_parity_vector Parity vector

The parity matrix \f$\mathbf{V}\f$ has \f$m-1\f$ orthonormal rows that are orthogonal to \f$\mathbf{H}\f$:

@f{equation}{
\mathbf{V}\mathbf{H} = \mathbf{0}, \qquad \mathbf{V}\mathbf{V}^T = \mathbf{I}.
@f}

For two and three sensors

@f{equation}{
\mathbf{V}_2 = \begin{pmatrix} \tfrac{1}{\sqrt{2}} & -\tfrac{1}{\sqrt{2}} \end{pmatrix}, \qquad
\mathbf{V}_3 = \begin{pmatrix}
\tfrac{1}{\sqrt{2}} & -\tfrac{1}{\sqrt{2}} & 0 \\
\tfrac{1}{\sqrt{6}} & \tfrac{1}{\sqrt{6}} & -\tfrac{2}{\sqrt{6}}
\end{pmatrix}.
@f}

The parity vector \f$\mathbf{p} = \mathbf{V}\mathbf{y}\f$ does not depend on the measured quantity,

@f{equation}{
\mathbf{p} = \mathbf{V}\left(\mathbf{H}\,x + \mathbf{r} + \boldsymbol\beta\right) = \mathbf{V}\mathbf{r} + \mathbf{V}\boldsymbol\beta .
@f}

Without a fault, \f$\mathrm{E}[\mathbf{p}] = \mathbf{0}\f$ and
\f$\mathrm{E}[\mathbf{p}\mathbf{p}^T] = \mathbf{V}\boldsymbol\Sigma\mathbf{V}^T\f$. Hence the decision variable

@f{equation}{
D = \mathbf{p}^T\left(\mathbf{V}\boldsymbol\Sigma\mathbf{V}^T\right)^{-1}\mathbf{p}
@f}

is \f$\chi^2\f$ distributed with \f$m-1\f$ degrees of freedom. In case of a fault with
\f$\mathbf{V}\boldsymbol\beta \neq \mathbf{0}\f$ the expectation is \f$\mathrm{E}[\mathbf{p}] = \mathbf{V}\boldsymbol\beta\f$,
and \f$D\f$ becomes non-centrally distributed. A common-mode fault \f$\boldsymbol\beta = c\,\mathbf{H}\f$, which affects all
sensors equally, gives \f$\mathbf{V}\boldsymbol\beta = \mathbf{0}\f$ and cannot be detected by the parity space method.
For equal variances \f$\sigma^2\f$ the decision variable reduces to \f$D = \mathbf{p}^T\mathbf{p}/\sigma^2\f$.

\subsubsection p_dd_subsubsec_parity_detection Fault detection

0. Declare an acceptable false alarm probability \f$\alpha\f$ and find the threshold \f$T_\alpha\f$ with
   \f$P(D > T_\alpha) = \alpha\f$ from the \f$\chi^2\f$ distribution with \f$m-1\f$ degrees of freedom.
1. At each epoch compute \f$D\f$.
2. Declare a fault if \f$D > T_\alpha\f$.

The same test is also applied to the low-pass filtered measurements \f$\mathbf{y}_{lp}\f$, with the variances
\f$\boldsymbol\Sigma_{lp}\f$ of the filtered noise and with its own threshold. Filtering reduces the noise, so where this
test is enabled, it detects small and slowly growing errors that the test on the unfiltered measurements misses.
A fault is declared if either test fails. The thresholds are tuning parameters of each monitor
(`CParityMonitor::SParameters`). Some monitors (attitude, vertical channel, magnetic heading) disable the
low-pass test by setting its threshold to a very large value.

With \f$m = 2\f$ sensors a failure can be detected, but it is not possible to tell which sensor is faulty.
With \f$m = 1\f$ sensor there is no redundancy and the monitor reports that it is unavailable.
The measurements of sensors that are marked invalid are excluded, so \f$m\f$ is the number of valid sensors.

\subsubsection p_dd_subsubsec_parity_isolation Fault isolation

Isolation is possible with \f$m = 3\f$ sensors and is based on the assumption that only one sensor is faulty,
\f$\boldsymbol\beta = (0, \dots, 0, \beta_i, 0, \dots, 0)^T\f$. If a fault is detected, the sensors are excluded one by one
in the order of their index. The remaining two sensors are checked with the detection algorithm above, using
\f$m = 2\f$. The first excluded sensor for which the remaining pair passes the check is declared faulty. If no pair passes,
the isolation fails.

The decision is statistical, and it has limitations. The first passing pair is only a candidate: the pair may pass
although the excluded sensor is healthy, for example if the fault is small. Also, a healthy pair may fail the check
because of ordinary noise, in which case the isolation fails or points to another sensor. Failed isolation can
result from multiple faults, an unmodelled disturbance, or ordinary noise.
