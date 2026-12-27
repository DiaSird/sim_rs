# 5. Flight control

Code: [`core/src/flight`](../../core/src/flight): `transfer.rs`, `linear.rs`, `autopilot.rs`,
`simulation.rs`.

## 5.1 Transfer functions

The Laplace transform of the linear model gives the response of an output
$y = \mathbf{c}^T\mathbf{x}$ to one input:

$$
G(s) = \mathbf{c}^T(sI - A)^{-1}\mathbf{b} = \frac{N(s)}{D(s)}
$$

The Faddeev-LeVerrier recursion finds both polynomials without symbolic algebra. Starting from
$M_1 = I$, for $k = 1 \dots 4$:

$$
n_k = \mathbf{c}^T M_k\mathbf{b}, \qquad
d_k = -\frac{1}{k}\,\mathrm{tr}(AM_k), \qquad
M_{k+1} = AM_k + d_kI
$$

$$
N(s) = n_1s^3 + n_2s^2 + n_3s + n_4, \qquad D(s) = s^4 + d_1s^3 + d_2s^2 + d_3s + d_4
$$

The program offers elevator to pitch attitude $\theta/\delta_e$ and pitch rate $q/\delta_e$, aileron
to bank $\phi/\delta_a$, and rudder to yaw rate $r/\delta_r$ and sideslip $\beta/\delta_r$.

**Poles and zeros** are the roots of $D$ and $N$. The Durand-Kerner iteration finds all roots at
once:

$$
z_i \leftarrow z_i - \frac{P(z_i)}{\prod_{j\ne i}(z_i - z_j)}
$$

**Step response.** The transfer function is written in controllable canonical form and integrated
with the Runge-Kutta method.

**Frequency response.** $G(i\omega)$ gives gain $20\log_{10}|G|$ and phase $\arg G$.

### The gain over the complex plane

The *Transfer function* picture of the viewer draws $20\log_{10}|G(s)|$ over $s = \sigma + i\omega$.
The surface rises without limit at the poles, so the natural modes appear as peaks, and it falls
into pits at the zeros. Its height is cut off at −60 and 40 dB. The line along the imaginary axis,
$|G(i\omega)|$, is the frequency response of the Bode plot. A peak close to that axis is a poorly
damped motion.

## 5.2 Structure of the autopilot

Fast inner loops hold the attitude; slower outer loops tell them which attitude to hold.

```mermaid
flowchart LR
  A[altitude error] --> B[climb rate] --> C[pitch attitude] --> D[elevator]
  Q[pitch rate] --> D
  H[heading error] --> K[bank angle] --> L[aileron]
  P[roll rate] --> L
  R[yaw rate, washed out] --> U[rudder]
  M[Mach error] --> T[thrust]
```

## 5.3 Inner loops by pole placement

The full model is replaced by the second-order system that dominates each axis. Its characteristic
polynomial is matched to $s^2 + 2\zeta\omega s + \omega^2$: rate feedback sets the damping, attitude
feedback the frequency. $Z_w, M_q, \dots$ are elements of $A$ and $B$.

**Pitch damper.** The short period has

$$
\omega_{sp}^2 = Z_wM_q - Z_qM_w, \qquad 2\zeta_{sp}\omega_{sp} = -(Z_w + M_q) .
$$

Pitch-rate feedback adds the damping that is missing for $\zeta = 0.8$:

$$
K_q = -\frac{\max\left(0,\ 2\cdot0.8\,\omega_{sp} + Z_w + M_q\right)}{|M_{\delta_e}|}
$$

**Pitch-attitude hold** uses $K_\theta = -0.6\,\omega_{sp}^2/|M_{\delta_e}|$ and an integral gain
$K_i = 0.25\,\omega_{sp}K_\theta$, which removes the steady error:

$$
\delta_e = K_\theta(\theta_c - \theta) + K_i\int(\theta_c - \theta)\,dt - K_q(q - q_\text{turn}),
\qquad q_\text{turn} = \frac{g}{V}\tan\phi\sin\phi
$$

The gains are negative because positive elevator pitches the nose down. $q_\text{turn}$ is the pitch
rate of a steady turn, which the damper must not oppose.

**Bank-angle hold.** Roll follows $\dot p = L_pp + L_{\delta_a}\delta_a$. For
$\omega = 0.9$ rad/s and $\zeta = 0.9$:

$$
K_\phi = \frac{\omega^2}{L_{\delta_a}}, \qquad
K_p = \frac{\max(0,\ 2\zeta\omega + L_p)}{L_{\delta_a}}, \qquad
\delta_a = K_\phi(\phi_c - \phi) - K_pp
$$

**Yaw damper.** The Dutch roll is approximated by $v$ and $r$ with
$\omega_{dr}^2 = Y_vN_r - Y_rN_v$. The rudder raises its damping to $\zeta = 0.5$:

$$
K_r = \frac{\max\left(0,\ 2\cdot0.5\,\omega_{dr} + Y_v + N_r\right)}{|N_{\delta_r}|}, \qquad
\delta_r = K_r\,\frac{\tau s}{\tau s + 1}\,r, \quad \tau = 3\ \text{s}
$$

The washout filter passes fast oscillations and blocks the constant yaw rate of a turn.

## 5.4 Outer loops

**Altitude.** The height error asks for a climb rate, limited to ±10 m/s, and the flight-path error
sets the pitch attitude:

$$
\dot h_c = 0.08\,(h_c - h), \qquad e_\gamma = \frac{\dot h_c - \dot h}{V}, \qquad
\theta_c = 0.6\,e_\gamma + \int 0.15\,e_\gamma\,dt
$$

**Heading.** A coordinated turn obeys $\tan\phi = V\dot\psi/g$. The heading error, taken the short
way round, asks for a turn rate and so for a bank angle of at most 25°:

$$
\phi_c = \arctan\left(\frac{0.08\,V}{g}\,(\psi_c - \psi)\right)
$$

**Speed.** With $e_V = M_ca - V$, thrust covers the acceleration and the weight component along the
flight path:

$$
T_c = T_b + m\left(\mathrm{clamp}(0.1\,e_V, \pm0.8) + g\frac{\dot h}{V}\right), \qquad
\dot T_b = 0.004\,m\,e_V
$$

The integrator $T_b$ stops while the thrust is at a limit. Without this anti-windup the aircraft
would overshoot the target speed.

## 5.5 Actuators and engines

Surfaces and engines follow their commands as first-order lags,
$\dot\delta = (\delta_c - \delta)/\tau$, with $\tau = 0.05$ s for surfaces and 2 s for thrust.
Deflections are limited to ±20° for elevator and aileron and ±25° for the rudder.

## 5.6 Gain scheduling

Control power grows with dynamic pressure, so fixed gains would be too weak at low speed or too
strong at high speed. Every 5 s the program trims the aircraft at its present height and Mach number,
linearises it and designs the gains again. The integrators keep their values, so the surfaces do not
jump.

## 5.7 Stability margins

The design above ignores the actuator lag. The margins of the complete open loop show whether it is
still sound. For pitch, with the damper included:

$$
L_\theta(s) = \frac{K_qs^2 + K_\theta s + K_i}{s}\,\frac{\theta}{\delta_e}(s)\,\frac{1}{0.05s + 1}
$$

and for roll $L_\phi(s) = (K_ps + K_\phi)\,\dfrac{\phi}{\delta_a}(s)\,\dfrac{1}{0.05s+1}$.

- **Phase margin**: $180^\circ + \arg L$ where $|L| = 1$. It tells how much extra delay is allowed.
- **Gain margin**: $-20\log_{10}|L|$ where $\arg L = -180^\circ$. It tells by how much the loop gain
  may grow.

Common targets are 45° and 6 dB. The program scans 4000 points from 0.001 to 100 rad/s,
interpolates the crossings and reports the smallest margins.

## 5.8 Limits

There is no wind or gust, no sensor noise, no structural mode, no flap or landing gear, and no
take-off or landing. The control laws are textbook designs, not those of Boeing or Airbus.
