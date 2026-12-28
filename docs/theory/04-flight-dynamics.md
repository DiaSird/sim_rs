# 4. Flight dynamics

Code: [`core/src/flight`](../../core/src/flight): `atmosphere.rs`, `aero.rs`, `dynamics.rs`,
`linear.rs`, `gear.rs`.

This chapter uses body axes as is usual in flight mechanics: $x$ forward, $y$ right, $z$ down.
Positive elevator is trailing edge down.

## 4.1 Atmosphere

International standard atmosphere with $T_0 = 288.15$ K, $p_0 = 101325$ Pa, lapse rate
$\lambda = 0.0065$ K/m and $R = 287.053$ J/(kg K). Up to 11 km:

$$
T = T_0 - \lambda h, \qquad p = p_0\left(\frac{T}{T_0}\right)^{g/(R\lambda)}
$$

Above that, up to 20 km, $T$ is constant and $p = p_{11}\exp\left(-g(h - h_{11})/(RT)\right)$.
Density and sound speed are $\rho = p/(RT)$ and $a = \sqrt{\gamma R T}$.

## 4.2 Equations of motion

The aircraft is a rigid body over a flat Earth. The state is
$(u, v, w, p, q, r, \phi, \theta, \psi, x_N, x_E, h)$. Newton's law in rotating axes gives

$$
\begin{aligned}
\dot u &= rv - qw - g\sin\theta + X/m \\
\dot v &= pw - ru + g\cos\theta\sin\phi + Y/m \\
\dot w &= qu - pv + g\cos\theta\cos\phi + Z/m
\end{aligned}
$$

Euler's equations with principal moments of inertia give

$$
\begin{aligned}
I_x\dot p &= (I_y - I_z)\,qr + \mathcal{L} \\
I_y\dot q &= (I_z - I_x)\,rp + \mathcal{M} \\
I_z\dot r &= (I_x - I_y)\,pq + \mathcal{N}
\end{aligned}
$$

and the attitude follows from

$$
\begin{aligned}
\dot\phi &= p + (q\sin\phi + r\cos\phi)\tan\theta \\
\dot\theta &= q\cos\phi - r\sin\phi \\
\dot\psi &= (q\sin\phi + r\cos\phi)/\cos\theta
\end{aligned}
$$

These angles are singular at $\theta = \pm 90^\circ$, which an airliner never reaches. The state
advances with the classical fourth-order Runge-Kutta method at a step of 0.01 s.

## 4.3 Aerodynamic forces

Incidence, sideslip and dynamic pressure are

$$
\alpha = \arctan\frac{w}{u}, \qquad \beta = \arcsin\frac{v}{V}, \qquad
\bar q = \tfrac12\rho V^2 .
$$

Rates are made dimensionless: $\hat q = q\bar c/2V$, $\hat p = pb/2V$, $\hat r = rb/2V$. With
elevator $\delta_e$, aileron $\delta_a$ and rudder $\delta_r$ the coefficients are

$$
\begin{aligned}
C_L &= C_{L0} + C_{L\alpha}\alpha + C_{Lq}\hat q + C_{L\delta_e}\delta_e \\
C_D &= C_{D0} + C_L^2/(\pi A e) \\
C_m &= C_{m0} + C_{m\alpha}\alpha + C_{mq}\hat q + C_{m\delta_e}\delta_e \\
C_Y &= C_{Y\beta}\beta + C_{Yr}\hat r + C_{Y\delta_r}\delta_r \\
C_l &= (C_{l\beta} + C'_{l\beta}C_L)\beta + C_{lp}\hat p + C'_{lr}C_L\hat r
      + C_{l\delta_a}\delta_a + C_{l\delta_r}\delta_r \\
C_n &= C_{n\beta}\beta + C'_{np}C_L\hat p + C_{nr}\hat r
      + C'_{n\delta_a}C_L\delta_a + C_{n\delta_r}\delta_r
\end{aligned}
$$

A prime marks a derivative per unit of lift coefficient. Lift and drag turn into body axes through
$\alpha$; thrust $T$ acts along $x$:

$$
X = \bar qS(C_L\sin\alpha - C_D\cos\alpha) + T, \qquad
Z = -\bar qS(C_L\cos\alpha + C_D\sin\alpha)
$$

## 4.4 Derivatives from the geometry

The derivatives are estimated from the shape in chapter 1, not taken from a wind tunnel. The mean
aerodynamic chord and its position are integrals over the span,

$$
\bar c = \frac{\int c^2\,d\eta}{\int c\,d\eta}, \qquad
\bar y = \frac{b}{2}\,\frac{\int c\,\eta\,d\eta}{\int c\,d\eta} .
$$

The lift slope of a swept, tapered surface in subsonic compressible flow (Polhamus) is

$$
a = \frac{2\pi A}{2 + \sqrt{\dfrac{A^2\beta_M^2}{\kappa^2}
\left(1 + \dfrac{\tan^2\Lambda_{c/2}}{\beta_M^2}\right) + 4}},
\qquad \beta_M^2 = 1 - M^2, \quad \kappa = 0.97 .
$$

The wing deflects the air ahead of the tail downwards by
$\varepsilon_\alpha = 2a_w/(\pi A)$ per unit incidence. With the tail contribution
$a_t = \eta_t\,a_h S_h/S$, tail efficiency $\eta_t = 0.95$ and arm $\ell_h$:

$$
\begin{aligned}
C_{L\alpha} &= a_w + a_t(1 - \varepsilon_\alpha) \\
C_{m\alpha} &= C_{m\alpha,\text{body}} - a_t\frac{\ell_h}{\bar c}(1 - \varepsilon_\alpha) \\
C_{mq} &= -2a_t\left(\frac{\ell_h}{\bar c}\right)^2(1.1 + \varepsilon_\alpha) \\
C_{m\delta_e} &= -a_t\frac{\ell_h}{\bar c}\,\tau_e, \qquad \tau_e = 0.5
\end{aligned}
$$

The centre of gravity sits at the quarter point of the mean chord, so the wing itself contributes no
$C_{m\alpha}$. The body term is destabilising and the tail outweighs it. The term
$\varepsilon_\alpha$ in $C_{mq}$ is the lag of the downwash, lumped with the pitch rate.

The fin gives the lateral derivatives. With $a_f = \eta_t\,a_v S_v/S$, arm $\ell_v$, height $z_v$
and wing taper $\lambda$:

$$
\begin{aligned}
C_{n\beta} &= a_f\frac{\ell_v}{b} - C_{n\beta,\text{body}}, &
C_{nr} &= -2a_f\left(\frac{\ell_v}{b}\right)^2 - 0.02 \\
C_{l\beta} &= -a_f\frac{z_v}{b} - \frac{1 + 2\lambda}{6(1+\lambda)}\,a_w\Gamma, &
C'_{l\beta} &= -\frac{1 + 2\lambda}{6(1+\lambda)}\tan\Lambda_{c/4} \\
C_{lp} &= -\frac{a_w}{12}\,\frac{1 + 3\lambda}{1 + \lambda}, &
C_{l\delta_a} &= \frac{2a_w\tau_a}{Sb}\int_{0.70}^{0.95}c\,y\,dy, \quad \tau_a = 0.4
\end{aligned}
$$

These methods give first estimates and have not been checked against flight-test data.
Buffet and the transonic drag rise are not modelled.

### Flaps, landing gear and stall

Each setting runs from 0 to 1. The values are typical ones, not those of a particular type:

| Setting | Lift | Drag $\Delta C_D$ | Moment $\Delta C_m$ |
| --- | --- | --- | --- |
| Flaps | $\Delta C_L = 1.1$ | 0.045 | −0.06 |
| Landing gear | none | 0.018 | none |
| Spoilers | halved | 0.05 | none |

The lift coefficient grows in proportion to the incidence up to 0.2 below its largest value, 1.5 plus the
part of the flaps. From there it bends smoothly towards that value, and the lift that is lost adds
drag. The lift does not fall again beyond the stall, there is no hysteresis, and a wing does not drop.

## 4.5 Trim

Steady level flight needs $\dot u = \dot w = \dot q = 0$. The fixed-point iteration

$$
C_L = \frac{mg - T\sin\alpha}{\bar qS}, \quad
\alpha = \frac{C_L - C_{L0} - C_{L\delta_e}\delta_e}{C_{L\alpha}}, \quad
\delta_e = -\frac{C_{m0} + C_{m\alpha}\alpha}{C_{m\delta_e}}, \quad
T = \frac{\bar qS\,C_D}{\cos\alpha}
$$

converges quickly, because each quantity depends only weakly on the next. The condition is refused if
$C_L \ge 1.3$ or if the thrust exceeds what the engines give,
$T_\text{max} = T_0(\rho/\rho_0)^{0.8}$.

With flaps the lift limit rises by their part.

## 4.6 Linear model

For small motions about trim, $\dot{\mathbf{x}} = A\mathbf{x} + B\mathbf{u}$. Both matrices come
from central differences of the full nonlinear equations, for example

$$
A_{ij} = \frac{f_i(\mathbf{x}_0 + h\mathbf{e}_j) - f_i(\mathbf{x}_0 - h\mathbf{e}_j)}{2h} .
$$

In symmetric flight the motion separates into two independent systems of fourth order:

- longitudinal: $\mathbf{x} = (u, w, q, \theta)$, $\mathbf{u} = (\delta_e, T)$
- lateral: $\mathbf{x} = (v, p, r, \phi)$, $\mathbf{u} = (\delta_a, \delta_r)$

## 4.7 Natural modes

The eigenvalues of $A$ are the poles $s = -\zeta\omega_n \pm i\omega_n\sqrt{1-\zeta^2}$. A
conventional aircraft shows five modes, which the program recognises from their pattern:

| Mode | System | Character |
| --- | --- | --- |
| Short period | longitudinal, faster pair | rapid pitching at nearly constant speed |
| Phugoid | longitudinal, slower pair | slow exchange of speed and height |
| Dutch roll | lateral pair | yaw and roll oscillation, weakly damped at altitude |
| Roll subsidence | lateral, fast real pole | roll rate settles after an aileron input |
| Spiral | lateral, slow real pole | bank angle drifts back, or slowly away |

If the poles do not fit this pattern they are listed as *other*.

## 4.8 On the ground

The ground is flat at altitude zero. Each of the three struts is a spring with a damper. With the
compression $d$ of a strut:

$$
F_n = \max\left(0,\ k d + c\dot d\right)
$$

$k$ lets the struts sink in by 0.25 m under the weight, of which 7 % rests on the nose wheel. The tyres
add a rolling friction of 1.5 % of $F_n$, up to 35 % on the main wheels when braking, and a side force
that opposes sliding. The nose wheel turns with the rudder.

Gear length and position follow from the size of the fuselage and the engines, not from published data.
A touchdown at more than 5 m/s, or a contact of the fuselage, a wing tip or an engine, ends the flight.
