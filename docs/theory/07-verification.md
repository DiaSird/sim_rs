# 7. Verification

Code: [`core/src/theory.rs`](../../core/src/theory.rs), tests in [`core/tests`](../../core/tests). The
*Theory check* page of the viewer runs these cases and draws both curves.

Each case is also drawn in 3D, with simulation and theory side by side or colored by their difference.
The cavity has no theoretical field, because the reference only gives heat transfer.

The error is the root mean square of the difference between simulation and theory, divided by the
range of the theory (or by its size where the theory is constant).

| Case | Checks | Theory | Error |
| --- | --- | --- | --- |
| Shock tube | both flow methods in time | exact Riemann solution | 1.1 % (FDM and FVM) |
| Sphere at Mach 0.3 | embedded boundary | potential flow | 11.9 % (FDM), 13.9 % (FVM) |
| Plate with a hole | membrane stress, concentration | Kirsch | 1.3 % |
| Pressurised cylinder | shells under cabin pressure | $pr/t$ | 0.2 % |
| Heated cavity | cabin air and heat | de Vahl Davis (1983) | 2.7 % |

## 7.1 Shock tube

Gas at $(\rho, p) = (1, 1)$ is separated from gas at $(0.125, 0.1)$. After the wall is removed an
expansion, a contact surface and a shock travel apart. The pressure $p^*$ between them solves

$$
f_L(p^*) + f_R(p^*) + u_R - u_L = 0, \quad
f_K(p) = \begin{cases}
(p - p_K)\sqrt{\dfrac{2/((\gamma + 1)\rho_K)}{p + \frac{\gamma - 1}{\gamma + 1}p_K}} & p > p_K\\[2ex]
\dfrac{2a_K}{\gamma - 1}\left[\left(\dfrac{p}{p_K}\right)^{\frac{\gamma - 1}{2\gamma}} - 1\right] & p \le p_K
\end{cases}
$$

FDM shows small ripples behind the shock, which FVM does not.

## 7.2 Sphere

Potential flow gives $C_p(\theta) = 1 - \frac94\sin^2\theta$ with $\theta$ measured from the front.
Theory predicts full pressure recovery at the back. The stepped wall creates a small numerical wake
there, which explains most of the difference and also why computed drag is unreliable.

## 7.3 Hole in a plate

For a hole of radius $a$ under remote stress $\sigma$, on the line across the pull:

$$
\sigma_\theta = \frac{\sigma}{2}\left(2 + \frac{a^2}{r^2} + 3\frac{a^4}{r^4}\right), \qquad
\sigma_r = \frac{3\sigma}{2}\left(\frac{a^2}{r^2} - \frac{a^4}{r^4}\right)
$$

The 3D picture uses the whole solution, at the angle $\theta$ from the pull:

$$
\sigma_r = \frac{\sigma}{2}\left[1 - \frac{a^2}{r^2} + \left(1 - 4\frac{a^2}{r^2} + 3\frac{a^4}{r^4}\right)\cos 2\theta\right]
$$

$$
\sigma_\theta = \frac{\sigma}{2}\left[1 + \frac{a^2}{r^2} - \left(1 + 3\frac{a^4}{r^4}\right)\cos 2\theta\right], \quad
\tau_{r\theta} = -\frac{\sigma}{2}\left(1 + 2\frac{a^2}{r^2} - 3\frac{a^4}{r^4}\right)\sin 2\theta
$$

At the edge the stress is three times the remote value. This is the effect behind the stress peaks at
windows and doors.

## 7.4 Cylinder

A thin cylinder with radius $r$ and wall $t$ carries the hoop stress $\sigma = pr/t$. A real fuselage
stays below this value, because frames and floor share the load.

## 7.5 Heated cavity

A square cavity has a hot left and a cold right wall. The result is the mean Nusselt number, the heat
flow relative to pure conduction, at Prandtl number 0.71:

| Rayleigh number | $10^3$ | $10^4$ | $10^5$ |
| --- | --- | --- | --- |
| Reference | 1.118 | 2.243 | 4.519 |

## 7.6 The aircraft itself

There is no exact solution for an aircraft. The viewer compares three numbers of the running flow with
simple theory:

- **Lift** with $C_L = C_{L0} + C_{L\alpha}\alpha$ from
  [section 4.4](04-flight-dynamics.md#44-derivatives-from-the-geometry). This is itself an estimate.
- **Highest pressure coefficient** with the value where the air comes to rest:

$$
C_{p,0} = \frac{\left(1 + \frac{\gamma-1}{2}M^2\right)^{\gamma/(\gamma-1)} - 1}{\frac{\gamma}{2}M^2}
$$

- **Highest skin temperature** with the stagnation temperature
  $T_0/T_\infty = 1 + \frac{\gamma-1}{2}M^2$. The computed value can exceed it by a few percent, which
  is an error of the first-order wall treatment.

A 737-800 at Mach 0.78 and 2° (FVM, 1.42 million cells, 1500 steps) gives:

| | Theory | Simulation | Difference |
| --- | --- | --- | --- |
| $C_L$ | 0.408 | 0.332 | −19 % |
| Highest $C_p$ | 1.16 | 0.86 | −26 % |
| Highest $T/T_\infty$ | 1.122 | 1.166 | +4 % |

The pressure peak on the nose is smaller than a grid cell and is averaged away. Finer grids reduce this
error.

## References

- E. F. Toro, *Riemann Solvers and Numerical Methods for Fluid Dynamics*, Springer.
- A. Jameson, W. Schmidt, E. Turkel, *Numerical Solution of the Euler Equations by Finite Volume
  Methods Using Runge-Kutta Time-Stepping Schemes*, AIAA 81-1259, 1981.
- J.-L. Batoz, K.-J. Bathe, L.-W. Ho, *A study of three-node triangular plate bending elements*, Int. J.
  Numer. Meth. Eng. 15, 1980.
- G. de Vahl Davis, *Natural convection of air in a square cavity: a bench mark numerical solution*, Int.
  J. Numer. Meth. Fluids 3, 1983.
- B. L. Stevens, F. L. Lewis, *Aircraft Control and Simulation*, Wiley.
- B. Etkin, L. D. Reid, *Dynamics of Flight: Stability and Control*, Wiley.
- J. D. Mattingly, *Elements of Gas Turbine Propulsion*, McGraw-Hill.
