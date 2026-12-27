# 6. Cabin air and engine

Code: [`core/src/detail`](../../core/src/detail). Both open when you click the fuselage or an engine.

## 6.1 Cabin air

Cabin air is slow and nearly incompressible. In a cross-section with $y$ across and $z$ up it follows
the Boussinesq equations, where density varies only in the buoyancy term:

$$
\begin{aligned}
\nabla\cdot\mathbf{u} &= 0 \\
\frac{\partial\mathbf{u}}{\partial t} + \mathbf{u}\cdot\nabla\mathbf{u}
 &= -\nabla P + \nu\nabla^2\mathbf{u} + g\,\beta\,(T - T_0)\,\mathbf{e}_z \\
\frac{\partial T}{\partial t} + \mathbf{u}\cdot\nabla T &= \alpha\nabla^2T + \text{sources}
\end{aligned}
$$

$P$ is pressure over density and $\beta = 1/T_0$. The jets keep the air turbulent. A constant
effective viscosity $\nu = 6\cdot10^{-4}$ m²/s (assumed) and $\alpha = \nu/0.9$ stand in for this.

**Method.** Finite differences on a staggered grid: velocities on cell faces, pressure and temperature
at cell centres. Each step has three parts.

1. Advection, friction and buoyancy give a provisional velocity $\mathbf{u}^*$.
2. A pressure correction makes it free of sources, solved with red-black over-relaxation:

$$
\nabla^2P = \frac{\nabla\cdot\mathbf{u}^*}{\Delta t}, \qquad \mathbf{u} = \mathbf{u}^* - \Delta t\,\nabla P
$$

3. The energy equation carries the temperature.

Advection blends central and upwind values with the weight $\max(0, 1 - 2\nu/(|u|h))$, so that no
oscillations appear.

**Boundary conditions**

| Place | Condition |
| --- | --- |
| Seated person | 75 W of heat, spread over the surface |
| Side wall | heat flow $U(T_\text{skin} - T)$ through skin and 9 cm of insulation |
| Ceiling slots | supply air, 9.4 litres per second and person |
| Floor beside the wall | outlet |
| Floor, bins, ceiling | insulated |

The wall conductance is $1/U = d_\text{ins}/k_\text{ins} + d_\text{skin}/k_\text{skin}$. The skin
temperature comes from the outer flow ([section 2.7](02-fluid-flow.md#27-surface-results)). This is
the thermal link between the outside and the cabin.

The section is two-dimensional. Air movement along the cabin and single seat rows are not resolved.

## 6.2 Turbofan cycle

The engine is a one-dimensional chain of components with typical efficiencies. Total temperature $T$
and total pressure $p$ change from station to station. Cold air has $\gamma = 1.4$,
$c_p = 1005$ J/(kg K); hot gas has $\gamma = 1.333$, $c_p = 1148$ J/(kg K).

**Intake.** With $\vartheta = 1 + 0.2M^2$: $T_2 = T_\infty\vartheta$ and
$p_2 = 0.99\,p_\infty\vartheta^{3.5}$. The air flow follows from the fan area $A_f$ and an axial Mach
number of 0.55 at the fan:

$$
\dot m = \rho_sv_sA_f, \qquad \dot m_\text{core} = \frac{\dot m}{1 + \mathrm{BPR}}
$$

**Compression** with ratio $\pi$ and polytropic efficiency $e_c$ (0.91 for the fan, 0.90 for the core):

$$
T_\text{out} = T_\text{in}\,\pi^{(\gamma - 1)/(\gamma e_c)}
$$

**Combustion** up to the turbine inlet temperature $T_4$ needs the fuel-air ratio

$$
f = \frac{c_{p,h}T_4 - c_{p,c}T_3}{\eta_bH - c_{p,h}T_4}, \qquad H = 43.1\ \text{MJ/kg}, \quad
\eta_b = 0.995, \quad p_4 = 0.95\,p_3 .
$$

**Turbines.** Each turbine drives what sits on its shaft: the high-pressure turbine the compressor,
the low-pressure turbine fan and booster. The power balance gives the temperature drop, and

$$
p_\text{out} = p_\text{in}\left(\frac{T_\text{out}}{T_\text{in}}\right)^{\gamma/((\gamma - 1)e_t)},
\qquad e_t = 0.90 .
$$

**Nozzles** are convergent. The exit Mach number follows from the pressure ratio and cannot exceed 1.
The net thrust of core $c$ and bypass $b$ is

$$
F = \dot m_cv_c + \dot m_bv_b - \dot mV + (p_c - p_\infty)A_c + (p_b - p_\infty)A_b .
$$

**Part load.** Throttle scales $T_4$ relative to the air entering the engine. Pressure ratios and
shaft speeds follow simple power laws. These are a fit, not a component map.

**Stress.** Rotor blades carry their own centrifugal load. For material density $\rho$, shaft speed
$\omega$ and radii $r_i, r_o$, with a taper factor of 0.55:

$$
\sigma = 0.55\,\rho\,\omega^2\,\frac{r_o^2 - r_i^2}{2}
$$

Fan blades count with half the density because they are hollow. Fixed casings show the hoop stress
$\Delta p\,r/t$. Gas bending, thermal stress and discs are not included.
