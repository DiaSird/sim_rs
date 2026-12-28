# 2. Fluid flow

Code: [`core/src/fluid`](../../core/src/fluid), [`core/src/grid.rs`](../../core/src/grid.rs),
[`core/src/embed.rs`](../../core/src/embed.rs).

## 2.1 Governing equations

Air is an ideal gas without friction, described by the compressible Euler equations: conservation of
mass, momentum and **energy**.

$$
\frac{\partial\mathbf{U}}{\partial t} + \sum_{d=1}^{3}\frac{\partial\mathbf{F}_d}{\partial x_d} = 0,
\qquad
\mathbf{U} = \begin{pmatrix}\rho\\ \rho\mathbf{v}\\ E\end{pmatrix}, \qquad
\mathbf{F}_d = \begin{pmatrix}\rho v_d\\ \rho v_d\mathbf{v} + p\,\mathbf{e}_d\\ (E + p)v_d\end{pmatrix}
$$

$$
E = \frac{p}{\gamma - 1} + \tfrac12\rho|\mathbf{v}|^2, \qquad \gamma = 1.4
$$

The energy equation yields the temperature through $T = p/(\rho R)$. Heat conduction, viscosity and
turbulence are left out: a boundary layer on an airliner is a few centimetres thick, far below the
cell size. As a consequence the lift and the pressure field are meaningful, the total drag is not.

**Units.** The solver scales density with $\rho_\infty$, velocity with $a_\infty$ and temperature
with $T_\infty$. The free stream is then $\rho = 1$, $p = 1/\gamma$, $T = \gamma p/\rho = 1$ and
$|\mathbf{v}| = M_\infty$. Altitude enters only when results are converted to physical units.

## 2.2 Finite volumes (FVM)

The mean of $\mathbf{U}$ over a cell changes by the fluxes through its six faces:

$$
\frac{d\mathbf{U}_i}{dt} = -\sum_{d=1}^{3}
\frac{\hat{\mathbf{F}}_{i+1/2} - \hat{\mathbf{F}}_{i-1/2}}{\Delta x_d}
$$

**Reconstruction.** The primitive variables $(\rho, \mathbf{v}, p)$ are extended linearly to the
faces. The van Albada limiter prevents new extrema at shocks. With $a = q_i - q_{i-1}$ and
$b = q_{i+1} - q_i$:

$$
q_{i+1/2}^L = q_i + \tfrac12\phi(a, b), \qquad
\phi(a, b) = \begin{cases}\dfrac{ab(a+b)}{a^2 + b^2} & ab > 0\\ 0 & \text{otherwise}\end{cases}
$$

If the extended density or pressure is not positive, the cell value is used.

**Riemann solver.** Two states meet at each face. HLLC replaces the exact solution by three waves
with speeds $S_L$, $S_M$ and $S_R$:

$$
S_L = \min(u_L - a_L,\ u_R - a_R), \qquad S_R = \max(u_L + a_L,\ u_R + a_R)
$$

$$
S_M = \frac{p_R - p_L + \rho_Lu_L(S_L - u_L) - \rho_Ru_R(S_R - u_R)}
{\rho_L(S_L - u_L) - \rho_R(S_R - u_R)}
$$

Shocks and contact surfaces stay sharp, so this method suits transonic cruise.

## 2.3 Finite differences (FDM)

The derivative of the flux is a fourth-order central difference, written as a difference of face
fluxes so that mass, momentum and energy are conserved. On stretched cells the formal order is lower:

$$
\hat{\mathbf{F}}_{i+1/2} = \frac{7(\mathbf{F}_i + \mathbf{F}_{i+1}) - (\mathbf{F}_{i-1} + \mathbf{F}_{i+2})}{12}
- \lambda\left(\epsilon_2\,\delta\mathbf{U} - \epsilon_4\,\delta^3\mathbf{U}\right)
$$

with $\delta\mathbf{U} = \mathbf{U}_{i+1} - \mathbf{U}_i$,
$\delta^3\mathbf{U} = \mathbf{U}_{i+2} - 3\mathbf{U}_{i+1} + 3\mathbf{U}_i - \mathbf{U}_{i-1}$ and the
largest wave speed $\lambda = \max(|u| + a)$ of the two cells. Central differences alone are unstable
at shocks. The artificial viscosity of Jameson, Schmidt and Turkel adds damping where a sensor sees a
kink in the pressure:

$$
\nu_i = \frac{|p_{i+1} - 2p_i + p_{i-1}|}{p_{i+1} + 2p_i + p_{i-1}}, \quad
\epsilon_2 = \tfrac12\max(\nu_i, \nu_{i+1}), \quad
\epsilon_4 = \max\left(0, \tfrac1{32} - \epsilon_2\right)
$$

FDM is cheap and accurate in smooth flow but smears shocks more than FVM does.

## 2.4 Time integration

Both methods use the strong-stability-preserving Runge-Kutta method of third order:

$$
\begin{aligned}
\mathbf{U}^{(1)} &= \mathbf{U}^n + \Delta t\,\mathbf{R}(\mathbf{U}^n) \\
\mathbf{U}^{(2)} &= \tfrac34\mathbf{U}^n + \tfrac14\left(\mathbf{U}^{(1)} + \Delta t\,\mathbf{R}(\mathbf{U}^{(1)})\right) \\
\mathbf{U}^{n+1} &= \tfrac13\mathbf{U}^n + \tfrac23\left(\mathbf{U}^{(2)} + \Delta t\,\mathbf{R}(\mathbf{U}^{(2)})\right)
\end{aligned}
$$

For steady flow every cell advances with its own largest step (local time stepping),

$$
\Delta t = \frac{\mathrm{CFL}}{\sum_d(|v_d| + a)/\Delta x_d}, \qquad \mathrm{CFL} = 0.8 .
$$

The history is then not physical, only the converged state is. The first 200 steps use the strongly
damped Rusanov flux while the impulsive start fades. The density residual, the root mean square of
$\partial\rho/\partial t$, shows convergence.

## 2.5 Embedded boundary

**Grid.** Cells are cubes of size $h$ in a box around the aircraft and grow outwards by a constant
ratio until the far field. The program finds the smallest $h$ that respects the requested number of
cells. FDM and FVM share this grid, so switching the method changes nothing else.

**Inside and outside.** For every grid line the program collects the intersections with all part
surfaces and counts how many parts the line is inside of. Cell centres with a count above zero are
solid. If a surface crosses between two neighbouring centres, that face becomes a wall. A wing
thinner than a cell therefore still blocks the flow, and the two sides never mix.

**Slip wall.** Gas slides along the *true* surface with normal $\mathbf{n}$, not along the
stair-stepped cell faces. The wall flux uses the pressure of the cell and the velocity

$$
\mathbf{v}_w = \mathbf{v} - (\mathbf{v}\cdot\mathbf{n})\,\mathbf{n} .
$$

In an oblique wall gas enters through some steps and leaves through others, and both nearly cancel. In
a gap only one cell wide between two surfaces, such as nacelle and wing, they do not cancel and the
error feeds itself. There $\mathbf{v}_w = 0$, which leaves only the pressure. A cell is treated as such a gap when
it has walls on both sides along one axis, or two walls whose normals satisfy
$\mathbf{n}_a\cdot\mathbf{n}_b < -0.5$.

This treatment conserves momentum but not mass exactly at the wall. It is first-order accurate there,
which is the main source of error on thin parts such as wing tips.

**Showing the grid.** The viewer draws the grid on the slice plane. For FVM the lines are the borders of
the control volumes; for FDM they connect the cell centres, which are the grid points. Orange marks
walls. *Aircraft as the flow solver sees it* draws all wall faces, so the steps become visible.

## 2.6 Outer boundary and symmetry plane

At the far field the one-dimensional Riemann invariants normal to the boundary combine the inner
state $i$ and the free stream $\infty$:

$$
R^+ = v_{n,i} + \frac{2a_i}{\gamma - 1}, \quad
R^- = v_{n,\infty} - \frac{2a_\infty}{\gamma - 1}, \quad
v_n = \frac{R^+ + R^-}{2}, \quad a = \frac{\gamma - 1}{4}(R^+ - R^-)
$$

Entropy and tangential velocity come from the side the gas arrives from, so waves leave without strong
reflections.

The **half analysis** keeps only $y > 0$. Ghost cells behind the plane $y = 0$ mirror the state with
$v_y \to -v_y$, and the results are reflected for display. This is exact for symmetric flight and
needs about half the work. Sideslip needs the **full analysis**.

## 2.7 Surface results

Every surface triangle averages the wall cells around it that face the same way, with Gaussian weights
over about 1.5 cells. This smooths the scatter of the steps. The results are

$$
C_p = \frac{p - p_\infty}{\tfrac12\rho_\infty V_\infty^2}, \qquad
C_F = -\frac{1}{S}\sum_T C_{p,T}\,\mathbf{A}_T .
$$

$C_L$ is the component of $C_F$ across the free stream. The skin temperature is that of an insulated
wall under a turbulent boundary layer,

$$
\frac{T_\text{skin}}{T_\infty} = \frac{T}{T_\infty}
+ r\,\frac{\gamma - 1}{2}\,\frac{|\mathbf{v}|^2}{a_\infty^2}, \qquad r = 0.89 .
$$

## 2.8 Following a flight

In the flight simulator ([section 5.9](05-flight-control.md#59-flying-by-hand)) the flow does
not start again for each new condition. About 20 times a second the flight passes on its Mach number,
incidence, sideslip, rotation rates and control surface angles, and the solver continues from the
present flow.

- **Speed and direction.** Seen from the aircraft all air changes its velocity at once, so the change
  of the free stream is added to every cell while density and pressure stay.
- **Rotation.** The wall at $\mathbf{r}$ moves at
  $\boldsymbol\omega\times(\mathbf{r} - \mathbf{r}_{cg})$, and the gas next to it takes over the
  normal part of that velocity:

$$
\mathbf{v}_w = \mathbf{v} - \left(\mathbf{v}\cdot\mathbf{n} - w_n\right)\mathbf{n}, \qquad
w_n = \left(\boldsymbol\omega\times(\mathbf{r} - \mathbf{r}_{cg})\right)\cdot\mathbf{n}
$$

- **Control surfaces.** A deflected surface turns its normal $\mathbf{n}$ while the cells stay as they
  are. This needs no new grid.

The grid for this has about 400,000 cells, less than a third of the interactive one, and its far
field lies 1.5 aircraft lengths away instead of 5.

Limits: local time stepping makes the flow quasi-steady, so delays such as that of the downwash are not
physical. Turned normals represent small deflections; fully extended flaps change far less than in
reality. At speeds below Mach 0.2, as on the
runway, the flow is computed at Mach 0.2, while the loads on the structure use the true speed. The free
stream is limited to Mach 0.2 to 0.9, −8° to 16° incidence and 12° sideslip. The
landing gear and the spoilers are not part of the flow. The rotation moves the walls only: the
centrifugal and Coriolis effects on the air are left out.

## 2.9 Implementation

- Fields are separate `f32` arrays per variable. Three states, the time step and a flag byte take
  65 bytes per cell.
- The `Scheme` and `Real` traits let one source compile to scalar code and to eight-lane SIMD.
- rayon distributes blocks of grid layers over the processor cores. It makes the solver faster; the
  memory is saved by the data layout.
