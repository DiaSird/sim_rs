# 3. Structure

Code: [`core/src/structure`](../../core/src/structure).

The finite element model turns the air pressure, the cabin pressure and the inertia of the aircraft
into displacements and stresses. Its purpose is to show where stress concentrates, for example at
window corners, door frames and the wing root.

## 3.1 Layout

| Part | Modelled with |
| --- | --- |
| Fuselage skin | shells, with real openings for windows and doors and thicker skin around them |
| Frames and cabin floor | beams |
| Wing and tail | upper and lower skin, front and rear spar, ribs |
| Nacelle | cowl shell with ring frames, hanging from pylon beams |

Wings and tails are joined to the nearest fuselage nodes by stiff links. The fuselage is not cut where
the wing passes. *Computation grids* in the viewer
draws the edges of the shells and, behind them, spars, ribs and beams. Stringers are not modelled one by one: they enter as a bending thickness larger than
the skin, 4 times for the fuselage and 2.5 times for wings and tails. All thicknesses are
representative estimates.

## 3.2 Shell element

Each flat triangle has three nodes with three displacements and three rotations. It combines two
elements that do not interact in a flat plate.

**Membrane.** The constant-strain triangle:

$$
\boldsymbol\varepsilon = B_m\mathbf{u}, \qquad K_m = A\,t\,B_m^TDB_m, \qquad
D = \frac{E}{1 - \nu^2}\begin{pmatrix}1 & \nu & 0\\ \nu & 1 & 0\\ 0 & 0 & \frac{1-\nu}{2}\end{pmatrix}
$$

**Bending.** The discrete Kirchhoff triangle of Batoz, Bathe and Ho. Rotations vary quadratically, and
the condition that normals stay normal holds at the corners and mid-sides. With curvatures
$\boldsymbol\kappa = B_b\mathbf{u}$ and three-point integration:

$$
K_b = \frac{A}{3}\,\frac{t_b^3}{12}\sum_{g=1}^{3}B_b^T(g)\,D\,B_b(g)
$$

**Drilling.** The element has no stiffness against rotation about its normal. A small balanced
stiffness of $10^{-3}EtA$ keeps flat regions solvable and does no work in a rigid rotation.

## 3.3 Beam element

Frames, floor beams, links and pylons are Euler-Bernoulli beams with axial, torsional and bending
stiffness:

$$
k_a = \frac{EA}{\ell}, \qquad k_t = \frac{GJ}{\ell}, \qquad
K_b = \frac{EI}{\ell^3}\begin{pmatrix}
12 & 6\ell & -12 & 6\ell\\ 6\ell & 4\ell^2 & -6\ell & 2\ell^2\\
-12 & -6\ell & 12 & -6\ell\\ 6\ell & 2\ell^2 & -6\ell & 4\ell^2\end{pmatrix}
$$

## 3.4 Loads

- **Air**: each panel takes $-C_p\,q_\infty\mathbf{A}$ from the nearest exposed surface triangle that
  faces the same way. Panels buried in the fuselage take none.
- **Cabin pressure**: $\Delta p = p(h_\text{cabin}) - p(h)$ pushes outwards on the pressurised skin.
  The load on windows and doors goes to the nodes on their rim, and the rear bulkhead passes its force
  to a ring of the fuselage.
- **Inertia**: see below.

## 3.5 Inertia relief

An aircraft in flight has no supports. The applied loads give a resulting force $\mathbf{F}$ and a
moment $\mathbf{M}$ about the centre of gravity, and the airframe accelerates:

$$
\mathbf{a} = \frac{\mathbf{F}}{m}, \qquad \boldsymbol\alpha = I^{-1}\mathbf{M}, \qquad
\mathbf{f}_i = -m_i\left(\mathbf{a} + \boldsymbol\alpha\times(\mathbf{x}_i - \mathbf{x}_c)\right)
$$

Adding $\mathbf{f}_i$ to every node balances all loads. The six supports of the model then carry
nothing and only fix the position. The load factor is $n = a_z/g$; it is 1 in level flight. The flow
is not trimmed, so $n$ differs from 1 unless the angle of attack fits the weight.

## 3.6 Solution

The stiffness matrix $K$ is sparse, symmetric and positive definite. It is factorised once per
aircraft, $K = LL^T$, and each load case then needs only two triangular solves. This is what allows
the stress to follow the developing flow. The matrix mixes membrane and bending stiffness that differ
by many orders of magnitude, so it is stored in `f64`.

## 3.7 Stress

The strain at the two faces of the skin is $\boldsymbol\varepsilon \pm \frac{t_b}{2}\boldsymbol\kappa$.
The larger von Mises stress of the two is shown:

$$
\sigma_v = \sqrt{\sigma_x^2 - \sigma_x\sigma_y + \sigma_y^2 + 3\tau_{xy}^2}
$$

The program also reports the highest ratio of stress to material strength.

## 3.8 Stress while flying by hand

The stiffness matrix does not depend on the flight, so it is factorised once. Each new pressure field
then needs only a new load vector and one solution, about 15 ms, and the stress follows the flight.
Inertia relief (section 3.5) balances whatever lift the flow gives, so a pull-up loads the wing with
more than the weight.

## 3.9 Limits

- Linear and static: no buckling, plasticity, fatigue or vibration.
- The stress at a sharp corner grows as the mesh is refined. Compare places with each other rather
  than reading a peak as a design value.
- The deformation is not passed back to the flow.
- Temperature does not load the structure.
