# 1. Aircraft modelling

Code: [`core/src/aircraft`](../../core/src/aircraft.rs), [`core/src/geometry`](../../core/src/geometry),
data: [`core/aircraft`](../../core/aircraft).

Manufacturers do not publish their CAD models, so the simulator rebuilds each aircraft from a small
set of dimensions. One TOML file per aircraft holds them. Every number carries a `source` and an
`estimated` flag, and the reader refuses files with missing or impossible values. The same
description feeds the flow grid, the structural mesh, the flight dynamics, the cabin and the engine.

Axes of the geometry: $x$ points aft from the nose, $y$ to the right wing, $z$ up. Lengths are in
metres.

## 1.1 Fuselage

The fuselage is a stack of ellipses of width $W$ and height $H$, scaled by $s(x)$ and raised by
$r(x)$. With nose length $L_n$, tail length $L_t$ and total length $L$:

$$
\xi = \max\left(0, \frac{L_n - x}{L_n}\right), \qquad
\zeta = \mathrm{clamp}\left(\frac{x - (L - L_t)}{L_t}, 0, 1\right)
$$

$$
s(x) = \sqrt{1 - \xi^2}\left(1 - 0.95\,\zeta^{1.6}\right), \qquad
r(x) = r_t\,\zeta^{1.5}
$$

The first factor is a half ellipsoid, which gives a blunt nose with a finite stagnation region. The
second closes the tail cone while the axis rises by $r_t$, as needed for rotation at take-off. The
square root is held above 0.02 so that the tip never collapses to a point. Stations follow a cosine
law over the nose, where the curvature is highest.

## 1.2 Wing and tail planform

Let $\eta = y / (b/2)$ run from the centreline to the tip. The chord $c(\eta)$ is linear between the
root, an optional kink and the tip. The quarter-chord line is straight, with sweep $\Lambda$ and
dihedral $\Gamma$:

$$
x_{c/4}(\eta) = x_r + \frac{c_r}{4} + \eta\,\frac{b}{2}\tan\Lambda, \qquad
z(\eta) = z_r + \eta\,\frac{b}{2}\tan\Gamma
$$

Each section is rotated about its quarter chord by the incidence
$i(\eta) = i_r + (i_t - i_r)\,\eta$. The decrease towards the tip is the washout that delays a tip
stall. A fin is the same surface with $\Gamma = 90^\circ$.

## 1.3 Wing section

The real sections are proprietary, so a NACA four-digit section stands in for them. For chord
fraction $x$, thickness ratio $t(\eta)$ (linear from root to tip) and camber $m$ at $p = 0.4$:

$$
z_t = 5t\left(0.2969\sqrt{x} - 0.1260x - 0.3516x^2 + 0.2843x^3 - 0.1036x^4\right)
$$

$$
z_c = \begin{cases}
\dfrac{m}{p^2}\left(2px - x^2\right) & x < p \\
\dfrac{m}{(1-p)^2}\left(1 - 2p + 2px - x^2\right) & x \ge p
\end{cases}
\qquad z_\pm = z_c \pm z_t
$$

The last coefficient is $-0.1036$ rather than $-0.1015$, which closes the trailing edge. A closed
surface is needed to tell inside from outside. Airliners use supercritical sections with a flatter
top, so the computed shock position differs from the real one.

## 1.4 Nacelle

The outer flow sees each nacelle as a closed body of revolution,

$$
R(t) = \frac{D}{2}\max\left(0.3, \sqrt{1 - (2t-1)^4}\right), \quad 0 \le t \le 1 .
$$

Air does not pass through it. The engine cycle is a separate model
([chapter 6](06-cabin-and-engine.md)).

## 1.5 Surface mesh and union of parts

Each part is lofted into its own closed triangle mesh. The volume follows from the divergence
theorem and must be positive, which proves that all triangles face outwards:

$$
V = \frac{1}{6}\sum_{T}\mathbf{a}\cdot(\mathbf{b}\times\mathbf{c})
$$

Parts may overlap, for example the wing root and the fuselage. Instead of cutting the meshes
against each other, the grid embedding counts how many parts a line is inside of
([section 2.5](02-fluid-flow.md#25-embedded-boundary)). Triangles that lie inside another part are
*not exposed* and carry no pressure.

## 1.6 Mass and inertia

The flight model uses radii of gyration that are typical of jet transports:

$$
I_x = m\left(0.25\,\frac{b}{2}\right)^2, \quad
I_y = m\left(0.38\,\frac{L}{2}\right)^2, \quad
I_z = m\left(0.23\left(\frac{b}{2} + \frac{L}{2}\right)\right)^2
$$

Products of inertia are neglected. The structural model instead distributes the mass over its nodes:
skins and frames by their volume, the engines on their mounts, 30 % of the remaining mass as fuel
in the wing box and the rest on the cabin floor.

## 1.7 Materials

| Material | Used for | Density | $E$ | $\nu$ | Strength |
| --- | --- | --- | --- | --- | --- |
| Aluminium 2024-T3 | 737 and A320 fuselage | 2780 kg/m³ | 73.1 GPa | 0.33 | 345 MPa |
| Aluminium 7075-T6 | 737 wing and tail, A320 wing | 2810 kg/m³ | 71.7 GPa | 0.33 | 503 MPa |
| Carbon/epoxy, quasi-isotropic | all of the 787, A320 tail, all nacelles | 1550 kg/m³ | 55 GPa | 0.32 | 550 MPa |

The values come from data sheets and are stored with their sources in
[`core/materials.toml`](../../core/materials.toml), together with thermal conductivity, specific heat
and thermal expansion. The exact alloys and laminates of several parts are assumptions and are marked
as estimated. A laminate is not isotropic. The quasi-isotropic average describes global stiffness,
not the stress in single plies.

## 1.8 Adding an aircraft

Copy one of the files in `core/aircraft`, change the numbers and put the copy into a folder named
`aircraft` in the directory from which you start the program. No code has to change.
