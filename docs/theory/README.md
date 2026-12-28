# Theory

These notes explain the equations behind the simulator, how the code solves them and where the
results stop being trustworthy. They assume basic knowledge of fluid mechanics, structures and
control.

1. [Aircraft modelling](01-aircraft-modelling.md): shape, mass and materials
2. [Fluid flow](02-fluid-flow.md): Euler equations, FVM, FDM, embedded boundary, temperature
3. [Structure](03-structure.md): shell and beam elements, loads, stress
4. [Flight dynamics](04-flight-dynamics.md): equations of motion, derivatives, trim, natural modes
5. [Flight control](05-flight-control.md): transfer functions, autopilot, stability margins
6. [Cabin air and engine](06-cabin-and-engine.md): buoyant flow and the turbofan cycle
7. [Verification](07-verification.md): comparison with exact and published solutions

How the models feed each other:

```mermaid
flowchart LR
  D[Aircraft data] --> F[Outer flow]
  D --> S[Structure]
  D --> C[Flight dynamics and control]
  D --> E[Engine cycle]
  C -- "speed, angles, rotation, control surfaces (in the flight simulator)" --> F
  F -- pressure --> S
  F -- skin temperature --> K[Cabin air]
```

All links are one-way. Flight dynamics uses its own estimated coefficients, not the computed
flow, so the pressure and stress seen while flying by hand do not act back on the motion.
