# sim_rs

An interactive aircraft simulator in Rust. It computes the air flow around an airliner, the stress in
its structure, the air in its cabin, the state of its engines and its flight under automatic control,
and shows the results in 3D while they develop.

![Aircraft in its paint](docs/img/overview.png)

## What it does

| Area | Method |
| --- | --- |
| Outer flow | Compressible Euler equations with the energy equation, by finite differences (FDM) or finite volumes (FVM). Switch at any time. |
| Structure | Finite element model of shells and beams, with real window and door openings that show stress concentration |
| Flight control | Nonlinear six-degree-of-freedom flight, natural modes, transfer functions, autopilot with stability margins |
| Whole flight | Automatic take-off, climb, cruise, descent and landing, with flaps, landing gear and brakes |
| Flight simulator | Fly between airports in Japan, by keyboard, game controller or autopilot, while the air flow, the stress and the control system answer live |
| Cabin | Air flow and temperature between the seats |
| Engine | Turbofan cycle: temperature, pressure, velocity and rotor stress |
| Checks | Built-in comparison with exact and published solutions |

Aircraft: Boeing 737-800, Boeing 787-8 and Airbus A320-200. A new one needs only a data file, see
[Adding an aircraft](docs/theory/01-aircraft-modelling.md#18-adding-an-aircraft).

## Pictures

Pressure and speed around a 737-800 at Mach 0.78:

![Pressure](docs/img/pressure.png)
![Speed](docs/img/speed.png)

Skin temperature, and stress under air loads and cabin pressure:

![Temperature](docs/img/temperature.png)
![Stress](docs/img/stress.png)

Click the fuselage to open the cabin, or an engine to open the nacelle:

![Cabin](docs/img/cabin.png)
![Engine](docs/img/engine.png)

The computation grids: finite elements of the skin and the structure behind it, the grid points of FDM,
and the control volumes of FVM with the body as the flow solver sees it:

![Finite elements](docs/img/elements.png)
![Grid of the finite differences](docs/img/fdm_grid.png)
![Grid of the finite volumes](docs/img/fvm_grid.png)

A whole flight under automatic control, here just after take-off and just before touchdown:

![Take-off](docs/img/takeoff.png)
![Landing](docs/img/landing.png)

The flight simulator on its three routes: take-off in Tokyo with the pressure on the aircraft, cruise
towards Osaka with the charts of the control system, and the approach to Okinawa:

![Take-off from Haneda](docs/img/route_takeoff.png)
![Cruise towards Itami](docs/img/route_cruise.png)
![Approach to Naha](docs/img/route_landing.png)

Free flight by hand. The pressure on the aircraft in a roll, and the stress while the nose is pulled up:

![Pressure in a roll](docs/img/pilot.png)
![Stress while pulling up](docs/img/pilot_stress.png)

The autopilot flies a climb, a turn and an acceleration:

![Flight control](docs/img/flight.png)

The control surfaces move with the autopilot, and the transfer function rises to a peak at each natural
motion:

![Aircraft and controls](docs/img/attitude.png)
![Transfer function](docs/img/transfer.png)

The solvers compared with theory:

![Theory check](docs/img/theory.png)
![Theory check of the structure](docs/img/theory_structure.png)

The same cases colored by the difference:

![Difference from theory](docs/img/theory_difference.png)

## Getting started

You need a current stable Rust toolchain, a processor with AVX2 and FMA, and a graphics card that
supports Vulkan, DirectX 12 or Metal.

```sh
cargo build --release
```

This builds the viewer as `target/release/sim_gui` (`sim_gui.exe` on Windows). To build and start it in
one step:

```sh
cargo run --release -p sim_gui
```

Ready-made programs for Windows and Linux are attached to each successful run of the
[CI workflow](https://github.com/DiaSird/sim_rs/actions/workflows/ci.yml), under *Artifacts*.
Downloading them needs a GitHub account.

1. Choose an aircraft and a method. FVM is the better choice above about Mach 0.7, where shocks form.
2. Press **Run**. The flow is close to steady after 1000 to 1500 steps.
3. Choose what the colours show: paint, pressure, speed, temperature or stress.
4. Drag to rotate, right-drag to move, use the wheel to zoom. Click the fuselage or an engine to look
   inside.

**Computation grids.** The *Computation grids* section on the left draws the finite elements in the paint
or stress view, and the flow grid on the slice plane in the other views. The FDM and FVM pictures show
the same grid in the way each method uses it.

**From runway to runway.** On the *Flight control* page, choose *Runway to runway* and press the start
button. The list of flight phases shows the progress.

**Flight simulator.** Choose a route on the *Flight simulator* page:

| Route | Runways | Cruise | Flight time |
| --- | --- | --- | --- |
| Tokyo Haneda to Sapporo New Chitose | 34L to 01L | 10,000 m, Mach 0.76 | 72 min |
| Tokyo Haneda to Osaka Itami | 16R to 32L | 7,000 m, Mach 0.70 | 44 min |
| Fukuoka to Okinawa Naha | 16L to 18L | 10,000 m, Mach 0.76 | 75 min |

Press *Run* or the space bar to take off. Follow the pink frames; on the approach, keep both pink bars in
the middle. The time scale goes up to 30, and *Skip to the next phase* jumps ahead. At first the copilot
sets thrust, flaps, landing gear and brakes, so you only steer. The autopilot can take over at any time.
*Free flight* starts in the air instead.

A game controller is found by itself, also when you connect it later:

| Controller | Keys | Effect |
| --- | --- | --- |
| Left stick | S W A D or arrows | Pitch and bank. Pull the stick or press S to raise the nose |
| Right stick, L1 and R1 | Q, E | Rudder, and steering on the ground |
| R2, L2 | R, F | More thrust, less thrust |
| A or × | T | Autopilot on and off |
| Y or △ | C | Copilot on and off |
| X or □ | G | Landing gear |
| B or ○ | B | Brakes and spoilers, while held |
| Up, down | Z, X | Flaps in, flaps out |
| Start | Space | Pause |


You can also drag the stick on the screen with the mouse. The flow needs about 15 seconds to settle at the
start. *Change from level flight* shows only what your steering changes, once the flight has reached its
cruise or you have set a reference yourself.

**Full or half.** The full analysis computes both sides and allows sideslip. The half analysis assumes a
symmetry plane and takes about half the time.

The interface is in English; switch to Japanese at the top right. All texts are in
[`gui/translation`](gui/translation).

![Japanese interface](docs/img/japanese.png)

To take the pictures above again:

```sh
cargo run --release -p sim_gui -- --tour docs/img
```

On Linux the controller support needs the package `libudev-dev` (Debian, Ubuntu) for building.

If the linker is not found on Windows, install the Visual Studio *Desktop development with C++* tools.
Settings for a single computer can go into `.cargo/local.toml`, which git ignores.

## Performance

Measured on a Ryzen 7 5800H (8 cores) with the interactive grid and the whole aircraft:

| | Cells | Flow memory | Steps per second |
| --- | --- | --- | --- |
| 737-800 | 1.42 million | 103 MB | 12 to 18 |
| 787-8 | 1.50 million | 108 MB | 10 to 16 |
| A320-200 | 1.46 million | 105 MB | 11 to 18 |

The range covers both methods and different runs. Drawing runs in its own thread, so the view stays
responsive while the flow is computed. To measure your own machine:

```sh
cargo run --release -p sim_core --example bench
```

rayon spreads the work over all processor cores and SIMD handles eight cells at a time. Memory is kept
low by the data layout, about 70 bytes per cell.

## Accuracy

The simulator shows how air, structure and control behave. It is not a design tool.

- Manufacturers do not publish their geometry, structure or control laws. Shapes are rebuilt from
  dimensions, and many values are estimates. The data files mark them.
- The flow has no viscosity, so there is no friction and no stall, and **drag is not reliable**.
- Wing tips are about one cell thick on the interactive grid, so pressures there are coarse.
- The deformation of the structure does not change the flow.
- The flight model uses its own estimated coefficients. Runways are flat, at sea level and without wind.
- While you fly, the flow is computed on a coarse grid that keeps up with the flight. It shows where
  pressure and stress change, but its lift differs from that of the flight model.

[Verification](docs/theory/07-verification.md) lists the measured differences from theory.

## Documentation

[docs/theory](docs/theory/README.md) explains the equations, the modelling of the aircraft and the
control theory.

## Layout

- `core` (`sim_core`): solvers and data, without any user interface
- `gui` (`sim_gui`): the viewer

```sh
cargo test --release --workspace
```

Not implemented yet: smoothed particle hydrodynamics (SPH), CUDA and two-way coupling between flow and
structure.

## Data

Runways: [OurAirports](https://ourairports.com/data/). Coast:
[Natural Earth](https://www.naturalearthdata.com/). Both are in the public domain.

## Licence

[MIT](LICENSE)
