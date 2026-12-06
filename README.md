# F-16 nonlinear simulation

Open this `F16Sim` folder in MATLAB. It contains two starting examples:

| Run | What it does |
| --- | --- |
| `demo_f16` | Trims and simulates the nonlinear plant with MATLAB's `ode45`. |
| `demo_simulink` | Runs the nonlinear Simulink model, including actuator and leading-edge flap dynamics. |

Both examples start in level flight. For the assignment, set `velocity = 600`,
`altitude = 10000`, and `fidelity = 0` at the top of the chosen example;
its saved defaults may differ. Other settings control duration and replay.
Fidelity `0` selects the low-fidelity model and `1` the high-fidelity model.
Each example leaves `trim`, `t` and `x` in the workspace and plots altitude
and airspeed. Both call `setup_f16` automatically; do not add the entire
folder tree with `genpath`.

## MATLAB

```matlab
demo_f16
```

This example holds thrust, control surfaces and leading-edge flap (LEF) at
their trim values. The main functions can also be used directly:

```matlab
setup_f16
trim = f16_trim(600,10000,0,'level');
[t,x] = f16_simulate(trim,linspace(0,5,151));
```

## Simulink

```matlab
demo_simulink
open_system('F16Block')   % Inspect or edit the model; press Run to repeat.
```

The example initializes the model's workspace variables and returns the full
simulation result as `out`. Set `elevatorDoublet = 0.5` in the example to
exercise the elevator command. Doublets switch at 1, 3 and 5 seconds; increase
`stopTime` beyond 5 seconds to see the response after the command returns to
trim. Aileron and rudder doublets are available in the same settings section.

This model runs numerically without any live 3D scene or joystick.

## Assignment beacon sequencer

`simulink/VOR_beacons.slx` contains the complete eight-beacon mission. After
`setup_f16`, open it with `open_system('VOR_beacons')` and copy its chart into
your controller model. No route data or altitude lookup needs to be loaded
from the workspace.

Connect slant range to the active ground beacon to input `R` in metres. The
five outputs are, in order, `id`, `npos` [m North], `epos` [m East], `psi_ref`
[degrees clockwise from North, inbound course], and `h_ref` [ft]. The first
four outputs retain their original meanings; altitude is the fifth output.
`h_ref` is the commanded aircraft altitude, while station elevation is zero.
Convert the plant's feet/radians explicitly at this interface.

The chart starts at beacon 1 and repeats 1 through 8 continuously. At each
0.1 s tick, a valid range `0 <= R < 7500` selects the next beacon for the
following tick; equality holds the current target. All five outputs change
together. The chart uses Moore semantics so range can be calculated from
its position outputs and fed back directly without an algebraic loop. Apply
altitude-reference shaping in the controller, as specified in the assignment.

## Optional MATLAB replay

Set `showReplay = true` in either example, or run this after a simulation:

```matlab
f16_replay(t,x)
```

The replay uses ordinary MATLAB graphics and the included F-16 mesh. It runs
after the simulation and can be stopped by closing its window. No aircraft
visualization toolbox is needed. Retain the license and attribution in
`visualization/assets` when distributing the mesh.

## State and input conventions

`x` contains **absolute** plant states in this order:

```text
north east altitude phi theta psi V alpha beta p q r
```

Positions are in ft, speed in ft/s, angles in rad and body rates in rad/s.
Plant inputs following these 12 states are
`[thrust elevator aileron rudder LEF fidelity]`: thrust is in lbf and surface
deflections are in degrees. `nlplant` returns 12 derivatives followed by six
auxiliary outputs, not 18 state derivatives.

The historical Simulink signal `out.y_sim` stores angles/rates in degrees.
`demo_simulink` converts its first 12 columns into `x` in the conventions above.
Use `t` (from `out.T`) with these samples; `out.tout` has a different logging
interval. The MATLAB and Simulink examples use different actuator/LEF models
and need not agree away from equilibrium.

## Requirements and setup

- MATLAB and a matching `nlplant` MEX binary for the MATLAB example and replay.
  The included binary is for 64-bit Windows. No Optimization Toolbox is needed.
- Simulink for `demo_simulink`.
- Stateflow for the assignment beacon sequencer.
- Simulink Control Design and Control System Toolbox to generate the
  controller-design matrices with `FindF16Dynamics`.

Development uses MATLAB/Simulink R2026a on Windows. The current aircraft
models, controller template, and beacon sequencer are saved in R2026a;
compatibility with earlier releases has not been checked. To rebuild the
plant, including on Linux or macOS, configure a supported C compiler and run:

```matlab
mex -setup C
setup_f16(true)
```

`setup_f16` selects this folder because the C plant reads `model_data` using
relative paths. Stay in this folder when running Simulink or calling the MEX
directly. The MATLAB trim/simulation functions restore the caller's folder
after their own calculations. Generated Simulink files go to a temporary
folder so they do not accumulate in the distribution.

## Supporting files

| Folder | Contents |
| --- | --- |
| `model` | Nonlinear plant source/binary, trim solver and MATLAB integration. |
| `model_data` | Aerodynamic lookup tables required by the plant. |
| `simulink` | Nonlinear model, actuator library, beacon sequencer and model icons. |
| `visualization` | Optional MATLAB replay and licensed mesh. |
| `analysis` | Level-flight linearization, controller-design matrices and modal plots. |
| `docs` | Model notes and historical manual. |

## Linearized matrices for controller design

Set `velocity = 600`, `altitude = 10000`, and `fidelity = 0` at the top of
`FindF16Dynamics` for the assignment, then run `setup_f16; FindF16Dynamics`.
Each run trims and linearizes the selected model and leaves these
**numeric matrices** in the MATLAB workspace:

| Model | Matrices | State-space object |
| --- | --- | --- |
| Longitudinal | `A_long`, `B_long`, `C_long`, `D_long` | `SS_long` |
| Lateral | `A_lat`, `B_lat`, `C_lat`, `D_lat` | `SS_lat` |
| Full coupled model | `A`, `B`, `C`, `D` | `SS` |

Each set represents `dx = A*x + B*u`, `y = C*x + D*u` for perturbations about
its trim. The matching state-space objects carry the matrix ordering in
`.StateName`, `.InputName` and `.OutputName`. The trim report is `trim`.
The trim calculation and Simulink plant use the same selected fidelity;
plot titles identify that selection.

Angular/rate outputs use radians and radians per second, matching the
controller template. The six longitudinal outputs are `h`, `theta`, `Vt`,
`alpha`, `q`, and `ncg_z`. Here `ncg_z` is the dimensionless increment
`n_z` about trim; in the nonlinear template the same name denotes the total
measurement `ncg_z = n_0 + n_z`. Surface-command inputs remain in degrees
and thrust-command inputs in lbf.

These models include actuator dynamics. The low/high-fidelity longitudinal
models have 7/9 states, including the high-fidelity LEF states; the lateral
models each have 9 states. The longitudinal inputs are thrust and elevator;
the lateral inputs are thrust, aileron and rudder. Inspect the names before
selecting the states and channels needed for a controller. See the model
notes for the scope of the longitudinal/lateral approximation.

The script also initializes the trim workspace variables needed by
`Controller_template.slx`. Run it before opening or simulating your
controller template; keep controller parameters in a separate setup script
because `FindF16Dynamics` clears the workspace when it starts.

Trim acceptance, maneuver definitions and previous numerical corrections are
explained in [the model notes](docs/MODEL_NOTES.md). The
[historical manual](docs/F16Manual.pdf) describes the original model; use this
README for current setup and running instructions.

Link for Google Docs Group 12: https://docs.google.com/document/d/1yyKAPdzoNiFajP44moozNjv2dkiCdKfjPRnv19rNjgM/edit?usp=sharing
