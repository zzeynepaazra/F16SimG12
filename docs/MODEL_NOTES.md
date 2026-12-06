# Model and trim notes

## Trim interface

`f16_trim(velocity,altitude,fidelity,mode,rate,guess)` returns the state,
thrust, control surfaces, LEF, complete plant input `xu`, derivatives,
residuals, tolerances, acceptance flag, cost and solver diagnostics.
Velocity is in ft/s, altitude in ft and the prescribed rate in deg/s.
The optional five-element starting guess is
`[thrust_lbf elevator_deg alpha_deg aileron_deg rudder_deg]`.
These are optimizer starting values, not prescribed controls or a state vector.

Acceptance requires each of `Vdot`, `alphadot`, `betadot`, `pdot`, `qdot`,
`rdot` to be within `[1e-3,1e-6,1e-6,1e-6,1e-6,1e-6]` in their respective
ft/s^2, rad/s and rad/s^2 units. Cost is the sum of squared
tolerance-normalized residuals. Zero instantaneous climb and prescribed
attitude kinematics are imposed analytically. Position derivatives need not
vanish: a trimmed aircraft still travels.

The solver uses damped finite-difference least squares with scaled, smoothly
bounded coordinates. It needs no Optimization Toolbox. A local solver cannot
guarantee feasibility or global convergence. `f16_trim` returns rejected
results with a warning for inspection; simulation requires an accepted trim.
`FindF16Dynamics` uses the same result structure and refuses to linearize
from a rejected trim.

## Maneuver definitions

```matlab
level  = f16_trim(500,10000,1,'level');
turn   = f16_trim(500,10000,1,'turn',3);
pullup = f16_trim(500,10000,1,'pullup',3);
roll   = f16_trim(500,10000,1,'roll',3);
```

- `level`: wings level, zero body rates and zero climb; sideslip may vary.
- `turn`: coordinated constant-altitude turn, beta = 0; the prescribed rate
  is heading rate, not body yaw rate. Bank is an optimization variable.
- `pullup`: instantaneous body pitch rate q at zero bank and instantaneous
  zero climb.
- `roll`: instantaneous body roll rate p at zero bank and instantaneous
  zero climb; the prescribed value is not a bank angle.

For turns, body rates are `p=-omega*sin(theta)`,
`q=omega*sin(phi)*cos(theta)`, `r=omega*cos(phi)*cos(theta)`.
Pullup and roll are instantaneous operating points, not sustained
constant-state trajectories. Their subsequent attitude and flight path change.

## Previous numerical corrections retained in this package

The earlier implementation fixed both bank and sideslip to zero while solving
five variables. At 500 ft/s and 10,000 ft, the original high-fidelity trim had
`betadot` approximately -8.300e-4 rad/s even though its optimizer had converged.
The current wings-level formulation allows sideslip to vary and balances all
six acceleration residuals. Its high-fidelity sideslip is approximately
-0.3217 deg at this condition. This is a property of this model's tables,
not a claim about the real aircraft. Heading and ground track can differ.
If beta must be zero, the zero-rate `turn` formulation allows bank to vary.

Optimizer convergence alone does not establish equilibrium. The previous
weighted objective mixed units and clipped trial controls; the current
interface reports physical residuals and returns the actual evaluated inputs.

The C pitch-rate force term uses `delta_Czq_lef`, the damping increment loaded
by the aerodynamic routine. An earlier version used the static increment
`delta_Cz_lef` in that location. This correction follows the coefficient
definitions and parallel X-force/pitching-moment terms; it does not revalidate
all aerodynamic tables. It changes high-fidelity pitch-rate dynamics while
leaving q = 0 level trim unchanged.

The MEX rejects malformed/nonfinite inputs. Fidelity selection tolerates
perturbations of 0.001 around 0/1 so numerical differentiation does not switch
models because of integer truncation. Trim searches keep alpha within the
shared LEF table range: -20 to 45 deg for high fidelity, -10 to 45 deg for low
fidelity. These are table-access limits, not a validated flight envelope.
The original model's deep-stall correction remains disabled.

## Linearization and controller-design matrices

`FindF16Dynamics` trims and linearizes one selected fidelity per run. Edit
`fidelity` at the top: 0 for low fidelity, 1 for high fidelity. It passes an
operating point to `linearize` and normalizes state ordering by name. It
includes high-fidelity LEF states in the longitudinal submodel only when
that fidelity is selected. The full low/high-fidelity models have 16/18 states; their
longitudinal submodels have 7/9 states on the tested release.

The script exposes numeric `A_long`, `B_long`, `C_long`, `D_long` and
`A_lat`, `B_lat`, `C_lat`, `D_lat` matrices for controller design. The full
matrices are `A`, `B`, `C`, `D`. All describe perturbations about the selected
`trim` report. The corresponding `SS_long`, `SS_lat` and `SS` objects retain
state, input and output names in matrix order. Output names are the same
for either fidelity, and plot titles identify the selected model.

The longitudinal states are `h`, `theta`, `Vt`, `alpha`, `q`, thrust and
elevator actuator states, plus two LEF states in high fidelity. Its inputs
are thrust/elevator commands and its outputs are `h`, `theta`, `Vt`, `alpha`,
`q`, and `ncg_z` (six outputs). The existing lateral extraction retains
`phi`, `psi`, `Vt`, `beta`, `p`, `r`, thrust, aileron and rudder actuator states. Its inputs are
thrust/aileron/rudder commands and its outputs are `phi`, `psi`, `Vt`,
`beta`, `p`, `r`. Thus these are augmented models, rather than the usual
four-state textbook reductions.

Angular and angular-rate outputs of `SS`, `SS_long`, and `SS_lat` are in
radians and radians per second; positions are in ft, airspeed in ft/s, and
`ncg_z` is dimensionless. Command inputs use lbf for thrust and degrees for
control surfaces. The matrices already include actuator dynamics.

In the nonlinear controller template, `ncg_z` is the total upward-positive
normal specific force at the centre of gravity divided by g. Its nominal
trim value is `n_0`, approximately 1 in steady wings-level flight. As all
linear-model outputs are perturbations, the `SS_long` output named `ncg_z`
is the increment `n_z = ncg_z - n_0`; do not subtract trim from it again.
The historical `F16Block` demonstration output `y_sim` still uses degrees
for angles/rates; its conversion in `demo_simulink` remains necessary.

Longitudinal/lateral separation is an approximation, especially with nonzero
trim sideslip. Use the full system when assessing coupling. This example
supports level flight only; sustained maneuvers need trajectory analysis.

## Visualization conventions

The optional `f16_replay` accepts absolute Nx12 states in plant units. Linear
perturbations must first be added to the correct trim states. Rendering is
decimated to about 30 frames/s and runs after numerical integration. The mesh
is oriented from native nose-minus-X/dorsal-plus-Z to body forward/right/down
and scaled to the model's 30 ft span. Its bounding-box center is not a surveyed
center of gravity. Surfaces remain rigid, terrain is flat, and there is no
collision or ground-contact physics.

The supplied mesh's upstream license and attribution are retained in
`visualization/assets`. Live Simulink/Unreal visualization is not part of this
student package.
