# Validation record

Checked on **22 November 2026**, using MATLAB R2026a Update 4 and Simulink on
64-bit Windows. The nonlinear Simulink model and actuator library were
converted from the supplied 2003 MDL files to SLX files exported for R2023b.
The updated eight-beacon sequencer is also exported for R2023b. Execution in
R2023b itself has not been tested.

| Check | Result |
| --- | --- |
| `test_f16` | PASS: 14 trim cases, both fidelities, independent acceleration/kinematic checks, two-second level propagation, malformed-input guards and replay rendering. |
| `test_simulink` | PASS: both fidelities, initial state/unit checks, two-second agreement with the MATLAB integration within 1e-3, and a four-second elevator-doublet response. |
| `test_linearization` | PASS: selected-fidelity script checked separately with fidelity 0 and 1; matching trim/plant fidelity; numeric A/B/C/D outputs for full, longitudinal and lateral models; matrix dimensions, finite values, state/output names, LEF states and plots. Full models: 16/18 states; longitudinal: 7/9; lateral: 9/9. |
| `test_vor_beacons` | PASS: execution of the saved SLX without a route workspace; all eight beacon coordinates, inbound courses and aircraft-altitude references; original four output ports and appended altitude port; exact 7.5 km boundary; two 8-to-1 wraps; negative-range hold; documented initial target; full cycle with computed slant-range feedback and algebraic-loop errors enabled. |
| Before/after simulation | PASS: high-fidelity level flight at 500 ft/s, 10,000 ft for two seconds. Maximum difference was **0** for time, all 18 logged outputs, actuator outputs and LEF output. |
| MATLAB example | PASS: default example, 151 samples over five seconds, finite states and plots. |
| MATLAB replay | PASS: rendering with the supplied mesh; level-flight rendering visually inspected. |
| Working-folder restoration | PASS: trim and MATLAB integration called from outside `F16Sim` restored the caller's folder. |
| Standalone student folder | PASS: both default examples and replay from a separate copy with a fresh MATLAB path; no neighboring-folder dependencies, global-flag warnings or generated files in the package. |

The largest residual/tolerance ratio among the nominal maneuver checks was
approximately **0.003994**. These checks cover the listed conditions, not the
full flight envelope or long-term maneuver tracking.

The beacon checks verify the sequencer and its range feedback using a synthetic
aircraft-position input. They do not validate the complete aircraft controller
or establish nonlinear mission feasibility. The sequencer uses Moore semantics;
the original external range Memory was removed to avoid a false initial capture
from its zero initial value and stale ranges after target changes.

The C plant sources, compiled Windows binary, aerodynamic tables and replay
mesh were retained without numerical changes. The MATLAB trim/integration
functions only changed their folder lookup after being moved into `model`.
The Simulink example converts the historical degree-based output to the
plant's radian-based state convention before exposing `x` or replaying it.

The original library links were preserved. Exporting the old models emitted
warnings about parameterized/disabled links; the numerical checks above
passed after export. MATLAB may display an informational prior-version export
message when loading these SLX files.

The provided MEX was exercised rather than rebuilt. Rebuilding requires a
configured C compiler. Other operating systems require a matching build.

To repeat the regression checks:

```matlab
setup_f16
addpath('tests')
test_f16
test_simulink
test_vor_beacons    % Needs Stateflow; independent of the nonlinear plant.
test_linearization  % Also needs Simulink Control Design and Control System Toolbox.
```

The checks use temporary files/cache folders and do not leave result files in
the student package. Live Simulink/Unreal graphics are excluded.
