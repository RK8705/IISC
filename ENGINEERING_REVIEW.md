# Cold-gas TVC hopper — engineering review of the project history

## Scope and source

This review uses the 122-page project-building conversation exported as `iisc_inter.pdf`, together with the current `app.py` and `lander_core.py`. Page references below refer to the PDF's printed page numbers.

## 1. Decisions recovered from the conversation

| Topic | Latest decision recorded | Confidence / qualification |
|---|---|---|
| Vehicle mass | 1.5 kg maximum design budget | CAD assembly reported as 0.927 kg; remaining mass was not yet allocated (pp. 84–89). |
| Body frame | CoM at origin; right-handed mapping x = Fusion X, y = −Fusion Z, z = Fusion Y | Axis handedness correction is explicitly documented (p. 84). |
| CAD inertia | Hopper v9 tensor: Ixx 0.011488, Iyy 0.011750, Izz 0.007400, Ixz 0.000209 kg·m² at 0.9269 kg | Values are CAD-reported; scaling to 1.5 kg is an assumption, not a fresh CAD extraction (pp. 84, 87–89). |
| Release / ignition | 4 m / 2 m above the standing-level foot reference | Both are tunable; true free release, no guide (pp. 21–23, 88–90). |
| Free-fall baseline | 0.6386 s and 6.264 m/s at ignition from a 2 m drop | Analytical kinematic check (pp. 21, 92). |
| Propellant gas | Compressed dry air; use R ≈ 287 J/(kg·K) | The earlier nitrogen assumption was explicitly corrected (pp. 37–39). |
| Nozzle | Redesign target 40 N; old datasheet 30 N nozzle is interim/obsolete | 40 N is a target, not a thrust-stand-confirmed output (pp. 89–91, 105). |
| Gimbal | ±15° per axis; physical pivot approximately (−0.49, 0, +13.74) mm from CoM | From the reported Hopper v9 geometry (pp. 85–89). |
| Effective TVC arm | Approximately 6.5 mm at 1.5 kg in the one-body approximation | First-order correction for moving nozzle mass; not a directly measured mechanical arm (pp. 86–89). |
| Servo | MG996R at 5 V; about 0.16 s / 60° no-load, approximately 375°/s | Loaded speed and linkage ratio remain uncertain (pp. 87–89). |
| Controller | PD default, SMC selectable | PD performed comparably with less chatter; realistic 50 Hz servo refresh and a 15 Hz command filter were selected (pp. 98–100). |
| Sensor suite | Not finalized | Do not describe VL53L0X, IMU, encoder or other sensors as confirmed hardware (pp. 50–51, 89–90). |
| Flight data | CSV/log overlay and reviewed parameter fitting were desired; automatic application was explicitly rejected | The calibration workflow was paused pending signal definitions, units and log format (pp. 102, 111). |

## 2. Quantitative checks and implications

### Free fall and thrust floor

For release from rest through a 2 m free-fall interval:

- Ignition speed: `sqrt(2 g Δh) ≈ 6.264 m/s`.
- Free-fall time: `sqrt(2 Δh / g) ≈ 0.6386 s`.
- Ideal constant-net-deceleration thrust floor for a 1.5 kg vehicle over 2 m: `F ≈ 2 m g ≈ 29.43 N`.

This is a kinematic lower bound, not a practical sizing target. It omits actuator onset delay, attitude recovery, thrust-vector losses, feed-line losses and uncertainty. The later discussion also gives a default-guidance minimum closer to 34.2 N for the chosen run setup (p. 120), which should not be conflated with the ideal 29.43 N bound.

### Pressure-derived thrust data

The conversation records a plot-derived fit `F ≈ 5.41 P − 2.47`, with P in bar gauge, measured only over 1–3 bar (p. 120). Therefore 6–8 bar values are extrapolations. The fit uncertainty band was estimated from the plot shading, not calculated from raw repeated measurements. Treat the pressure-fit mode as exploratory until the raw pressure/thrust/time series and test setup are available.

### Thrust-response discrepancy

The existing nominal simulation uses a 40 ms first-order thrust lag. Later project discussion describes measured thrust traces rising over approximately 0.2–0.5 s, and one test response beginning about 0.3 s late (pp. 120–121). These are not directly equivalent quantities: a rise-time observation does not uniquely identify a first-order time constant, and a late start may be pure dead time, pressure buildup, valve motion or a combination. Do not replace the 40 ms parameter with an arbitrary 0.2–0.5 s constant. Obtain raw thrust logs and identify dead time and response shape separately.

### Moving nozzle mass and effective arm

The conversation reports a 0.167 kg moving nozzle assembly, approximately 18% of the 0.927 kg CAD mass. A quasi-static estimate reduces the naive 13.74 mm pivot-to-CoM arm to roughly 2.1 mm at 0.927 kg and about 6.5 mm at 1.5 kg after the assumed added body mass (p. 86). This is a major control-authority uncertainty. The one-body effective-arm model is a practical interim approximation; a two-body gimbal/nozzle model should follow once the redesigned nozzle's mass, CoM and inertia are frozen.

## 3. Discrepancies the software must make visible

1. **Mass and inertia:** CAD assembly mass is 0.927 kg while the run default is the 1.5 kg maximum budget. Scaling the CAD tensor linearly assumes added mass has the same normalized distribution. The upgrade retains this default for reproducibility but permits a custom measured tensor.
2. **Altitude and touchdown:** mission altitude is the standing-level reference (CoM height minus 0.211 m). Actual first contact is calculated from the eight CAD ball positions. At a tilted touchdown, the level-reference altitude can be positive while the lowest-foot clearance is zero.
3. **Nozzle and feed line:** a 40 N nozzle target does not prove that the full tether, regulator, valve and fittings can supply the required mass flow. The current feed-flow limit is only a simplified cap, not a compressible line-loss solution.
4. **Actuator response:** the 40 ms default is retained to reproduce the original baseline, but later test discussion suggests a slower response. It is now flagged in the dashboard when used.
5. **Sensor model:** optional white-noise and bias perturbations are not a full sensor/estimator simulation. Sensor hardware and coordinate mapping remain unresolved.
6. **Controller update:** PD is the default, SMC remains available. Controller calculation rate and servo command refresh are separate; the nominal servo refresh is 50 Hz.
7. **Validation:** closed-form free-fall agreement and time-step convergence are verification checks. They do not validate the physical hopper.

## 4. Upgrade implemented in this package

- Preserved the existing one-body 6-DOF architecture and original nominal default.
- Added custom CoM inertia tensor entry and positive-definite validation.
- Reported both level-reference altitude and lowest-foot clearance, and based the checkpoint stopping-force estimate on actual lowest-foot clearance.
- Expanded Monte Carlo perturbations to include 3-D tumble-axis direction, axial spin, effective TVC arm, thrust lag, latency, servo derating and discharge coefficient in nozzle-physics mode.
- Added non-exclusive failure-mode counts and a diagnostic 95% Gaussian landing covariance ellipse.
- Added a flight-log CSV overlay with channel mapping, unit conversion, RMSE and mean error. It is intentionally overlay-only and does not silently fit or alter model parameters.
- Added warnings for the unmodelled feed-line pressure drop and the mismatch between the nominal thrust lag and later reported response traces.
- Removed the obsolete VL53L0X range warning from the release-height input.

## 5. Highest-priority measurements still required

1. Complete flight mass and CoM inertia tensor from the assembled test article, not a mass-scaled partial CAD assembly.
2. Static thrust-stand logs with synchronized supply pressure, chamber pressure if available, thrust, valve command, needle command/position and timestamps.
3. Actual hose inner diameter, length, fittings, regulator/valve flow coefficients and the pressure measurement location.
4. Final nozzle throat/exit geometry, needle geometry, discharge coefficient and final moving assembly mass properties.
5. Gimbal linkage ratio, loaded servo slew rate, deadband, backlash and encoder measurements if available.
6. Avionics log schema: timebase, sample rates, sensor axes/signs, mounting orientation, sensor lever arms, filtering and units.
7. Repeated free-release tests to estimate the full 3-axis initial angular-rate distribution.
8. Measured touchdown location, velocity and attitude for independent validation.

## 6. Recommended validation sequence

1. Verify nozzle static thrust and response independently of the flight controller.
2. Verify mass, CoM and inertia on the complete vehicle.
3. Verify gimbal angle, rate, lag and effective torque authority on a restrained test stand.
4. Verify sensor axis mapping, latency and estimator outputs using synchronized logs.
5. Run free-fall/drop tests to characterize initial tumble.
6. Compare simulation against measured data without fitting parameters first.
7. Fit only identifiable parameters across multiple tests; show uncertainty and require explicit approval before updating defaults.
8. Validate predictions on a separate test set not used for calibration.

**Engineering status:** the software is a useful model-development and test-analysis platform. Until the measurements above are available and independent validation is completed, its landing outcomes remain conditional simulation results, not a validated prediction of hardware performance.
