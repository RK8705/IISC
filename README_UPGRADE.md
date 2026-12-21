# Cold-gas TVC hopper — engineering upgrade

## Run

```bash
python -m pip install -r requirements.txt
streamlit run app.py
```

Keep `app.py`, `lander_core.py`, `requirements.txt`, `README_UPGRADE.md`, `ENGINEERING_REVIEW.md`, and `tests/` in the same project folder.

On Windows, the equivalent commands are `py -m pip install -r requirements.txt`, `py -m unittest discover -s tests -v`, and `py -m streamlit run app.py`.

## Preserved functionality

- Full 6-DOF one-body rigid-body model with quaternion attitude propagation.
- Free-fall phase, powered landing burn, first-foot-contact event, and CAD-derived foot geometry.
- RK4 integration, PD default controller, selectable SMC controller, gimbal servo refresh/filter, thrust lag and valve dead time.
- Direct thrust, choked-flow nozzle, measured servo-angle thrust curve, and pressure-fit thrust modes.
- Trajectory animation, time histories, checkpoints, run comparison, parameter sweeps, disturbance cases, and JSON/CSV exports.

## Engineering additions and corrections

- Configuration validation checks physical ranges, integration step versus controller/servo rates, and positive-definite inertia tensors.
- Optional custom symmetric CoM inertia tensor input. The default CAD inertia scaling is retained but explicitly identified as an assumption about the location of added mass.
- Separate reporting of level-reference altitude and true lowest-foot clearance. Tilted first contact can occur while level-reference altitude remains positive.
- World-frame disturbance force/torque convention; external torque is transformed into body coordinates before rigid-body dynamics.
- Quaternion normalization at interpolated touchdown.
- Optional simplified sensor noise model (white gyro/attitude/velocity noise and run-constant gyro bias), disabled by default.
- Reproducible Monte Carlo analysis with randomized 3-D tumble-axis azimuth, mass, thrust, servo derating, effective TVC arm, thrust time constant, latency, axial spin and (in physics mode) discharge coefficient. Includes Wilson interval, failure-mode counts and a diagnostic 95% Gaussian landing covariance ellipse.
- `dt` versus `dt/2` numerical convergence diagnostic.
- Avionics CSV overlay with selectable time/channel columns, unit conversion, measured-versus-simulated plots, RMSE and mean error. This is an overlay only; it does not silently calibrate or modify parameters.
- JSON export of the exact run configuration and CSV export of time histories, comparison results and Monte Carlo trials.
- Removed the obsolete VL53L0X range warning from the release-height control.

## Verification

```bash
python -m unittest discover -s tests -v
python lander_core.py
```

The test suite checks baseline regression, configuration rejection, custom inertia validation/use, touchdown clearance, seeded sensor repeatability, disturbance execution, Monte Carlo repeatability and time-step convergence.

## Project-history assumptions that must remain visible

- The 1.5 kg mass is a maximum budget; the Hopper v9 CAD assembly was reported as about 0.927 kg. Scaling CAD inertia linearly to 1.5 kg assumes added mass has the same normalized distribution. Use measured whole-vehicle mass properties when available.
- The interim one-body model uses an effective TVC arm of about 6.54 mm to approximate moving nozzle mass effects. The physical pivot offset is not itself the effective torque arm. Revisit after the nozzle redesign is frozen.
- The 40 N nozzle value is a design target, not a substitute for a thrust-stand measurement. The pressure-fit mode is based on a reported fit over 1–3 bar gauge; predictions at 6–8 bar are extrapolations. The servo-angle curve is also based on a plot-derived table and should be replaced with raw test data.
- The 40 ms default thrust time constant preserves the earlier nominal simulation baseline. Later project discussion described measured thrust responses rising over roughly 0.2–0.5 s. Until raw logs identify dead time and response shape, the 40 ms baseline is not a hardware-calibrated actuator model.
- The feed-line limit is currently a simplified mass-flow cap, not a compressible pressure-drop calculation. Actual hose ID, length, fittings, regulator/valve flow coefficients and nozzle-inlet stagnation pressure are still required.
- The MG996R 5 V no-load speed is approximately 375 deg/s from the reported 0.16 s / 60 deg figure; loaded speed and linkage ratio remain uncertain.
- The sensor suite was not finalized in the project history. The optional noise model is not a complete IMU, altimeter, estimator, sampling, filtering or timestamp model.
- The default Monte Carlo distributions are illustrative, not measured tolerances. The Wilson interval describes sampling uncertainty conditional on those assumed distributions; it is not a hardware reliability claim.

## Engineering limitations

The model remains a one-body rigid vehicle with simplified actuator/nozzle dynamics. It does not yet include aerodynamic drag, distributed hose/tether dynamics, compressible feed-line pressure loss, a two-body moving-nozzle model, structural flexibility, propellant dynamics, contact dynamics or post-touchdown behaviour. Numerical convergence is not experimental validation. The CSV overlay does not fit parameters automatically; calibration should follow only after sensor axes, units, timestamps, lever arms and parameter identifiability are established.
