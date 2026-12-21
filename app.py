            st.error(f"Could not read or compare this flight log: {exc}")
    else:
        st.info("Upload an avionics CSV to begin. The expected format is flexible: choose the time and signal columns after upload.")

with tab_notes:
    st.subheader("Numerical verification")
    st.caption("A dt versus dt/2 comparison is a basic convergence diagnostic. It does not replace independent validation against experimental data.")
    if st.button("Run dt / dt÷2 convergence check", key="run_convergence"):
        try:
            with st.spinner("Running two integrations..."):
                st.session_state.convergence = lc.numerical_convergence(cfg)
        except Exception as exc:
            st.error(f"Convergence check failed: {exc}")
    if "convergence" in st.session_state:
        cv = st.session_state.convergence
        ca, cb, cc, cd = st.columns(4)
        ca.metric("Touchdown time delta", f"{cv['time_delta_s']*1e3:.3f} ms")
        cb.metric("Vertical speed delta", f"{cv['vertical_speed_delta_mps']:.4f} m/s")
        cc.metric("Lateral speed delta", f"{cv['lateral_speed_delta_mps']:.4f} m/s")
        cd.metric("Tilt delta", f"{cv['tilt_delta_deg']:.3f} deg")
        st.write("Same landed classification:", cv["same_landed_state"], "| Same soft-landing classification:", cv["same_soft_landing"])
    st.subheader("Model configuration checks")
    config_errors = lc.validate_config(cfg)
    if config_errors:
        for msg in config_errors:
            st.error(msg)
    else:
        st.success("Configuration passes structural validation.")
    st.markdown(f"""
**Frames.** Body origin at the CoM; model axes x = Fusion X, y = -Fusion Z, z = Fusion Y (thrust axis, up).
Mission altitude is the *level-reference altitude* (CoM height minus {lc.H_LEVEL:.3f} m), matching the standing-level sensor zero. The separate lowest-foot clearance is calculated from the 8 CAD ball positions and is zero at first contact; a tilted vehicle can therefore touch down while the level-reference altitude is still positive.

**Equations integrated** (RK4):  m a = R F_body + m g;  I w_dot + w x (I w) = r x F_body;  q_dot = 1/2 q (x) [0, w].
F_body = F (tan dx, tan dy, 1)/norm;  r = (pivot offset, 0, effective arm).  Gimbal and thrust are rate-limited first-order actuators.

**Thrust.** Direct mode uses your maximum thrust.  Physics mode uses choked flow through the needle-throttled throat,
isentropic expansion to the fixed exit area, and a Summerfield separation limit; Cd scales mass flow only.

**Guidance.** Descent-speed profile v_ref = sqrt(v_td^2 + 2 a_prof h) with feed-forward plus speed feedback and a short look-ahead
for thrust lag.  Height used is the tilt-corrected clearance of the lowest foot.  **Attitude:** PD (default) or sliding-mode on the tilt error, with the gimbal command low-passed and refreshed at the servo rate,
plus a lateral-velocity loop and a feed-forward that tilts the body so the thrust vector stays vertical.

**Disturbance frames.** Force and torque disturbance azimuths are specified in the inertial horizontal plane; external torque is transformed into body coordinates before rigid-body rotational dynamics. Rate kicks are transformed into body-rate coordinates at application.

**Known limits.** One-body model: the swinging nozzle mass is lumped into the effective TVC arm (tunable). The default inertia scaling assumes added mass has the same normalized distribution as the CAD assembly; this is not guaranteed for the unplaced mass budget. A custom measured inertia tensor can be entered instead. No aerodynamic drag, compressible feed-line pressure-drop model, hose force, estimator dynamics, structural flexibility, propellant slosh, contact dynamics or post-contact behaviour are modelled. The optional sensor model adds simplified white measurement noise and run-constant gyro bias; it is not a full IMU/estimator model. The 40 ms default thrust lag is a placeholder; the project conversation records later thrust-response plots rising over roughly 0.2–0.5 s, so this must be reconciled against raw thrust-stand logs before physical predictions are trusted. Cd, nozzle, servo derating and sensor tolerances are interim placeholders. Monte Carlo distributions are illustra

**Verification status.** The free-fall check (0.6386 s and 6.264 m/s from a 2 m drop) is an analytical sanity check. The dt/2 comparison is a numerical sensitivity diagnostic. Neither constitutes experimental validation. The pressure-fit mode is based on data reported over 1–3 bar gauge; predictions at 6–8 bar are extrapolations, not measured performance. The servo-angle thrust curve is only as reliable as the source plot and its test configuration. Experimental thrust, IMU, actuator and touchdown data are still required for digital-twin validation.
""")
