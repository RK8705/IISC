"""
Cold-gas TVC hopper -- descent simulation GUI
Run with:   streamlit run app.py
"""
from __future__ import annotations

import json
import numpy as np
import pandas as pd
import plotly.graph_objects as go
import streamlit as st
from plotly.subplots import make_subplots

import lander_core as lc
from lander_core import Config, simulate, run_summary_row

st.set_page_config(page_title="Cold-gas hopper | descent sim", layout="wide")

_VER = tuple(int(x) for x in st.__version__.split(".")[:2])
STRETCH = {"width": "stretch"} if _VER >= (1, 50) else {"use_container_width": True}

D = Config()  # defaults

# ======================================================================= sidebar form
st.sidebar.title("Parameters")
st.sidebar.caption("Change values, then press **Run simulation**. "
                   "Tags: [CAD] from Hopper v9, [USER] you gave it, [PLACE] placeholder.")
if st.sidebar.button("Reset all parameters to defaults"):
    for k in [k for k in st.session_state if k.startswith("p_")]:
        del st.session_state[k]
    st.rerun()

with st.sidebar.form("params"):
    run_label = st.text_input("Run label (for the comparison table)", value="", key="p_label")

    with st.expander("Mission", expanded=True):
        mass = st.number_input("Mass (kg)  [USER max budget]", 0.5, 3.0, D.mass, 0.05, key="p_mass")
        release_h = st.number_input("Release height, feet reference above ground (m)", 0.5, 12.0, D.release_h, 0.1, key="p_rel",
                                    help="Mission altitude is referenced to the level-standing foot geometry. The actual first foot contact is calculated separately from the CAD geometry.")
        ignition_h = st.number_input("Ignition height, feet above ground (m)", 0.2, 11.0, D.ignition_h, 0.1, key="p_ign")
        tumble = st.number_input("Release tumble rate (deg/s)  [PLACE]", 0.0, 120.0, D.tumble_dps, 1.0, key="p_tum",
                                 help="Unmeasured. Sweep it - it is the biggest unknown in the free-fall phase.")
        tumble_az = st.number_input("Tumble axis direction (deg, 0 = about body x)", 0.0, 360.0, D.tumble_az_deg, 5.0, key="p_taz")
        spin = st.number_input("Spin about thrust axis (deg/s)", 0.0, 120.0, D.spin_dps, 1.0, key="p_spin")
        init_tilt = st.number_input("Initial tilt (deg)", 0.0, 30.0, D.init_tilt_deg, 0.5, key="p_itilt")

    with st.expander("Thrust", expanded=True):
        mode_ui = st.selectbox("Thrust mode", ["direct", "physics", "curve", "pressure fit"], index=0, key="p_mode",
                               help="direct: you set the maximum thrust.  physics: nozzle equations.  "
                                    "curve: your measured servo-angle vs thrust table.  "
                                    "pressure fit: maximum thrust from your measured fit F = 5.41 P - 2.47 (P in bar gauge).")
        f_max = st.number_input("Max thrust, direct mode (N)  [USER redesign target]", 5.0, 120.0, D.f_max_direct, 1.0, key="p_fmax")
        sup_p = st.number_input("Supply pressure, gauge (bar)  [pressure fit]", 0.5, 12.0, 7.0, 0.5, key="p_supp",
                                help="Measured 1 to 3 bar only. Above 3 bar the fit is an extrapolation.")
        sup_band = st.selectbox("Fit band  [pressure fit]", ["nominal", "lower 95% (approx.)", "upper 95% (approx.)"], key="p_band",
                                help="Band half-width read off the plot: about 0.75 N up to 3 bar, then growing about 0.64 N per bar.")
        st.caption("Measured servo angle vs thrust table  [curve mode]")
        curve_df = st.data_editor(pd.DataFrame({"servo angle (deg)": list(D.curve_angles_deg), "thrust (N)": list(D.curve_forces_n)}),
                                  num_rows="dynamic", key="p_curve_df", hide_index=True, **STRETCH)
        curve_ext = st.number_input("Extrapolate beyond the last angle by (deg)  [curve]", 0.0, 60.0, 0.0, 1.0, key="p_cext",
                                    help="0 = clamp at the last measured point (30 deg, 21.3 N).")
        feed_on = st.checkbox("Limit thrust by feed-line mass flow", value=D.feed_limit_on, key="p_feed_on",
                              help="At 40 N the nozzle needs 0.079 kg/s (about 3,900 L/min of free air).")
        feed_lim = st.number_input("Feed-line limit (kg/s)  [PLACE]", 0.005, 0.3, D.feed_limit_kgs, 0.005, format="%.3f", key="p_feed")

    with st.expander("Nozzle (physics mode, redesign pending)"):
        p0_bar = st.number_input("Chamber pressure (bar abs)  [USER 6 bar gauge]", 2.0, 15.0, D.p0_pa / 1e5, 0.05, key="p_p0")
        cd = st.number_input("Discharge coefficient Cd  [PLACE]", 0.5, 1.0, D.cd, 0.01, key="p_cd")
        throat = st.number_input("Throat diameter (mm)  [PLACE]", 3.0, 15.0, D.throat_d_mm, 0.05, key="p_thr")
        exit_d = st.number_input("Exit diameter (mm)  [PLACE]", 4.0, 20.0, D.exit_d_mm, 0.05, key="p_exd")
        n_ang = st.number_input("Needle half-angle (deg)", 2.0, 30.0, D.needle_half_angle_deg, 0.5, key="p_nang")
        stroke = st.number_input("Needle stroke (mm)  [USER]", 5.0, 40.0, D.needle_stroke_mm, 1.0, key="p_strk")

    with st.expander("Actuators (MG996R @ 5 V)"):
        g_max = st.number_input("Gimbal limit (deg per axis)  [USER]", 5.0, 30.0, D.gimbal_max_deg, 0.5, key="p_gmax")
        sv_nl = st.number_input("Servo no-load speed (deg/s)  [USER 0.16 s/60 deg]", 100.0, 900.0, D.servo_noload_dps, 5.0, key="p_svnl")
        sv_dr = st.number_input("Loaded / no-load speed ratio  [PLACE]", 0.2, 1.0, D.servo_derate, 0.05, key="p_svdr")
        link = st.number_input("Linkage ratio (nozzle deg per servo deg)  [PLACE]", 0.2, 3.0, D.linkage_ratio, 0.05, key="p_link")
        g_tau = st.number_input("Gimbal position lag (s)  [PLACE]", 0.002, 0.2, D.gimbal_tau, 0.002, format="%.3f", key="p_gtau")
        t_tau = st.number_input("Thrust (valve/needle) lag (s)  [PLACE]", 0.002, 0.3, D.thrust_tau, 0.002, format="%.3f", key="p_ttau")
        t_dead = st.number_input("Valve dead time (s)  [PLACE]", 0.0, 1.0, D.thrust_dead_s, 0.01, key="p_dead",
                                 help="Delay between the thrust command and any thrust. Measure it from the thrust-stand logs.")
        n_slew = st.number_input("Needle speed limit (mm/s), physics mode  [PLACE]", 20.0, 2000.0, D.needle_slew_mm_s, 10.0, key="p_nslew")

    with st.expander("Vehicle geometry (one-body model)"):
        arm_mm = st.number_input("Effective TVC arm (mm)  [CAD, approx]", 1.0, 20.0, D.tvc_arm_m * 1e3, 0.1, key="p_arm",
                                 help="Pivot-to-CoM is 13.74 mm. Swinging nozzle mass shifts the CoM and cuts the effective "
                                      "arm to about 6.5 mm at 1.5 kg (first-order estimate).")
        off_mm = st.number_input("Pivot lateral offset (mm)  [CAD]", -2.0, 2.0, D.pivot_x_off_m * 1e3, 0.01, key="p_off")
        scale_I = st.checkbox("Scale CAD inertia with mass", value=D.scale_inertia_with_mass, key="p_scaleI",
                              help="Approximation: assumes added mass has the same normalized distribution as the CAD assembly. Replace with measured whole-vehicle inertia when available.")
        custom_I = st.checkbox("Use a measured/custom CoM inertia tensor", value=D.use_custom_inertia, key="p_customI")
        if custom_I:
            st.caption("Enter the symmetric tensor in kg·m², in the right-handed model axes (x = Fusion X, y = −Fusion Z, z = Fusion Y).")
            ic1, ic2, ic3 = st.columns(3)
            Ixx = ic1.number_input("Ixx", min_value=-1.0, max_value=1.0, value=D.inertia_xx, format="%.6f", key="p_Ixx")
            Iyy = ic2.number_input("Iyy", min_value=-1.0, max_value=1.0, value=D.inertia_yy, format="%.6f", key="p_Iyy")
            Izz = ic3.number_input("Izz", min_value=-1.0, max_value=1.0, value=D.inertia_zz, format="%.6f", key="p_Izz")
            Ixy = ic1.number_input("Ixy", min_value=-1.0, max_value=1.0, value=D.inertia_xy, format="%.6f", key="p_Ixy")
            Ixz = ic2.number_input("Ixz", min_value=-1.0, max_value=1.0, value=D.inertia_xz, format="%.6f", key="p_Ixz")
            Iyz = ic3.number_input("Iyz", min_value=-1.0, max_value=1.0, value=D.inertia_yz, format="%.6f", key="p_Iyz")
        else:
            Ixx, Iyy, Izz, Ixy, Ixz, Iyz = (D.inertia_xx, D.inertia_yy, D.inertia_zz,
                                             D.inertia_xy, D.inertia_xz, D.inertia_yz)

    with st.expander("Controller"):
        ctrl = st.selectbox("Attitude controller", ["PD", "SMC"], key="p_ctrl")
        lam = st.number_input("SMC surface slope lambda (1/s)", 0.5, 40.0, D.smc_lambda, 0.5, key="p_lam")
        Ksw = st.number_input("SMC switching gain K (rad/s^2)", 0.5, 40.0, D.smc_K, 0.5, key="p_K")
        phi = st.number_input("SMC boundary layer (rad/s)", 0.02, 3.0, D.smc_phi, 0.02, key="p_phi")
        kp = st.number_input("PD Kp (rad/s^2 per rad)", 1.0, 200.0, D.pd_kp, 1.0, key="p_kp")
        kd = st.number_input("PD Kd (rad/s^2 per rad/s)", 0.5, 50.0, D.pd_kd, 0.5, key="p_kd")
        kv = st.number_input("Descent-speed tracking gain (1/s)", 0.5, 60.0, D.k_v, 0.5, key="p_kv")
        lead = st.number_input("Guidance look-ahead (s)", 0.0, 0.2, D.lead_s, 0.005, format="%.3f", key="p_lead")
        v_td = st.number_input("Target touchdown speed (m/s)", 0.0, 0.5, D.v_td, 0.01, key="p_vtd")
        a_prof = st.number_input("Planned braking decel (m/s^2, 0 = auto)", 0.0, 60.0, D.a_prof, 0.5, key="p_aprof")
        dmargin = st.number_input("Braking margin factor (auto mode)", 1.0, 2.0, D.decel_margin, 0.05, key="p_dm")
        lat_gain = st.number_input("Lateral-velocity to tilt gain (rad per m/s)", 0.0, 4.0, D.lat_gain, 0.1, key="p_lat")
        tvff = st.checkbox("Tilt body to keep thrust vertical", value=D.thrust_vertical_ff, key="p_tvff")
        tilt_lim = st.number_input("Max commanded tilt (deg)", 1.0, 25.0, D.lat_tilt_max_deg, 0.5, key="p_tlim")
        c_rate = st.number_input("Control rate (Hz)", 20.0, 2000.0, D.ctrl_rate_hz, 10.0, key="p_crate")
        servo_hz = st.number_input("Servo command refresh (Hz)  [PLACE]", 10.0, 500.0, D.servo_cmd_hz, 5.0, key="p_servohz",
                                   help="Hobby servo PWM is usually about 50 Hz; the gimbal only sees a new command at this rate.")
        lpf = st.number_input("Gimbal command low-pass (Hz, 0 = off)  [PLACE]", 0.0, 200.0, D.gimbal_lpf_hz, 1.0, key="p_lpf",
                              help="Smooths the command so the servo does not buzz. 15 Hz removes most of the jitter at 50 Hz refresh.")
        latency = st.number_input("Sensing latency (ms)  [sensor not final]", 0.0, 200.0, D.latency_s * 1e3, 1.0, key="p_lat_ms")

    with st.expander("Sensor model (optional, placeholder tolerances)"):
        sensor_noise_on = st.checkbox("Enable IMU / velocity measurement noise", value=D.sensor_noise_on, key="p_sensor_on")
        gyro_noise = st.number_input("Gyroscope white noise (deg/s, 1-sigma)", 0.0, 10.0, D.gyro_noise_dps, 0.05, key="p_gyro_noise")
        gyro_bias = st.number_input("Gyroscope run bias (deg/s, 1-sigma)", 0.0, 10.0, D.gyro_bias_dps, 0.05, key="p_gyro_bias")
        attitude_noise = st.number_input("Attitude measurement noise (deg, 1-sigma)", 0.0, 5.0, D.attitude_noise_deg, 0.05, key="p_att_noise")
        velocity_noise = st.number_input("Velocity measurement noise (m/s, 1-sigma)", 0.0, 1.0, D.velocity_noise_mps, 0.01, key="p_vel_noise")

    with st.expander("Disturbance and position hold"):
        dist_type = st.selectbox("Disturbance", ["none", "force pulse", "torque pulse", "rate kick"], key="p_dtype",
                                 help="Applied after ignition. force: N along the chosen direction. torque: N*m about the chosen axis. rate kick: deg/s added to the body rate.")
        dist_t = st.number_input("Time after ignition (s)", 0.0, 1.5, D.disturb_t_after_ign, 0.05, key="p_dt0")
        dist_mag = st.number_input("Magnitude (N, N*m or deg/s, by type)", 0.0, 200.0, D.disturb_mag, 0.5, key="p_dmag")
        dist_dur = st.number_input("Pulse duration (s)", 0.005, 0.5, D.disturb_dur, 0.005, format="%.3f", key="p_ddur")
        dist_az = st.number_input("Direction in the horizontal plane (deg, 0 = +x)", 0.0, 360.0, D.disturb_az_deg, 15.0, key="p_daz")
        pos_gain = st.number_input("Position-hold gain (rad of tilt per m)", 0.0, 3.0, D.pos_gain, 0.05, key="p_pgain",
                                   help="Tilts the thrust back toward x = y = 0. 0 = no position hold.")

    with st.expander("Checkpoints and pass/fail"):
        cp_text = st.text_input("Checkpoint heights above feet (m, comma separated)", "1.5, 1.0, 0.5, 0.1", key="p_cp")
        eps_v = st.number_input("Max touchdown vertical speed (m/s)", 0.01, 2.0, D.eps_v, 0.01, key="p_ev")
        eps_t = st.number_input("Max touchdown tilt (deg)", 1.0, 45.0, D.eps_tilt_deg, 0.5, key="p_et")
        eps_l = st.number_input("Max touchdown lateral speed (m/s)", 0.01, 2.0, D.eps_lat, 0.01, key="p_el")

    with st.expander("Numerics"):
        dt = st.selectbox("Time step (s)", [0.0005, 0.001, 0.00025], index=0, key="p_dt")
        t_max = st.number_input("Max sim time (s)", 2.0, 20.0, D.t_max, 1.0, key="p_tmax")

    submitted = st.form_submit_button("Run simulation", type="primary", **STRETCH)


def build_config() -> tuple[Config | None, str]:
    try:
        cps = tuple(sorted({float(x) for x in cp_text.replace(";", ",").split(",") if x.strip()}, reverse=True))
    except ValueError:
        return None, "Checkpoint list must be numbers separated by commas."
    if ignition_h >= release_h:
        return None, "Ignition height must be below the release height."
    mode, f_max_eff, fit_note = mode_ui, f_max, ""
    if mode_ui == "pressure fit":
        nominal = 5.41 * sup_p - 2.47
        hw = 0.75 if sup_p <= 3.0 else 0.75 + 0.64 * (sup_p - 3.0)
        f_max_eff = max(1.0, nominal + {"nominal": 0.0, "lower 95% (approx.)": -hw, "upper 95% (approx.)": hw}[sup_band])
        mode = "direct"
        fit_note = (f"Pressure fit: {sup_p:.1f} bar gauge gives {nominal:.1f} N nominal (band about +/-{hw:.1f} N), "
                    f"using {f_max_eff:.1f} N ({sup_band})" + ("; extrapolated beyond 3 bar" if sup_p > 3.0 else ""))
    ang = frc = None
    cdf = curve_df.dropna().sort_values(curve_df.columns[0])
    if mode_ui == "curve":
        if len(cdf) < 2 or cdf.iloc[:, 0].nunique() < 2:
            return None, "The servo-angle table needs at least two different angles."
    if len(cdf) >= 2:
        ang, frc = tuple(float(v) for v in cdf.iloc[:, 0]), tuple(float(v) for v in cdf.iloc[:, 1])
    cfg = Config(
        mass=mass, release_h=release_h, ignition_h=ignition_h, tumble_dps=tumble, tumble_az_deg=tumble_az,
        spin_dps=spin, init_tilt_deg=init_tilt, thrust_mode=mode, f_max_direct=f_max_eff, feed_limit_on=feed_on,
        feed_limit_kgs=feed_lim, p0_pa=p0_bar * 1e5, cd=cd, throat_d_mm=throat, exit_d_mm=exit_d,
        needle_half_angle_deg=n_ang, needle_stroke_mm=stroke, gimbal_max_deg=g_max, servo_noload_dps=sv_nl,
        servo_derate=sv_dr, linkage_ratio=link, gimbal_tau=g_tau, thrust_tau=t_tau, needle_slew_mm_s=n_slew,
        tvc_arm_m=arm_mm * 1e-3, pivot_x_off_m=off_mm * 1e-3, scale_inertia_with_mass=scale_I,
        use_custom_inertia=custom_I, inertia_xx=Ixx, inertia_yy=Iyy, inertia_zz=Izz,
        inertia_xy=Ixy, inertia_xz=Ixz, inertia_yz=Iyz, ctrl=ctrl,
        smc_lambda=lam, smc_K=Ksw, smc_phi=phi, pd_kp=kp, pd_kd=kd, k_v=kv, lead_s=lead, v_td=v_td,
        a_prof=a_prof, decel_margin=dmargin, lat_gain=lat_gain, thrust_vertical_ff=tvff, lat_tilt_max_deg=tilt_lim,
        ctrl_rate_hz=c_rate, servo_cmd_hz=servo_hz, gimbal_lpf_hz=lpf, latency_s=latency * 1e-3,
        sensor_noise_on=sensor_noise_on, gyro_noise_dps=gyro_noise, gyro_bias_dps=gyro_bias,
        attitude_noise_deg=attitude_noise, velocity_noise_mps=velocity_noise,
        eps_v=eps_v, eps_tilt_deg=eps_t, eps_lat=eps_l,
        checkpoints_m=cps, dt=float(dt), t_max=t_max, thrust_dead_s=t_dead, curve_extrap_deg=curve_ext,
        pos_gain=pos_gain, disturb_type=dist_type, disturb_t_after_ign=dist_t, disturb_mag=dist_mag,
        disturb_dur=dist_dur, disturb_az_deg=dist_az)
    if ang is not None:
        cfg.curve_angles_deg, cfg.curve_forces_n = ang, frc
    validation_errors = lc.validate_config(cfg)
    if validation_errors:
        return None, " ".join(validation_errors)
    st.session_state["fit_note"] = fit_note
    return cfg, ""


if "history" not in st.session_state:
    st.session_state.history = []
if "run_no" not in st.session_state:
    st.session_state.run_no = 0

if submitted or "res" not in st.session_state:
    cfg, err = build_config()
    if err:
        st.error(err)
    else:
        with st.spinner("Integrating..."):
            res = simulate(cfg)
        st.session_state.run_no += 1
        label = run_label.strip() or f"run {st.session_state.run_no}"
        res["label"] = label
        st.session_state.res = res
        st.session_state.history.append(run_summary_row(res, label))

res = st.session_state.get("res")
if res is None:
    st.stop()
cfg: Config = res["config"]
td, sm = res["touchdown"], res["summary"]
rows = res["rows"]

# ======================================================================= header + verdict
st.title("Cold-gas hopper: descent trajectory simulation")
st.caption(f"Run: **{res['label']}**  |  one-body 6-DOF, quaternion attitude, RK4 at {cfg.dt*1e3:.2f} ms  |  "
           f"{'sensor noise enabled' if cfg.sensor_noise_on else 'sensor noise disabled'}  |  placeholders are tagged in the sidebar")

if td["soft"]:
    st.success(f"SOFT LANDING at t = {td['t']:.3f} s")
elif td["landed"]:
    st.error(f"THRESHOLD EXCEEDED at touchdown (t = {td['t']:.3f} s)")
else:
    st.error("NO TOUCHDOWN within the time limit")

c1, c2, c3, c4, c5 = st.columns(5)
c1.metric("Vertical speed", f"{td['vz']:.2f} m/s", f"limit {cfg.eps_v:.2f}", delta_color="off")
c2.metric("Lateral speed", f"{td['vlat']:.2f} m/s", f"limit {cfg.eps_lat:.2f}", delta_color="off")
c3.metric("Tilt", f"{td['tilt']:.1f} deg", f"limit {cfg.eps_tilt_deg:.0f}", delta_color="off")
c4.metric("Free fall", f"{sm['free_fall_s']:.3f} s")
c5.metric("Peak thrust", f"{sm['peak_thrust']:.1f} N", f"available {sm['f_avail']:.1f}", delta_color="off")
chk = [("vertical speed", td["pass_v"]), ("tilt", td["pass_tilt"]), ("lateral speed", td["pass_lat"])]
st.caption("Pass/fail:  " + "   ".join(f"{'PASS' if ok else 'FAIL'} {n}" for n, ok in chk))

if sm["ignition"] is not None:
    ig = sm["ignition"]
    st.caption(f"At ignition ({cfg.ignition_h:.2f} m): speed {abs(ig['vz']):.2f} m/s, tilt {ig['tilt']:.1f} deg, "
               f"rate {ig['w']:.1f} deg/s, thrust needed to stop {ig['F_req']:.1f} N.")
if st.session_state.get("fit_note"):
    st.caption(st.session_state["fit_note"])
dm = sm.get("disturb")
if dm:
    st.subheader("Disturbance recovery (compared with the same run without the disturbance)")
    d1, d2, d3, d4 = st.columns(4)
    d1.metric("Peak tilt excursion", f"{dm['peak_tilt_dev']:.1f} deg")
    d2.metric("Peak lateral displacement", f"{dm['peak_pos_dev']:.2f} m")
    d3.metric("Tilt back to normal after", "not before touchdown" if dm["tilt_recovery_s"] is None else f"{dm['tilt_recovery_s']:.2f} s")
    d4.metric("Final position error from start (x, y = 0)", f"{dm['final_pos_err']:.3f} m", f"undisturbed {dm['base_final_pos_err']:.3f} m", delta_color="off")
    st.caption(f"{dm['type']} at t = {dm['t0']:.2f} s. Recovery means the tilt is within {dm['tol']:.1f} deg of the undisturbed run.")
elif cfg.disturb_type != "none":
    st.caption("The disturbance would arrive after touchdown or before ignition, so nothing was applied.")
warn = []
if sm["min_margin"] < 1.1:
    warn.append(f"Thrust margin is thin: available/needed dips to {sm['min_margin']:.2f}.")
if sm["gimbal_sat_frac"] > 0.1:
    warn.append(f"Gimbal sits at its limit for {sm['gimbal_sat_frac']*100:.0f}% of the burn: attitude authority is the bottleneck.")
for w in warn:
    st.warning(w)


# ======================================================================= plotting helpers
def series(key):
    return np.array([r[key] for r in rows], dtype=float)


def timeseries_figure():
    t = series("t")
    ph = np.array([r["phase"] for r in rows])
    t_ign = sm["free_fall_s"]
    has_act = cfg.thrust_mode in ("physics", "curve")
    n_rows = 5 + (1 if has_act else 0) + 1
    titles = ["Level-reference altitude and lowest-foot clearance (m)", "Speeds (m/s)", "Attitude (deg, deg/s)", "Thrust (N)", "Gimbal deflection (deg)"]
    if has_act:
        titles.append("Needle position (mm)" if cfg.thrust_mode == "physics" else "Throttle servo angle (deg)")
    titles.append("Lateral position, start = 0 (m)")
    fig = make_subplots(rows=n_rows, cols=1, shared_xaxes=True, vertical_spacing=0.035, subplot_titles=titles)
    fig.add_trace(go.Scatter(x=t, y=series("h"), name="level-reference altitude", line=dict(color="#1f77b4")), 1, 1)
    fig.add_trace(go.Scatter(x=t, y=series("clr"), name="lowest-foot clearance", line=dict(color="#ff7f0e", dash="dash")), 1, 1)
    fig.add_hline(y=cfg.ignition_h, line_dash="dot", line_color="gray", row=1, col=1)
    for cp in res["checkpoints"]:
        fig.add_trace(go.Scatter(x=[cp["t"]], y=[cp["checkpoint_m"]], mode="markers", marker=dict(size=9, color="#d62728"),
                                 name=f"{cp['checkpoint_m']:.2f} m", showlegend=False,
                                 hovertemplate=f"checkpoint {cp['checkpoint_m']:.2f} m<br>t=%{{x:.3f}} s<br>"
                                               f"v={cp['vz']:.2f} m/s<br>needs {cp['F_req']:.1f} N<extra></extra>"), 1, 1)
    fig.add_trace(go.Scatter(x=t, y=series("vz"), name="vertical", line=dict(color="#ff7f0e")), 2, 1)
    fig.add_trace(go.Scatter(x=t, y=series("vlat"), name="lateral", line=dict(color="#9467bd")), 2, 1)
    tilt = series("tilt")
    fig.add_trace(go.Scatter(x=t, y=tilt, name="tilt (deg)", line=dict(color="#2ca02c")), 3, 1)
    fig.add_trace(go.Scatter(x=t, y=series("w"), name="rate |w| (deg/s)", line=dict(color="#8c564b", dash="dot")), 3, 1)
    burn = ph == "BURN"
    fig.add_trace(go.Scatter(x=t, y=np.where(burn, series("F_cmd"), np.nan), name="commanded", line=dict(color="#17becf", dash="dot")), 4, 1)
    fig.add_trace(go.Scatter(x=t, y=np.where(burn, series("F_act"), np.nan), name="actual", line=dict(color="#d62728")), 4, 1)
    fig.add_trace(go.Scatter(x=t, y=np.where(burn, series("F_req"), np.nan), name="needed to stop", line=dict(color="#7f7f7f")), 4, 1)
    fig.add_hline(y=sm["f_avail"], line_dash="dash", line_color="#bcbd22", row=4, col=1)
    fig.add_trace(go.Scatter(x=t, y=series("dx"), name="gimbal x", line=dict(color="#e377c2")), 5, 1)
    fig.add_trace(go.Scatter(x=t, y=series("dy"), name="gimbal y", line=dict(color="#17becf")), 5, 1)
    for s_ in (cfg.gimbal_max_deg, -cfg.gimbal_max_deg):
        fig.add_hline(y=s_, line_dash="dash", line_color="gray", row=5, col=1)
    if has_act:
        key_ = "needle_mm" if cfg.thrust_mode == "physics" else "servo_deg"
        nd = [np.nan if r[key_] is None else r[key_] for r in rows]
        fig.add_trace(go.Scatter(x=t, y=np.where(burn, nd, np.nan), name="throttle actuator", line=dict(color="#1f77b4")), 6, 1)
    fig.add_trace(go.Scatter(x=t, y=series("x"), name="x position", line=dict(color="#d62728")), n_rows, 1)
    fig.add_trace(go.Scatter(x=t, y=series("y"), name="y position", line=dict(color="#2ca02c")), n_rows, 1)
    fig.add_hline(y=0, line_dash="dot", line_color="gray", row=n_rows, col=1)
    if sm.get("disturb"):
        fig.add_vline(x=sm["disturb"]["t0"], line_dash="dot", line_color="#d62728", row="all", col="all")
    if not np.isnan(t_ign):
        for r_ in range(1, n_rows + 1):
            fig.add_vrect(x0=t_ign, x1=td["t"], fillcolor="orange", opacity=0.07, line_width=0, row=r_, col=1)
    fig.update_xaxes(title_text="time (s)", row=n_rows, col=1)
    fig.update_layout(height=250 * n_rows, margin=dict(l=10, r=10, t=105, b=10), showlegend=True, legend=dict(orientation="h", x=0, y=1.045, xanchor="left", yanchor="bottom", font=dict(size=11)),
                      hovermode="x unified")
    return fig


def detailed_telemetry():
    """Display-only diagnostics from the existing recorded simulation states."""
    t = series('t')
    R = np.array([lc.quat_to_R(r['q']) for r in rows])
    angles = np.degrees(np.column_stack((np.arctan2(R[:,2,1], R[:,2,2]),
        np.arcsin(np.clip(-R[:,2,0], -1, 1)), np.unwrap(np.arctan2(R[:,1,0], R[:,0,0])))))
    wb = np.degrees(np.array([r['wb'] for r in rows]))
    dx, dy = series('dx'), series('dy')
    F = series('F_act'); cmd = series('F_cmd')
    u = np.column_stack((np.tan(np.radians(dx)), np.tan(np.radians(dy)), np.ones(len(t))))
    Fb = F[:,None]*u/np.linalg.norm(u,axis=1)[:,None]
    torque = np.cross(np.array([cfg.pivot_x_off_m,0,cfg.tvc_arm_m]), Fb)
    az = np.gradient(series('vz'), t) if len(t)>1 and np.all(np.diff(t)>0) else np.full(len(t),np.nan)
    burn = np.array([r['phase']=='BURN' for r in rows])
    data = {'time_s':t, 'altitude_m':series('h'), 'foot_clearance_m':series('h_feet'),
        'vertical_velocity_mps':series('vz'), 'lateral_speed_mps':series('vlat'), 'vertical_acceleration_est_mps2':az,
        'x_m':series('x'), 'y_m':series('y'), 'radial_displacement_m':np.hypot(series('x'),series('y')),
        'roll_deg':angles[:,0], 'pitch_deg':angles[:,1], 'yaw_deg':angles[:,2], 'tilt_deg':series('tilt'),
        'wx_deg_s':wb[:,0], 'wy_deg_s':wb[:,1], 'wz_deg_s':wb[:,2], 'angular_speed_deg_s':series('w'),
        'commanded_thrust_N':cmd,'actual_thrust_N':F,'required_thrust_N':np.where(burn,series('F_req'),np.nan),
        'thrust_error_N':cmd-F,'thrust_weight_ratio':F/(cfg.mass*lc.G), 'gimbal_x_deg':dx,'gimbal_y_deg':dy,
        'tvc_torque_x_Nm':torque[:,0],'tvc_torque_y_Nm':torque[:,1],'tvc_torque_z_Nm':torque[:,2],
        'gimbal_travel_used_pct':100*np.maximum(abs(dx),abs(dy))/cfg.gimbal_max_deg}
    if cfg.thrust_mode in ('physics','curve'):
        k='needle_mm' if cfg.thrust_mode=='physics' else 'servo_deg'
        data[k]=series(k)
    return data


def detailed_chart(data, title, unit, keys, limits=()):
    fig=go.Figure(); t=data['time_s']
    for k in keys:
        fig.add_trace(go.Scatter(x=t,y=data[k],name=k.replace('_',' '),mode='lines',showlegend=True))
    for value,label in limits:
        fig.add_hline(y=value,line_dash='dash',line_color='gray',annotation_text=label)
    if sm['ignition'] is not None:
        ti=sm['ignition']['t']; fig.add_vrect(x0=ti,x1=t[-1],fillcolor='orange',opacity=.07,line_width=0)
        fig.add_vline(x=ti,line_dash='dot',line_color='orange',annotation_text='Ignition')
    if td['landed']:
        fig.add_vline(x=td['t'],line_dash='dot',line_color='green',annotation_text='Touchdown',annotation_position='top left')
    fig.update_layout(title=title,height=340,xaxis_title='Time (s)',yaxis_title=unit,hovermode='x unified',margin=dict(l=45,r=20,t=65,b=65),showlegend=True,legend=dict(orientation='v', x=0.99, y=0.99, xanchor='right', yanchor='top', bgcolor='rgba(100,100,100,0.15)', bordercolor='rgba(128,128,128,0.5)', borderwidth=1, font=dict(size=11)))
    return fig


def render_detailed_telemetry():
    data=detailed_telemetry()
    groups={
      'Translation': [('Altitude and foot clearance','m',['altitude_m','foot_clearance_m'],[(cfg.ignition_h,'Ignition height')]),('Vertical velocity','m/s',['vertical_velocity_mps'],[]),('Lateral speed','m/s',['lateral_speed_mps'],[]),('Vertical acceleration (numerical estimate)','m/s²',['vertical_acceleration_est_mps2'],[]),('Lateral position','m',['x_m','y_m'],[]),('Radial displacement','m',['radial_displacement_m'],[])],
      'Attitude': [(a+' angle','deg',[k],[]) for a,k in [('Roll','roll_deg'),('Pitch','pitch_deg'),('Yaw (unwrapped)','yaw_deg')]]+[('Total tilt','deg',['tilt_deg'],[(cfg.eps_tilt_deg,'Touchdown limit')]),('Body angular velocity','deg/s',['wx_deg_s','wy_deg_s','wz_deg_s'],[]),('Total angular speed','deg/s',['angular_speed_deg_s'],[])],
      'Propulsion': [('Thrust response','N',['commanded_thrust_N','actual_thrust_N','required_thrust_N'],[(sm['f_avail'],'Available thrust')]),('Thrust tracking error','N',['thrust_error_N'],[]),('Thrust-to-weight ratio','ratio',['thrust_weight_ratio'],[(1,'Weight')])],
      'TVC and control': [('Gimbal X','deg',['gimbal_x_deg'],[(cfg.gimbal_max_deg,'Upper limit'),(-cfg.gimbal_max_deg,'Lower limit')]),('Gimbal Y','deg',['gimbal_y_deg'],[(cfg.gimbal_max_deg,'Upper limit'),(-cfg.gimbal_max_deg,'Lower limit')]),('Modelled TVC torque (body frame)','N·m',['tvc_torque_x_Nm','tvc_torque_y_Nm','tvc_torque_z_Nm'],[]),('Maximum axis travel used','%',['gimbal_travel_used_pct'],[(100,'Travel limit')])]}
    if 'needle_mm' in data: groups['Propulsion'].append(('Needle position','mm',['needle_mm'],[]))
    if 'servo_deg' in data: groups['Propulsion'].append(('Throttle servo angle','deg',['servo_deg'],[]))
    group=st.radio('Analysis category',list(groups),horizontal=True,key='detail_category')
    st.caption('Actual simulation samples. Acceleration is differentiated from vertical velocity; torque is reconstructed from the existing one-body thrust model and excludes external torque. Euler angles use ZYX convention. Gimbal angles are nozzle deflections, not servo shaft angles.')
    for i,(title,unit,keys,limits) in enumerate(groups[group]):
        fig=detailed_chart(data,title,unit,keys,limits)
        st.plotly_chart(fig,key=f'detail_{group}_{i}',config={'toImageButtonOptions':{'format':'png','filename':keys[0],'scale':2}},**STRETCH)
        stats=[]
        for k in keys:
            a=np.asarray(data[k]); valid=a[np.isfinite(a)]
            if len(valid): stats.append({'Series':k,'Minimum':float(valid.min()),'Maximum':float(valid.max()),'Final':float(a[-1])})
        st.dataframe(pd.DataFrame(stats),hide_index=True,**STRETCH)
    if group=='Translation':
        fig=go.Figure(go.Scatter(x=data['x_m'],y=data['y_m'],mode='lines',name='Trajectory',customdata=data['time_s'],hovertemplate='X=%{x:.4f} m<br>Y=%{y:.4f} m<br>t=%{customdata:.3f} s<extra></extra>'))
        fig.add_scatter(x=[data['x_m'][0],data['x_m'][-1]],y=[data['y_m'][0],data['y_m'][-1]],mode='markers+text',text=['Release','Touchdown' if td['landed'] else 'End'],textposition='top center',name='Endpoints')
        fig.update_layout(title='Horizontal trajectory (equal scale)',xaxis_title='X (m)',yaxis_title='Y (m)',height=420,showlegend=True,legend=dict(orientation='v', x=0.99, y=0.99, xanchor='right', yanchor='top', bgcolor='rgba(100,100,100,0.15)', bordercolor='rgba(128,128,128,0.5)', borderwidth=1, font=dict(size=11)),yaxis=dict(scaleanchor='x',scaleratio=1))
        st.plotly_chart(fig,key='detail_xy',**STRETCH)
    st.download_button('Download detailed telemetry (CSV)',pd.DataFrame(data).to_csv(index=False).encode(),file_name='detailed_telemetry.csv',mime='text/csv',key='detail_csv')


def animation_figure(plane: str, view: str):
    t = series("t"); z = series("z"); xs = series("x"); ys = series("y")
    h = series("h")
    if plane == "Auto":
        plane = "XZ" if np.abs(series("zb_x")).max() >= np.abs(series("zb_y")).max() else "YZ"
    pi = 0 if plane == "XZ" else 1
    lat = xs if pi == 0 else ys
    n = len(rows)
    step = max(1, int(round(0.01 / cfg.dt)))
    idx = list(range(0, n, step))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    if view.startswith("Landing"):
        idx = [i for i in idx if h[i] <= 1.0] or idx
        if idx[0] > 0:
            idx = [idx[0]] + idx
    q_all = np.array([r["q"] for r in rows])
    dxs = np.radians(series("dx")); dys = np.radians(series("dy")); Fa = series("F_act")

    def geom(i):
        Rm = lc.quat_to_R(q_all[i]); r = np.array([xs[i], ys[i], z[i]])
        top = r + Rm @ np.array([0, 0, lc.TOP_Z]); exitp = r + Rm @ np.array([0, 0, lc.NOZZLE_EXIT_Z])
        balls = (Rm @ lc.BALL_CENTERS.T).T + r
        u = np.array([np.tan(dxs[i]), np.tan(dys[i]), 1.0]); u /= np.linalg.norm(u)
        plume_end = exitp - (Rm @ u) * (Fa[i] / max(sm["f_avail"], 1.0)) * 0.30
        if plume_end[2] < 0.0 < exitp[2]:                      # do not draw the exhaust through the floor
            plume_end = exitp + (plume_end - exitp) * (exitp[2] / (exitp[2] - plume_end[2]))
        lx, lz = [], []
        for k, b in enumerate(balls):
            att = r + Rm @ np.array([0, 0, -0.02 if k < 4 else 0.02])
            lx += [att[pi], b[pi], None]; lz += [att[2], b[2], None]
        return dict(axis=([top[pi], exitp[pi]], [top[2], exitp[2]]),
                    low=(balls[:4, pi], balls[:4, 2]), up=(balls[4:, pi], balls[4:, 2]),
                    legs=(lx, lz), plume=([exitp[pi], plume_end[pi]], [exitp[2], plume_end[2]]),
                    com=([r[pi]], [r[2]]))

    g0 = geom(idx[0])
    span = max(0.6, 1.3 * np.abs(lat).max() + 0.35)
    zmax = (z[idx[0]] + 0.3) if not view.startswith("Landing") else (1.0 + lc.H_LEVEL + 0.2)
    ground = go.Scatter(x=[-span, span], y=[0, 0], mode="lines", line=dict(color="#555", width=3), showlegend=False, hoverinfo="skip")
    path = go.Scatter(x=lat[idx], y=z[idx], mode="lines", line=dict(color="#aaa", dash="dot", width=1), name="CoM path", hoverinfo="skip")
    traces = [
        ground, path,
        go.Scatter(x=g0["legs"][0], y=g0["legs"][1], mode="lines", line=dict(color="#888", width=2), name="frame", hoverinfo="skip"),
        go.Scatter(x=g0["axis"][0], y=g0["axis"][1], mode="lines", line=dict(color="#222", width=5), name="body axis", hoverinfo="skip"),
        go.Scatter(x=g0["up"][0], y=g0["up"][1], mode="markers", marker=dict(size=13, color="#bbb", line=dict(width=1, color="#666")), name="upper balls", hoverinfo="skip"),
        go.Scatter(x=g0["low"][0], y=g0["low"][1], mode="markers", marker=dict(size=13, color="#1f77b4", line=dict(width=1, color="#124")), name="feet", hoverinfo="skip"),
        go.Scatter(x=g0["plume"][0], y=g0["plume"][1], mode="lines", line=dict(color="#ff7f0e", width=7), name="exhaust", hoverinfo="skip"),
        go.Scatter(x=g0["com"][0], y=g0["com"][1], mode="markers", marker=dict(size=9, color="red", symbol="x"), name="CoM", hoverinfo="skip"),
    ]
    frames = []
    for i in idx:
        g = geom(i)
        title = (f"t = {t[i]:.3f} s | {rows[i]['phase']} | feet {h[i]:.2f} m | v = {series('vz')[i]:.2f} m/s | "
                 f"tilt {series('tilt')[i]:.1f} deg | thrust {Fa[i]:.1f} N | gimbal ({np.degrees(dxs[i]):.1f}, {np.degrees(dys[i]):.1f}) deg")
        frames.append(go.Frame(name=f"{i}", traces=[2, 3, 4, 5, 6, 7], layout=go.Layout(title_text=title), data=[
            go.Scatter(x=g["legs"][0], y=g["legs"][1]), go.Scatter(x=g["axis"][0], y=g["axis"][1]),
            go.Scatter(x=g["up"][0], y=g["up"][1]), go.Scatter(x=g["low"][0], y=g["low"][1]),
            go.Scatter(x=g["plume"][0], y=g["plume"][1]), go.Scatter(x=g["com"][0], y=g["com"][1])]))
    dur = 40          # ms per frame (each frame is 10 ms of simulated time, so 0.25x real time)
    fig = go.Figure(data=traces, frames=frames)
    fig.update_layout(
        title_text="press Play", height=720 if not view.startswith("Landing") else 640,
        xaxis=dict(range=[-span, span], title=f"{'x' if pi == 0 else 'y'} (m)", constrain="domain"),
        yaxis=dict(range=[-0.08, zmax], title="height (m)", scaleanchor="x", scaleratio=1),
        margin=dict(l=10, r=10, t=50, b=10), showlegend=False,
        updatemenus=[dict(type="buttons", showactive=False, x=0.0, y=-0.02, xanchor="left", yanchor="top", buttons=[
            dict(label="Play", method="animate", args=[None, dict(frame=dict(duration=dur, redraw=True), transition=dict(duration=0), fromcurrent=True)]),
            dict(label="Pause", method="animate", args=[[None], dict(frame=dict(duration=0, redraw=False), mode="immediate")])])],
        sliders=[dict(active=0, y=-0.02, x=0.18, len=0.8, currentvalue=dict(visible=False),
                      steps=[dict(method="animate", label="", args=[[f.name], dict(mode="immediate", frame=dict(duration=0, redraw=True), transition=dict(duration=0))]) for f in frames])])
    return fig


def animation_figure_3d(view: str, camera: str):
    t = series("t"); z = series("z"); xs = series("x"); ys = series("y"); h = series("h")
    n = len(rows)
    step = max(1, int(round(0.01 / cfg.dt)))
    idx = list(range(0, n, step))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    close = view.startswith("Landing")
    if close:
        idx = [i for i in idx if h[i] <= 1.0] or idx
    q_all = np.array([r["q"] for r in rows])
    dxs = np.radians(series("dx")); dys = np.radians(series("dy")); Fa = series("F_act")
    BC = lc.BALL_CENTERS

    def join(segs):
        X, Y, Z = [], [], []
        for a, b in segs:
            X += [a[0], b[0], None]; Y += [a[1], b[1], None]; Z += [a[2], b[2], None]
        return X, Y, Z

    def geom(i):
        Rm = lc.quat_to_R(q_all[i]); r = np.array([xs[i], ys[i], z[i]])
        top = r + Rm @ np.array([0, 0, lc.TOP_Z]); exitp = r + Rm @ np.array([0, 0, lc.NOZZLE_EXIT_Z])
        balls = (Rm @ BC.T).T + r
        u = np.array([np.tan(dxs[i]), np.tan(dys[i]), 1.0]); u /= np.linalg.norm(u)
        plume_end = exitp - (Rm @ u) * (Fa[i] / max(sm["f_avail"], 1.0)) * 0.30
        if plume_end[2] < 0.0 < exitp[2]:                      # do not draw the exhaust through the floor
            plume_end = exitp + (plume_end - exitp) * (exitp[2] / (exitp[2] - plume_end[2]))
        lo, up = [0, 1, 3, 2, 0], [4, 5, 7, 6, 4]
        cage = [(balls[a], balls[b]) for a, b in zip(lo[:-1], lo[1:])]
        cage += [(balls[a], balls[b]) for a, b in zip(up[:-1], up[1:])]
        cage += [(balls[k], balls[k + 4]) for k in range(4)]
        legs = [(r + Rm @ np.array([0, 0, -0.02 if k < 4 else 0.02]), balls[k]) for k in range(8)]
        return dict(cage=join(cage), legs=join(legs), axis=join([(top, exitp)]),
                    up=(balls[4:, 0], balls[4:, 1], balls[4:, 2]), low=(balls[:4, 0], balls[:4, 1], balls[:4, 2]),
                    plume=join([(exitp, plume_end)]), com=([r[0]], [r[1]], [r[2]]),
                    drop=join([(r, np.array([r[0], r[1], 0.0]))]))

    g0 = geom(idx[0])
    span = max(0.6, 1.3 * max(np.abs(xs).max(), np.abs(ys).max()) + 0.35)
    zmax = (1.0 + lc.H_LEVEL + 0.2) if close else (z[idx[0]] + 0.3)
    c = max(1.0, zmax / (2 * span))
    eyes = {"Isometric": dict(x=1.4 * c, y=-1.4 * c, z=0.7 * c), "Front": dict(x=0.0, y=-1.9 * c, z=0.25 * c),
            "Side": dict(x=1.9 * c, y=0.0, z=0.25 * c), "Top": dict(x=0.0, y=-0.02, z=2.4 * c)}
    gray = [[0, "#8d99a6"], [1, "#8d99a6"]]
    traces = [
        go.Surface(x=[-span, span], y=[-span, span], z=[[0, 0], [0, 0]], showscale=False, opacity=0.35, colorscale=gray, hoverinfo="skip"),
        go.Scatter3d(x=xs[idx], y=ys[idx], z=z[idx], mode="lines", line=dict(color="#999", dash="dot", width=3), hoverinfo="skip"),
        go.Scatter3d(x=g0["cage"][0], y=g0["cage"][1], z=g0["cage"][2], mode="lines", line=dict(color="#555", width=4), hoverinfo="skip"),
        go.Scatter3d(x=g0["legs"][0], y=g0["legs"][1], z=g0["legs"][2], mode="lines", line=dict(color="#888", width=3), hoverinfo="skip"),
        go.Scatter3d(x=g0["axis"][0], y=g0["axis"][1], z=g0["axis"][2], mode="lines", line=dict(color="#111", width=9), hoverinfo="skip"),
        go.Scatter3d(x=g0["up"][0], y=g0["up"][1], z=g0["up"][2], mode="markers", marker=dict(size=7, color="#bbb", line=dict(width=1, color="#666")), hoverinfo="skip"),
        go.Scatter3d(x=g0["low"][0], y=g0["low"][1], z=g0["low"][2], mode="markers", marker=dict(size=8, color="#1f77b4", line=dict(width=1, color="#124")), hoverinfo="skip"),
        go.Scatter3d(x=g0["plume"][0], y=g0["plume"][1], z=g0["plume"][2], mode="lines", line=dict(color="#ff7f0e", width=10), hoverinfo="skip"),
        go.Scatter3d(x=g0["com"][0], y=g0["com"][1], z=g0["com"][2], mode="markers", marker=dict(size=5, color="red", symbol="x"), hoverinfo="skip"),
        go.Scatter3d(x=g0["drop"][0], y=g0["drop"][1], z=g0["drop"][2], mode="lines", line=dict(color="#c44", dash="dot", width=3), hoverinfo="skip"),
    ]
    frames = []
    for i in idx:
        g = geom(i)
        title = (f"t = {t[i]:.3f} s | {rows[i]['phase']} | feet {h[i]:.2f} m | v = {series('vz')[i]:.2f} m/s | "
                 f"tilt {series('tilt')[i]:.1f} deg | thrust {Fa[i]:.1f} N | gimbal ({np.degrees(dxs[i]):.1f}, {np.degrees(dys[i]):.1f}) deg")
        frames.append(go.Frame(name=f"{i}", traces=[2, 3, 4, 5, 6, 7, 8, 9], layout=go.Layout(title_text=title), data=[
            go.Scatter3d(x=g[k][0], y=g[k][1], z=g[k][2]) for k in ("cage", "legs", "axis", "up", "low", "plume", "com", "drop")]))
    fig = go.Figure(data=traces, frames=frames)
    fig.update_layout(
        title_text="press Play, drag to orbit, scroll to zoom", height=760, margin=dict(l=0, r=0, t=50, b=0), showlegend=False,
        scene=dict(xaxis=dict(range=[-span, span], title="x (m)"), yaxis=dict(range=[-span, span], title="y (m)"),
                   zaxis=dict(range=[0, zmax], title="height (m)"), aspectmode="data", camera=dict(eye=eyes[camera])),
        updatemenus=[dict(type="buttons", showactive=False, x=0.0, y=0.02, xanchor="left", yanchor="bottom", buttons=[
            dict(label="Play", method="animate", args=[None, dict(frame=dict(duration=40, redraw=True), transition=dict(duration=0), fromcurrent=True)]),
            dict(label="Pause", method="animate", args=[[None], dict(frame=dict(duration=0, redraw=False), mode="immediate")])])],
        sliders=[dict(active=0, y=0.0, x=0.18, len=0.8, currentvalue=dict(visible=False),
                      steps=[dict(method="animate", label="", args=[[f.name], dict(mode="immediate", frame=dict(duration=0, redraw=True), transition=dict(duration=0))]) for f in frames])])
    return fig


def attitude_figure():
    """CoM-centred, inertial-axis view: true quaternion attitude, no exaggeration."""
    t = series('t'); tilt = series('tilt'); rate = series('w')
    step = max(1, int(round(0.01 / cfg.dt)))
    idx = sorted(set(range(0, len(rows), step)) | {len(rows)-1})
    def geometry(i):
        R = lc.quat_to_R(rows[i]['q'])
        b = (R @ lc.BALL_CENTERS.T).T
        def lines(pairs):
            return dict(x=[v for a,c in pairs for v in (a[0],c[0],None)], y=[v for a,c in pairs for v in (a[1],c[1],None)], z=[v for a,c in pairs for v in (a[2],c[2],None)])
        edges = [(b[a],b[c]) for a,c in [(0,1),(1,3),(3,2),(2,0),(4,5),(5,7),(7,6),(6,4),(0,4),(1,5),(2,6),(3,7)]]
        u = np.array([np.tan(np.radians(rows[i]['dx'])), np.tan(np.radians(rows[i]['dy'])),1.]); u /= np.linalg.norm(u)
        o = np.zeros(3)
        return [lines(edges), *[lines([(o, R[:,k]*0.32)]) for k in range(3)], lines([(o,R@u*0.38)])]
    names = ['Body frame','Body +X','Body +Y','Body +Z','Nozzle thrust direction']
    colors = ['#8795a5','#e34b4b','#20a060','#3478ef','#ef981b']
    traces = [go.Scatter3d(x=[0,0],y=[0,0],z=[0,.39],mode='lines',line=dict(color='#888',dash='dash',width=5),name='World vertical')]
    for g,name,color in zip(geometry(idx[0]),names,colors):
        traces.append(go.Scatter3d(**g,mode='lines+markers' if name!='Body frame' else 'lines',line=dict(color=color,width=7 if name!='Body frame' else 4),marker=dict(size=3,color=color),name=name))
    def heading(i):
        return f"t = {t[i]:.3f} s | {rows[i]['phase']} | Tilt = {tilt[i]:.2f}° | Angular speed = {rate[i]:.2f}°/s"
    frames = [go.Frame(name=str(i),traces=list(range(1,6)),data=[go.Scatter3d(**g) for g in geometry(i)],layout=go.Layout(title_text=heading(i))) for i in idx]
    fig = go.Figure(data=traces,frames=frames)
    fig.update_layout(title=heading(idx[0]),height=650,margin=dict(l=0,r=0,t=65,b=65),legend=dict(orientation='h',y=1.0),scene=dict(aspectmode='cube',camera=dict(eye=dict(x=1.5,y=-1.8,z=.65)),**{k+'axis':dict(range=[-.43,.43],title=k.upper()+' (m)') for k in 'xyz'}),updatemenus=[dict(type='buttons',x=0,y=0,buttons=[dict(label='Play',method='animate',args=[None,dict(frame=dict(duration=40,redraw=True),transition=dict(duration=0),fromcurrent=True)]),dict(label='Pause',method='animate',args=[[None],dict(mode='immediate',frame=dict(duration=0,redraw=False))])])],sliders=[dict(x=.2,len=.78,y=0,currentvalue=dict(prefix='Time (s): '),steps=[dict(label=f'{t[i]:.3f}',method='animate',args=[[str(i)],dict(mode='immediate',frame=dict(duration=0,redraw=True),transition=dict(duration=0))]) for i in idx])])
    return fig


def flight_attitude_figure(view, lateral_zoom, speed):
    """Synchronized world projections and body-axis attitude, from recorded states."""
    t = series("t"); pos = np.column_stack([series(k) for k in ("x", "y", "z")])
    R = np.array([lc.quat_to_R(r["q"]) for r in rows])
    # ZYX Euler angles: world yaw, intermediate pitch, body roll.
    angles = np.degrees(np.column_stack([np.arctan2(R[:,2,1], R[:,2,2]),
        np.arcsin(np.clip(-R[:,2,0], -1, 1)), np.arctan2(R[:,1,0], R[:,0,0])]))
    angles[:,2] = np.degrees(np.unwrap(np.radians(angles[:,2])))
    tilt = series("tilt")
    idx = np.unique(np.r_[np.arange(0,len(t),max(1,int(round(.02/cfg.dt)))),len(t)-1]).astype(int)
    if view.startswith("Landing"):
        idx = idx[series("h")[idx] <= 1] if np.any(series("h")[idx] <= 1) else idx
    fig = make_subplots(rows=2, cols=3, specs=[[{}, {}, {}],[{"type":"scene"},{"colspan":2},None]],
        subplot_titles=["Front: X–Z trajectory", "Side: Y–Z trajectory", "Top: X–Y trajectory", "True body orientation (CoM fixed)", "Roll / pitch / yaw / tilt vs time"], vertical_spacing=.15)
    dynamic=[]
    def add(tr, row, col, moving=False):
        if moving: dynamic.append(len(fig.data))
        fig.add_trace(tr,row=row,col=col)
    planes=[(0,2),(1,2),(0,1)]
    colors=["#e34b4b","#20a060","#3478ef"]
    def projected(i,a,b):
        scale=np.array([lateral_zoom,lateral_zoom,1.]); q=pos[i]*scale
        return [go.Scatter(x=pos[idx[idx<=i],a]*scale[a],y=pos[idx[idx<=i],b]*scale[b]),
                go.Scatter(x=[q[a]],y=[q[b]]),
                go.Scatter(x=[q[a],q[a]+.22*R[i,a,2]*scale[a]],y=[q[b],q[b]+.22*R[i,b,2]*scale[b]])]
    i0=idx[0]
    for col,(a,b) in enumerate(planes,1):
        scale=np.array([lateral_zoom,lateral_zoom,1.]);
        add(go.Scatter(x=pos[idx,a]*scale[a],y=pos[idx,b]*scale[b],mode="lines",line=dict(color="#888",dash="dot"),showlegend=False),1,col)
        for tr,style in zip(projected(i0,a,b),[dict(mode="lines",line=dict(color="#18a5c7",width=4)),dict(mode="markers",marker=dict(size=10,color="#ef981b")),dict(mode="lines+markers",line=dict(color="#3478ef",width=4),marker=dict(size=4))]):
            tr.update(**style,showlegend=False); add(tr,1,col,True)
        for axis,k in [("x",a),("y",b)]:
            vals=pos[idx,k]*scale[k]; pad=max(.025*scale[k],.08*np.ptp(vals),.24*scale[k]);
            getattr(fig,"update_"+axis+"axes")(range=[float(vals.min()-pad),float(vals.max()+pad)],title_text="XYZ"[k]+(" (m)" if k==2 or lateral_zoom==1 else f" (m ×{lateral_zoom:g})"),row=1,col=col)
    def body(i):
        b=(R[i]@lc.BALL_CENTERS.T).T
        pairs=[(0,1),(1,3),(3,2),(2,0),(4,5),(5,7),(7,6),(6,4),(0,4),(1,5),(2,6),(3,7)]
        xyz=np.array([v for a,c in pairs for v in (b[a],b[c],[np.nan]*3)])
        out=[go.Scatter3d(x=xyz[:,0],y=xyz[:,1],z=xyz[:,2])]
        for k in range(3):
            v=R[i,:,k]*.34; out.append(go.Scatter3d(x=[0,v[0]],y=[0,v[1]],z=[0,v[2]],text=["", "+"+"XYZ"[k]]))
        out.append(go.Scatter3d(x=[b[0,0]],y=[b[0,1]],z=[b[0,2]]))
        return out
    for k in range(3):
        v=np.eye(3)[k]*.39; add(go.Scatter3d(x=[0,v[0]],y=[0,v[1]],z=[0,v[2]],mode="lines+text",text=["","World "+"XYZ"[k]],line=dict(color="#888",dash="dash",width=3),showlegend=False),2,1)
    for j,tr in enumerate(body(i0)):
        if j==0: tr.update(mode="lines",line=dict(color="#8795a5",width=6))
        elif j<4: tr.update(mode="lines+markers+text",line=dict(color=colors[j-1],width=8),marker=dict(size=4,color=colors[j-1]),textposition="top center")
        else: tr.update(mode="markers",marker=dict(size=8,color="#ef981b",symbol="diamond"))
        tr.update(showlegend=False); add(tr,2,1,True)
    for j,name in enumerate(["Roll","Pitch","Yaw (unwrapped)","Tilt"]):
        add(go.Scatter(x=t,y=angles[:,j] if j<3 else tilt,mode="lines",name=name,line=dict(color=(colors+["#ef981b"])[j])),2,2)
    ymin=float(min(angles.min(),tilt.min())); ymax=float(max(angles.max(),tilt.max())); pad=max(1.,.08*(ymax-ymin))
    def cursor(i): return go.Scatter(x=[t[i],t[i]],y=[ymin-pad,ymax+pad])
    tr=cursor(i0); tr.update(mode="lines",line=dict(color="#888",dash="dash"),showlegend=False); add(tr,2,2,True)
    def heading(i):
        return f"t={t[i]:.3f} s | {rows[i]['phase']} | roll {angles[i,0]:+.1f}° | pitch {angles[i,1]:+.1f}° | yaw {angles[i,2]:+.1f}° | tilt {tilt[i]:.1f}° | angular speed {rows[i]['w']:.1f}°/s"
    fig.frames=[go.Frame(name=str(i),traces=dynamic,data=[tr for a,b in planes for tr in projected(i,a,b)]+body(i)+[cursor(i)],layout=go.Layout(title_text=heading(i))) for i in idx]
    fig.update_layout(title=heading(i0),height=900,margin=dict(l=35,r=20,t=85,b=100),scene=dict(aspectmode="cube",camera=dict(eye=dict(x=1.5,y=-1.7,z=.8)),**{k+"axis":dict(range=[-.44,.44],title=k.upper()) for k in "xyz"}),legend=dict(orientation="h",y=-.08),updatemenus=[dict(type="buttons",x=0,y=-.15,buttons=[dict(label="Play",method="animate",args=[None,dict(frame=dict(duration=int(20/speed),redraw=True),transition=dict(duration=0),fromcurrent=True)]),dict(label="Pause",method="animate",args=[[None],dict(mode="immediate",frame=dict(duration=0,redraw=False))])])],sliders=[dict(x=.2,len=.78,y=-.15,currentvalue=dict(prefix="Time (s): "),steps=[dict(label=f"{t[i]:.3f}",method="animate",args=[[str(i)],dict(mode="immediate",frame=dict(duration=0,redraw=True),transition=dict(duration=0))]) for i in idx])])
    fig.update_xaxes(title_text="Time (s)",row=2,col=2); fig.update_yaxes(title_text="Angle (deg)",row=2,col=2)
    return fig


def checkpoint_table() -> pd.DataFrame:
    out = []
    for cp in res["checkpoints"]:
        out.append({"feet altitude (m)": cp["checkpoint_m"], "time (s)": round(cp["t"], 3),
                    "vertical speed (m/s)": round(cp["vz"], 2), "lateral speed (m/s)": round(cp["vlat"], 2),
                    "tilt (deg)": round(cp["tilt"], 1), "rate (deg/s)": round(cp["w"], 1),
                    "thrust needed to stop (N)": round(cp["F_req"], 1), "thrust commanded (N)": round(cp["F_cmd"], 1),
                    "thrust actual (N)": round(cp["F_act"], 1), "thrust available (N)": round(cp["F_avail"], 1),
                    "margin (avail/needed)": round(cp["F_avail"] / cp["F_req"], 2) if cp["F_req"] > 0 else None,
                    "gimbal x/y (deg)": f"{cp['dx']:.1f} / {cp['dy']:.1f}",
                    "needle (mm)": None if cp["needle_mm"] is None else round(cp["needle_mm"], 1)})
    return pd.DataFrame(out)


def timeseries_dataframe() -> pd.DataFrame:
    keys = ["t", "phase", "h", "h_feet", "clr", "x", "y", "z", "vz", "vlat", "tilt", "w", "F_cmd", "F_act", "F_req", "dx", "dy", "needle_mm"]
    return pd.DataFrame([{k: r.get(k) for k in keys} for r in rows])


# ======================================================================= tabs
tab_anim, tab_ts, tab_cp, tab_cmp, tab_sw, tab_mc, tab_flight, tab_notes = st.tabs(
    ["Trajectory animation", "Time histories", "Checkpoints and events", "Run comparison", "Parameter sweep", "Monte Carlo", "Flight-data overlay", "Verification & notes"])

# Presentation-only enhancements. The original state and geometry are unchanged.
def _display_camera(name):
    # Camera distance and projection are rendering settings, not model values.
    eyes = {
        "Isometric": dict(x=1.15, y=-1.35, z=0.75),
        "Front": dict(x=0.0, y=-1.65, z=0.12),
        "Side": dict(x=1.65, y=0.0, z=0.12),
        "Top": dict(x=0.0, y=0.0, z=1.9),
    }
    up = dict(x=0, y=1, z=0) if name == "Top" else dict(x=0, y=0, z=1)
    return dict(eye=eyes[name], up=up, projection=dict(type="orthographic"))


def _display_3d_style(fig, name, revision):
    # Preserve all existing scene ranges and real geometry dimensions.
    grid = dict(showgrid=True, gridcolor="#415166", gridwidth=1,
                showline=True, linecolor="#7890a6", zerolinecolor="#7890a6",
                showbackground=True, backgroundcolor="#1e293b")
    fig.update_layout(scene=dict(camera=_display_camera(name),
        xaxis=grid, yaxis=grid, zaxis=grid, aspectmode="data"),
        uirevision=revision, margin=dict(l=0, r=0, t=55, b=55))
    return fig


def _display_cad(fig, centred, camera):
    _display_3d_style(fig, camera, "cad-display-" + str(centred) + "-" + camera)
    # Derive the length of the reference line from the geometry already plotted.
    # The CoM-centred view uses the origin as the visual reference.
    zs = []
    for trace in fig.data:
        coord = getattr(trace, "z", None)
        if coord is not None:
            values = np.asarray(coord, dtype=float).ravel()
            finite = values[np.isfinite(values)]
            if finite.size:
                zs.append((float(finite.min()), float(finite.max())))
    if zs:
        lower = min(pair[0] for pair in zs)
        upper = max(pair[1] for pair in zs)
        fig.add_trace(go.Scatter3d(
            x=[0, 0], y=[0, 0], z=[lower, upper], mode="lines",
            line=dict(color="#f1f5f9", width=4, dash="dash"),
            name="World vertical", hoverinfo="skip"))
    fig.update_layout(height=720, legend=dict(orientation="h", y=1.03,
        x=0, xanchor="left", yanchor="bottom"), margin=dict(l=0, r=0, t=65, b=20))
    return fig


def _display_schematic_3d(fig, camera):
    _display_3d_style(fig, camera, "schematic-" + camera)
    # Append static guide after all original traces: animation frame indexes stay intact.
    z_range = fig.layout.scene.zaxis.range
    if z_range is not None and len(z_range) == 2:
        fig.add_trace(go.Scatter3d(
            x=[0, 0], y=[0, 0], z=list(z_range), mode="lines",
            line=dict(color="#e6edf5", width=3, dash="dash"),
            name="Vertical reference", hoverinfo="skip", showlegend=False))
    # Increase the contrast of the existing wireframe and trajectory, not their size.
    fig.data[1].line.update(color="#45c7e8", width=4)
    fig.data[2].line.update(color="#d3e0eb")
    fig.data[3].line.update(color="#8da4b9")
    fig.data[4].line.update(color="#e9f0f7")
    return fig


def _display_schematic_2d(fig, wide):
    # x and y coordinates remain in metres. Only the optional display aspect changes.
    fig.add_vline(x=0, line_color="#f1f5f9", line_dash="dash", line_width=1)
    fig.data[1].line.update(color="#45c7e8", width=2)
    fig.data[2].line.update(color="#9caec0")
    fig.data[3].line.update(color="#e9f0f7")
    fig.update_xaxes(showgrid=True, gridcolor="#415166", zeroline=False)
    fig.update_yaxes(showgrid=True, gridcolor="#415166", zeroline=False)
    fig.update_layout(margin=dict(l=55,r=35,t=65,b=100), height=700)
    if wide:
        fig.update_xaxes(constrain="range")
        fig.update_yaxes(scaleanchor=False)
    return fig


def _display_dual_or_single(source, spatial, wide=False):
    choice = st.radio("Replay layout", ["Synchronized three-panel", "Single view"],
        horizontal=True, key="replay_layout_3d" if spatial else "replay_layout_2d")
    if choice == "Synchronized three-panel":
        st.caption("All panels share the same original replay clock. The close-up is centred on the vehicle, while the top view uses actual world coordinates.")
        return _dual_render_view(source, spatial, wide)
    return source


def _dual_render_view(source, spatial, wide=False):
    """Rearrange the already generated animation traces, not simulation states."""
    import copy

    source_frames = list(source.frames)
    if not source_frames:
        return source
    coord_names = ("x", "y", "z") if spatial else ("x", "y")
    com_trace = 8 if spatial else 7
    # Display body wireframe, markers, and body axis only in the close-up.
    # The full-world replay retains every original trace.
    body_indices = [2, 3, 4, 5, 6, 8] if spatial else [2, 3, 4, 5, 7]
    frame_maps = []
    for frame in source_frames:
        frame_maps.append(dict(zip(frame.traces, frame.data)))

    def relative_coords(mapping, index):
        current = mapping.get(index, source.data[index])
        origin = mapping.get(com_trace, source.data[com_trace])
        relative = {}
        for axis in coord_names:
            values = getattr(current, axis)
            center = float(getattr(origin, axis)[0])
            relative[axis] = [None if v is None else float(v) - center for v in values]
        return relative

    # Calculate only plot bounds, from the coordinates already rendered.
    extent = 0.0
    relative_frames = []
    for mapping in frame_maps:
        current_body = [relative_coords(mapping, index) for index in body_indices]
        relative_frames.append(current_body)
        for coordinates in current_body:
            for values in coordinates.values():
                for value in values:
                    if value is not None and np.isfinite(value):
                        extent = max(extent, abs(value))
    bound = max(1.15 * extent, 0.01)

    # The existing frame names index the original recorded rows. This chart
    # displays their existing x/y coordinates without changing them.
    top_x = [float(rows[int(frame.name)]["x"]) for frame in source_frames]
    top_y = [float(rows[int(frame.name)]["y"]) for frame in source_frames]
    frame_type = go.Scatter3d if spatial else go.Scatter
    panel_type = "scene" if spatial else "xy"
    fig = make_subplots(rows=1, cols=3, column_widths=[.34, .40, .26],
        horizontal_spacing=.055,
        specs=[[{"type":panel_type}, {"type":panel_type}, {"type":"xy"}]],
        subplot_titles=("Full view — world coordinates",
                        "Attitude close-up — same scale",
                        "Top view — actual X/Y"))

    # World: retain the full original view, including any static guides.
    for trace in source.data:
        fig.add_trace(copy.deepcopy(trace), row=1, col=1)

    # Close-up: keep the original trace styles, translate displayed points
    # around their existing centre marker, and keep all axes at equal scale.
    close_indices = []
    for index, coordinates in zip(body_indices, relative_frames[0]):
        trace = copy.deepcopy(source.data[index])
        trace.update(**coordinates)
        close_indices.append(len(fig.data))
        fig.add_trace(trace, row=1, col=2)

    if spatial:
        fig.add_trace(go.Scatter3d(x=[0,0], y=[0,0], z=[-bound,bound],
            mode="lines", line=dict(color="#f1f5f9", dash="dash", width=3),
            showlegend=False, hoverinfo="skip"), row=1, col=2)
    else:
        fig.add_vline(x=0, line_color="#f1f5f9", line_dash="dash",
            line_width=1, row=1, col=2)

    # Actual top-down coordinates, with a synchronized sample marker.
    fig.add_trace(go.Scatter(x=top_x, y=top_y, mode="lines",
        line=dict(color="#45c7e8", width=3), showlegend=False), row=1,col=3)
    fig.add_trace(go.Scatter(x=[top_x[0]], y=[top_y[0]], mode="markers",
        marker=dict(color="#9ca3af", size=8, symbol="circle-open"), showlegend=False,
        name="First displayed sample"), row=1,col=3)
    marker_index = len(fig.data)
    fig.add_trace(go.Scatter(x=[top_x[0]], y=[top_y[0]], mode="markers",
        marker=dict(size=11,color="#f59e0b"), name="Current sample",
        showlegend=False), row=1,col=3)

    frames = []
    for i, frame in enumerate(source_frames):
        original_updates = [copy.deepcopy(trace) for trace in frame.data]
        close_updates = [frame_type(**coords) for coords in relative_frames[i]]
        marker = go.Scatter(x=[top_x[i]], y=[top_y[i]])
        frames.append(go.Frame(name=frame.name, layout=copy.deepcopy(frame.layout),
            traces=list(frame.traces)+close_indices+[marker_index],
            data=original_updates+close_updates+[marker]))
    fig.frames = frames

    if spatial:
        world_layout = source.layout.scene.to_plotly_json()
        world_layout.pop("domain", None)
        close_axis = dict(range=[-bound,bound], showgrid=True, gridcolor="#415166",
            title="m", showbackground=True, backgroundcolor="#1e293b")
        fig.update_layout(scene=world_layout, scene2=dict(
            camera=_display_camera("Isometric"), aspectmode="cube",
            xaxis=close_axis, yaxis=close_axis, zaxis=close_axis))
        top_anchor = "x"
    else:
        fig.update_xaxes(range=list(source.layout.xaxis.range),
            title_text=source.layout.xaxis.title.text, row=1,col=1)
        fig.update_yaxes(range=list(source.layout.yaxis.range),
            title_text=source.layout.yaxis.title.text,
            scaleanchor=False if wide else "x", scaleratio=1,
            constrain="domain", row=1,col=1)
        fig.update_xaxes(range=[-bound,bound], title_text="Relative lateral (m)",
            constrain="domain", row=1,col=2)
        fig.update_yaxes(range=[-bound,bound], title_text="Relative vertical (m)",
            scaleanchor="x2", scaleratio=1, constrain="domain", row=1,col=2)
        top_anchor = "x3"

    # Shared true-unit axis scale. Tight margins belong to the display only.
    xmid=(min(top_x)+max(top_x))/2
    ymid=(min(top_y)+max(top_y))/2
    half=max((max(top_x)-min(top_x))/2, (max(top_y)-min(top_y))/2, .001)*1.2
    fig.update_xaxes(range=[xmid-half,xmid+half], title_text="X (m)",
        constrain="domain", row=1,col=3)
    fig.update_yaxes(range=[ymid-half,ymid+half], title_text="Y (m)",
        scaleanchor=top_anchor, scaleratio=1, constrain="domain", row=1,col=3)
    fig.update_xaxes(showgrid=True, gridcolor="#415166")
    fig.update_yaxes(showgrid=True, gridcolor="#415166")
    # Preserve original play/pause actions and the exact frame sequence.
    menus=[dict(m.to_plotly_json(), y=-.12) for m in source.layout.updatemenus]
    sliders=[dict(sl.to_plotly_json(), y=-.12) for sl in source.layout.sliders]
    fig.update_layout(title=source_frames[0].layout.title, height=690,
        margin=dict(l=45,r=20,t=90,b=120), showlegend=False,
        updatemenus=menus, sliders=sliders)
    return fig



with tab_anim:
    mode3d = st.radio("Animation", ["CAD flight inspection", "Flight & Attitude Analysis", "3D", "2D side view", "Attitude close-up"], horizontal=True, key="v_mode")
    a1, a2 = st.columns(2)
    view = a2.selectbox("View", ["Full descent", "Landing close-up (last 1 m)"], key="v_view")
    if mode3d == "CAD flight inspection":
        from pathlib import Path
        import cad_flight
        folder = st.text_input("CAD asset folder", str(Path(__file__).resolve().parent / "assets") if (Path(__file__).resolve().parent / "assets/cad_snapshot.json").exists() else str(Path.home() / "FusionMCP"))
        close = st.checkbox("CoM-centred attitude view", value=True)
        cad_camera = st.selectbox("CAD camera", ["Isometric", "Front", "Side", "Top"], key="cad_display_camera")
        st.caption("CoM-centred mode shows attitude but hides translation; turn it off to see the original world-coordinate path. Dashed white = world vertical.")
        import time
        articulated = st.checkbox("Provisional independent nozzle articulation", value=False)
        speed = st.selectbox("CAD playback speed", [0.1, 0.25, 0.5, 1.0], index=1)
        play = st.checkbox("Play CAD flight", value=False)
        idx = st.slider("Simulation sample (manual)", 0, len(rows)-1, 0)
        pivot = np.array([-8.093, -7.665, 5.063])/1000
        @st.cache_data
        def cached_mesh(folder, revision):
            return cad_flight.load_mesh(folder)
        @st.cache_data
        def cached_parts(path, revision):
            with np.load(path, allow_pickle=False) as d:
                return {k:d[k] for k in d.files}
        start = time.monotonic()
        @st.fragment(run_every=0.15 if play else None)
        def cad_panel():
            j = idx
            if play:
                target = rows[idx]['t'] + (time.monotonic()-start)*speed
                j = min(len(rows)-1, int(np.searchsorted([r['t'] for r in rows],target)))
            r=rows[j]
            st.caption(f"t={r['t']:.3f} s | altitude={r['h']:.3f} m | vz={r['vz']:.2f} m/s | thrust={r['F_act']:.2f} N | tilt={r['tilt']:.2f}° | TVC=({r['dx']:.2f}°, {r['dy']:.2f}°)")
            try:
                base=Path(folder).expanduser()
                if articulated:
                    path=base/'articulated.npz'
                    data=cached_parts(str(path),path.stat().st_mtime_ns)
                    fig=cad_flight.articulated_figure(data,rows,j,close,pivot)
                    st.caption("Provisional nozzle motion around candidate pivot; fixed links and horns, bounds-selected meshes. Not a validated mechanism.")
                else:
                    v,f,mass=cached_mesh(folder,(base/'cad_snapshot.json').stat().st_mtime_ns)
                    fig=cad_flight.figure(v,f,rows,j,close)
                    st.caption(f"CAD mass {mass:.5f} kg; simulation physics unchanged.")
                st.plotly_chart(_display_cad(fig, close, cad_camera), **STRETCH)
                if play and j==len(rows)-1: st.caption("Playback complete. Uncheck Play to inspect manually.")
            except (OSError, ValueError, KeyError) as exc:
                st.warning(f"CAD assets unavailable: {exc}. Run pack_assets.py locally for articulated mode.")
        cad_panel()
    elif mode3d == "Flight & Attitude Analysis":
        zoom = a1.selectbox("Lateral display magnification", [1, 5, 10, 20], index=1)
        speed = st.selectbox("Playback speed", [0.1, 0.25, 0.5, 1.0], index=1)
        st.plotly_chart(flight_attitude_figure(view, zoom, speed), **STRETCH)
        st.caption("Cyan = travelled CoM path; dotted = complete path; orange = current CoM / marked body corner; blue = projected body +Z. Lateral magnification and independent plot scales distort apparent angles in trajectory projections only. The 3D body view uses true orientation and equal scales. Euler angles use ZYX convention and become ambiguous near pitch ±90°; tilt is independent of Euler angles.")
    elif mode3d == "3D":
        cam = a1.selectbox("Camera", ["Isometric", "Front", "Side", "Top"], key="v_cam")
        st.plotly_chart(_display_dual_or_single(_display_schematic_3d(animation_figure_3d(view, cam), cam), spatial=True), **STRETCH)
        st.caption("Orthographic camera; cyan = original CoM path; dashed white = coordinate-zero vertical reference. True geometry scale is preserved.")
        st.caption("Drag to orbit, scroll to zoom, double-click to reset the view. Blue = lower balls (feet), grey = upper balls, "
                   "orange = exhaust (length scales with thrust), red x = CoM, dotted red line = height above the floor.")
    elif mode3d == "Attitude close-up":
        st.plotly_chart(attitude_figure(), **STRETCH)
        st.caption("CoM-centred view with fixed world axes. True attitude (no exaggeration). Orange shows nozzle direction even when thrust is off; dashed grey is world vertical. Use the time slider to inspect individual frames.")
    else:
        plane = a1.selectbox("Side-view plane", ["Auto", "XZ", "YZ"], key="v_plane")
        display = st.radio("2D display scale", ["True scale", "Wide display"], horizontal=True, key="schematic_display_scale")
        wide = display == "Wide display"
        if wide:
            st.warning("Display only: the vertical and lateral axes use independent scales. Apparent tilt and geometry are distorted; coordinates and simulated values are unchanged.")
        else:
            st.caption("Equal metre scales preserve the displayed geometry and angles.")
        st.plotly_chart(_display_dual_or_single(_display_schematic_2d(animation_figure(plane, view), wide), spatial=False, wide=wide), **STRETCH)
        st.caption("Cyan = original CoM path; dashed white = coordinate-zero reference.")
        st.caption("Schematic frame drawn from the CAD ball positions: blue = lower balls (feet), grey = upper balls, "
                   "orange = exhaust (length scales with thrust), red x = CoM.")

with tab_ts:
    telemetry_view = st.radio("Telemetry view", ["Flight overview", "Detailed engineering analysis"], horizontal=True, key="telemetry_view")
    if telemetry_view == "Flight overview":
        st.plotly_chart(timeseries_figure(), **STRETCH)
    else:
        render_detailed_telemetry()
    d1, d2 = st.columns(2)
    d1.download_button("Download time series (CSV)", timeseries_dataframe().to_csv(index=False).encode(),
                       file_name="descent_timeseries.csv", mime="text/csv")
    config_json = json.dumps(cfg.to_dict(), indent=2, default=list)
    d2.download_button("Export run configuration (JSON)", config_json.encode(),
                       file_name="descent_config.json", mime="application/json")

with tab_cp:
    st.subheader("Checkpoints (feet above ground)")
    cdf = checkpoint_table()
    if len(cdf):
        st.dataframe(cdf, hide_index=True, **STRETCH)
    else:
        st.info("No checkpoint was crossed during the burn.")
    st.subheader("Event log")
    st.dataframe(pd.DataFrame([{"t (s)": round(t_, 3), "event": s_} for t_, s_ in res["events"]]), hide_index=True, **STRETCH)

with tab_cmp:
    st.caption("Every run you press is added here, so you can compare mass, thrust, heights and tumble side by side.")
    hdf = pd.DataFrame(st.session_state.history)
    st.dataframe(hdf, hide_index=True, **STRETCH)
    b1, b2 = st.columns(2)
    b1.download_button("Download comparison (CSV)", hdf.to_csv(index=False).encode(), file_name="run_comparison.csv", mime="text/csv")
    if b2.button("Clear comparison table"):
        st.session_state.history = []
        st.rerun()

with tab_sw:
    st.caption("Runs the current sidebar settings repeatedly while one parameter is varied.")
    SW = {"Release tumble (deg/s)": ("tumble_dps", 0.0, 20.0), "Mass (kg)": ("mass", 1.0, 2.0),
          "Max thrust, direct (N)": ("f_max_direct", 30.0, 50.0), "Effective TVC arm (m)": ("tvc_arm_m", 0.004, 0.0137),
          "Ignition height (m)": ("ignition_h", 1.0, 3.0), "Thrust lag (s)": ("thrust_tau", 0.01, 0.1),
          "Sensing latency (s)": ("latency_s", 0.0, 0.06), "Valve dead time (s)": ("thrust_dead_s", 0.0, 0.2),
          "Disturbance magnitude": ("disturb_mag", 0.0, 10.0), "Discharge coefficient": ("cd", 0.6, 1.0)}
    s1, s2, s3, s4 = st.columns(4)
    pname = s1.selectbox("Parameter", list(SW), key="sw_p")
    fld, d0, d1 = SW[pname]
    lo = s2.number_input("From", value=float(d0), format="%.4f", key=f"sw_lo_{fld}")
    hi = s3.number_input("To", value=float(d1), format="%.4f", key=f"sw_hi_{fld}")
    npts = s4.number_input("Points", 2, 15, 7, 1, key="sw_n")
    if st.button("Run sweep"):
        base, err = build_config()
        if err:
            st.error(err)
        else:
            vals = np.linspace(lo, hi, int(npts)); recs = []
            bar = st.progress(0.0)
            for k, v in enumerate(vals):
                kw = base.to_dict(); kw[fld] = float(v); kw["checkpoints_m"] = tuple(base.checkpoints_m)
                r_ = simulate(Config(**kw)); tdv = r_["touchdown"]
                recs.append({pname: round(float(v), 4), "result": "SOFT" if tdv["soft"] else ("HARD" if tdv["landed"] else "NO LANDING"),
                             "vz (m/s)": round(tdv["vz"], 3), "lateral (m/s)": round(tdv["vlat"], 3), "tilt (deg)": round(tdv["tilt"], 1),
                             "min thrust margin": round(r_["summary"]["min_margin"], 2)})
                bar.progress((k + 1) / len(vals))
            st.session_state.sweep = pd.DataFrame(recs)
    if "sweep" in st.session_state:
        sdf = st.session_state.sweep
        st.dataframe(sdf, hide_index=True, **STRETCH)
        xcol = sdf.columns[0]
        f2 = go.Figure()
        f2.add_trace(go.Scatter(x=sdf[xcol], y=sdf["vz (m/s)"].abs(), name="|vertical|", mode="lines+markers"))
        f2.add_trace(go.Scatter(x=sdf[xcol], y=sdf["lateral (m/s)"], name="lateral", mode="lines+markers"))
        f2.add_hline(y=cfg.eps_v, line_dash="dash", line_color="gray")
        f2.update_layout(height=320, xaxis_title=xcol, yaxis_title="touchdown speed (m/s)", margin=dict(l=10, r=10, t=10, b=10))
        st.plotly_chart(f2, **STRETCH)

with tab_mc:
    st.subheader("Monte Carlo robustness analysis")
    st.caption("Randomized first-order parameter variations around the current run. Default uncertainty levels are illustrative, not measured hardware tolerances.")
    mc1, mc2, mc3 = st.columns(3)
    mc_n = mc1.number_input("Trials", min_value=5, max_value=100, value=20, step=5, key="mc_n")
    mc_seed = mc2.number_input("Random seed", min_value=0, max_value=999999, value=42, step=1, key="mc_seed")
    mc_thrust = mc3.slider("Thrust 1-sigma uncertainty (%)", 0, 20, 5, key="mc_thrust")
    mc_mass = st.slider("Mass 1-sigma uncertainty (%)", 0, 15, 3, key="mc_mass")
    mc_servo = st.slider("Servo-rate 1-sigma uncertainty (%)", 0, 20, 5, key="mc_servo")
    mc_arm = st.slider("Effective TVC-arm uncertainty (%)", 0, 30, 10, key="mc_arm")
    mc_lag = st.slider("Thrust time-constant uncertainty (%)", 0, 50, 20, key="mc_lag")
    mc_tumble = st.slider("Tumble uncertainty (deg/s, 1-sigma)", 0.0, 10.0, float(max(0.5, 0.20 * abs(cfg.tumble_dps))), 0.5, key="mc_tumble")
    mc_spin = st.slider("Axial-spin uncertainty (deg/s, 1-sigma)", 0.0, 10.0, 0.5, 0.5, key="mc_spin")
    mc_latency = st.slider("Latency uncertainty (ms, 1-sigma)", 0.0, 20.0, 3.0, 0.5, key="mc_latency")
    mc_cd = st.slider("Cd uncertainty (absolute, physics mode)", 0.0, 0.15, 0.03, 0.01, key="mc_cd")
    if st.button("Run Monte Carlo", type="primary", key="run_mc"):
        uncertainty = {"mass_rel": mc_mass / 100.0, "thrust_rel": mc_thrust / 100.0,
                       "servo_derate_rel": mc_servo / 100.0, "tumble_abs_dps": mc_tumble,
                       "spin_abs_dps": mc_spin, "latency_abs_s": mc_latency / 1000.0,
                       "tvc_arm_rel": mc_arm / 100.0, "thrust_tau_rel": mc_lag / 100.0,
                       "cd_abs": mc_cd}
        try:
            with st.spinner(f"Running {int(mc_n)} randomized simulations..."):
                st.session_state.mc_result = lc.run_monte_carlo(cfg, int(mc_n), int(mc_seed), uncertainty)
        except Exception as exc:
            st.error(f"Monte Carlo failed: {exc}")
    if "mc_result" in st.session_state:
        mcr = st.session_state.mc_result
        mca, mcb, mcc, mcd = st.columns(4)
        ci_lo, ci_hi = mcr["success_ci95"]
        mca.metric("Soft-landing rate", f"{mcr['success_rate']*100:.1f}%", f"95% Wilson CI: {ci_lo*100:.0f}–{ci_hi*100:.0f}%")
        mcb.metric("Landing rate", f"{mcr['landing_rate']*100:.1f}%")
        mcc.metric("95th percentile landing error", f"{mcr['radial_error_p95_m']:.3f} m")
        mcd.metric("Worst landing error", f"{mcr['radial_error_max_m']:.3f} m")
        mcdf = pd.DataFrame(mcr["records"])
        st.dataframe(mcdf, hide_index=True, **STRETCH)
        scatter = go.Figure()
        landed_df = mcdf[mcdf["landed"]]
        scatter.add_trace(go.Scatter(x=landed_df["x_m"], y=landed_df["y_m"], mode="markers",
                                     marker=dict(size=9, color=landed_df["soft_landing"].map({True:"#16a34a",False:"#dc2626"})),
                                     text=landed_df["soft_landing"].map({True:"Soft landing",False:"Landed; thresholds exceeded"}),
                                     name="Touchdown locations"))
        ellipse = mcr.get("landing_ellipse_95")
        if ellipse:
            theta = np.linspace(0.0, 2.0*np.pi, 181)
            aa, bb, ang = ellipse["semi_major_m"], ellipse["semi_minor_m"], np.radians(ellipse["angle_deg"])
            ex = aa*np.cos(theta); ey = bb*np.sin(theta)
            xr = ellipse["center_x_m"] + ex*np.cos(ang) - ey*np.sin(ang)
            yr = ellipse["center_y_m"] + ex*np.sin(ang) + ey*np.cos(ang)
            scatter.add_trace(go.Scatter(x=xr, y=yr, mode="lines", name="95% Gaussian covariance ellipse",
                                         line=dict(dash="dash", color="#1f77b4")))
        scatter.add_trace(go.Scatter(x=[0], y=[0], mode="markers", marker=dict(size=13, color="black", symbol="x"), name="Target origin"))
        scatter.update_layout(title="Touchdown dispersion (landed trials)", xaxis_title="x (m)", yaxis_title="y (m)",
                              yaxis=dict(scaleanchor="x", scaleratio=1), height=420)
        st.plotly_chart(scatter, **STRETCH)
        st.download_button("Download Monte Carlo results (CSV)", mcdf.to_csv(index=False).encode(),
                           file_name="monte_carlo_results.csv", mime="text/csv")
        fc = mcr["failure_counts"]
        st.caption(f"Failure counts (non-exclusive): no touchdown {fc['no_touchdown']}, vertical-speed limit {fc['vertical_speed']}, tilt limit {fc['tilt']}, lateral-speed limit {fc['lateral_speed']}. Tumble-axis azimuth is randomized across 3-D trials. Reproducible seed: {mcr['seed']}. p50 radial error: {mcr['radial_error_p50_m']:.3f} m. These probabilities are conditional on the selected uncertainty model and are not hardware reliability estimates until tolerances are measured.")

with tab_flight:
    st.subheader("Avionics flight-data overlay")
    st.caption("Import a CSV, map its channels and compare measured signals with the current simulation. This stage is overlay and error analysis only; it never changes model parameters automatically.")
    uploaded = st.file_uploader("Upload flight log (CSV)", type=["csv"], key="flight_log_csv")
    if uploaded is not None:
        try:
            fdf = pd.read_csv(uploaded)
            if fdf.empty or len(fdf.columns) < 2:
                st.error("The CSV must contain a time column and at least one measurement column.")
            else:
                st.write(f"Loaded {len(fdf):,} rows and {len(fdf.columns)} columns.")
                cols = list(fdf.columns)
                time_col = st.selectbox("Time column", cols, key="flight_time_col")
                tc1, tc2 = st.columns(2)
                time_unit = tc1.selectbox("Time unit", ["seconds", "milliseconds"], key="flight_time_unit")
                time_offset = tc2.number_input("Offset added to measured time (s)", value=0.0, step=0.01, format="%.3f", key="flight_time_offset")
                time_scale = 1e-3 if time_unit == "milliseconds" else 1.0
                t_meas_all = pd.to_numeric(fdf[time_col], errors="coerce").to_numpy(dtype=float) * time_scale + time_offset
                channel_specs = [
                    ("Level-reference altitude", "h", ["m", "cm", "mm"], {"m":1.0,"cm":0.01,"mm":0.001}),
                    ("Lowest-foot clearance", "clr", ["m", "cm", "mm"], {"m":1.0,"cm":0.01,"mm":0.001}),
                    ("Vertical velocity", "vz", ["m/s", "cm/s"], {"m/s":1.0,"cm/s":0.01}),
                    ("Lateral speed", "vlat", ["m/s", "cm/s"], {"m/s":1.0,"cm/s":0.01}),
                    ("Tilt", "tilt", ["deg", "rad"], {"deg":1.0,"rad":180.0/np.pi}),
                    ("Angular-rate magnitude", "w", ["deg/s", "rad/s"], {"deg/s":1.0,"rad/s":180.0/np.pi}),
                    ("Thrust", "F_act", ["N", "kN"], {"N":1.0,"kN":1000.0}),
                    ("Gimbal X", "dx", ["deg", "rad"], {"deg":1.0,"rad":180.0/np.pi}),
                    ("Gimbal Y", "dy", ["deg", "rad"], {"deg":1.0,"rad":180.0/np.pi}),
                ]
                mapping = []
                st.markdown("**Channel mapping**")
                for start in range(0, len(channel_specs), 2):
                    pair = channel_specs[start:start+2]
                    cc = st.columns(2)
                    for j, (label, sim_key, units, factors) in enumerate(pair):
                        with cc[j]:
                            chosen = st.selectbox(f"{label} column", ["—"] + cols, key=f"flight_map_{sim_key}")
                            unit = st.selectbox(f"{label} unit", units, key=f"flight_unit_{sim_key}")
                            if chosen != "—":
                                mapping.append((label, sim_key, chosen, unit, factors[unit]))
                if mapping:
                    sim_t = series("t")
                    sim_rows = {key: series(key) for _, key, _, _, _ in mapping}
                    fig_fd = make_subplots(rows=len(mapping), cols=1, shared_xaxes=True,
                                           vertical_spacing=0.04, subplot_titles=[m[0] for m in mapping])
                    metrics_fd = []
                    for ridx, (label, sim_key, col_name, unit, factor) in enumerate(mapping, start=1):
                        measured = pd.to_numeric(fdf[col_name], errors="coerce").to_numpy(dtype=float) * factor
                        valid = np.isfinite(t_meas_all) & np.isfinite(measured)
                        mt, mv = t_meas_all[valid], measured[valid]
                        order = np.argsort(mt)
                        mt, mv = mt[order], mv[order]
                        # Collapse duplicate timestamps before interpolation.
                        mt_unique, unique_idx = np.unique(mt, return_index=True)
                        mv_unique = mv[unique_idx]
                        inside = (mt_unique >= sim_t[0]) & (mt_unique <= sim_t[-1])
                        mt_fit, mv_fit = mt_unique[inside], mv_unique[inside]
                        if len(mt_fit) < 2:
                            st.warning(f"{label}: fewer than two valid samples overlap the simulation time range.")
                            continue
                        predicted = np.interp(mt_fit, sim_t, sim_rows[sim_key])
                        err = mv_fit - predicted
                        rmse = float(np.sqrt(np.mean(err**2)))
                        bias = float(np.mean(err))
                        metrics_fd.append({"Channel":label,"Units":unit,"Samples":len(err),"RMSE":rmse,"Mean error":bias})
                        fig_fd.add_trace(go.Scatter(x=sim_t, y=sim_rows[sim_key], name=f"Simulation — {label}",
                                                    mode="lines"), row=ridx, col=1)
                        fig_fd.add_trace(go.Scatter(x=mt_fit, y=mv_fit, name=f"Measured — {label}",
                                                    mode="markers", marker=dict(size=4)), row=ridx, col=1)
                    fig_fd.update_xaxes(title_text="Aligned time (s)", row=len(mapping), col=1)
                    fig_fd.update_layout(height=max(320, 230*len(mapping)), hovermode="x unified",
                                         margin=dict(l=10,r=10,t=35,b=10), legend=dict(orientation="h"))
                    st.plotly_chart(fig_fd, **STRETCH)
                    if metrics_fd:
                        st.markdown("**Measured-versus-simulated error**")
                        st.dataframe(pd.DataFrame(metrics_fd), hide_index=True, **STRETCH)
                        st.download_button("Download overlay error metrics (CSV)", pd.DataFrame(metrics_fd).to_csv(index=False).encode(),
                                           file_name="flight_overlay_metrics.csv", mime="text/csv")
                else:
                    st.info("Map at least one measurement channel to create an overlay.")
                st.info("Altitude mapping note: the level-reference channel is not necessarily identical to a tilted laser's raw line-of-sight range; apply the sensor geometry/tilt correction before interpreting its RMSE. Before parameter fitting, verify sensor-axis signs, mounting orientation, units, sample timestamps, sensor lever arm and onboard filtering. A single flight generally cannot identify coupled parameters such as thrust versus mass or effective gimbal arm versus inertia. No automatic calibration is performed here.")
        except Exception as exc:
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

**Known limits.** One-body model: the swinging nozzle mass is lumped into the effective TVC arm (tunable). The default inertia scaling assumes added mass has the same normalized distribution as the CAD assembly; this is not guaranteed for the unplaced mass budget. A custom measured inertia tensor can be entered instead. No aerodynamic drag, compressible feed-line pressure-drop model, hose force, estimator dynamics, structural flexibility, propellant slosh, contact dynamics or post-contact behaviour are modelled. The optional sensor model adds simplified white measurement noise and run-constant gyro bias; it is not a full IMU/estimator model. The 40 ms default thrust lag is a placeholder; the project conversation records later thrust-response plots rising over roughly 0.2–0.5 s, so this must be reconciled against raw thrust-stand logs before physical predictions are trusted. Cd, nozzle, servo derating and sensor tolerances are interim placeholders. Monte Carlo distributions are illustrative until replaced with measured tolerances.

**Verification status.** The free-fall check (0.6386 s and 6.264 m/s from a 2 m drop) is an analytical sanity check. The dt/2 comparison is a numerical sensitivity diagnostic. Neither constitutes experimental validation. The pressure-fit mode is based on data reported over 1–3 bar gauge; predictions at 6–8 bar are extrapolations, not measured performance. The servo-angle thrust curve is only as reliable as the source plot and its test configuration. Experimental thrust, IMU, actuator and touchdown data are still required for digital-twin validation.
""")
