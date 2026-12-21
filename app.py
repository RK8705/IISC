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
              mode_ui = st.selectbox(
            "Thrust mode",
            ["direct", "physics", "curve", "pressure fit"],
            index=0,
            key="p_mode",
            help="direct: you set the maximum thrust. "
                 "physics: nozzle equations. "
                 "curve: measured servo-angle vs thrust table. "
                 "pressure fit: maximum thrust from measured pressure fit."
        )
