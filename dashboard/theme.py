"""Look of the dashboard: the palette and fonts of the defense presentation.

Colours and fonts are set in .streamlit/config.toml. This module adds what the config cannot:
cream card tiles, lime primary buttons, the page header and the login screen's layout.
Styling only: nothing here reads settings, passwords or data.
"""
import base64

import streamlit as st

PAPER = '#FBFAF6'       # page background
CREAM = '#F3EFE6'       # cards
SAND = '#E3D9C6'        # borders, rules
LIME = '#D3F29B'        # accent
LIME_DARK = '#B9DE73'   # accent, hover
INK = '#2B2724'         # text, dark panels
SOFT = '#5C5650'        # secondary text
MUTE = '#8A837B'        # captions
ON_INK = '#EDE8DF'      # text on ink
ON_INK_SOFT = '#BDB5A9'
OLIVE = '#5E8A1E'       # lime darkened enough to read as a chart line on paper

# chart series: ink for measured, olive (dashed in the charts) for commanded
CHART = {'measured': INK, 'commanded': OLIVE}

CSS = f"""
<style>
/* headings: Montserrat light, tight like the slides */
h1, h2, h3 {{ letter-spacing: -0.02em; }}
[data-testid="stMain"] h1 {{ font-weight: 300; }}

/* bordered containers (metric tiles, forms) become cream cards */
[data-testid="stMain"] [data-testid="stVerticalBlock"][class*="st-key-tile"],
[data-testid="stMain"] [data-testid="stForm"] {{
    background: {CREAM};
    border: none;
    border-radius: 28px;
}}
[data-testid="stMain"] [data-testid="stVerticalBlock"][class*="st-key-tile-0"] {{ background: {LIME}; }}

/* metric numbers in Montserrat light */
[data-testid="stMetricValue"] {{
    font-family: Montserrat, sans-serif;
    font-weight: 300;
    letter-spacing: -0.02em;
}}
[data-testid="stMetricLabel"] p {{ font-weight: 500; color: {SOFT}; }}

/* primary buttons: lime with ink text, in the page and in the sidebar */
button[data-testid^="stBaseButton-primary"] {{
    background: {LIME};
    border-color: {LIME};
    color: {INK};
    font-weight: 600;
}}
button[data-testid^="stBaseButton-primary"]:hover,
button[data-testid^="stBaseButton-primary"]:focus:not(:active) {{
    background: {LIME_DARK};
    border-color: {LIME_DARK};
    color: {INK};
}}

/* sidebar time-window switch: the chosen option in lime with ink text */
[data-testid="stSidebar"] button[data-testid$="segmented_controlActive"],
[data-testid="stSidebar"] button[role="radio"][aria-checked="true"] {{
    background: {LIME};
    border-color: {LIME};
}}
[data-testid="stSidebar"] button[data-testid$="segmented_controlActive"] *,
[data-testid="stSidebar"] button[role="radio"][aria-checked="true"] * {{ color: {INK}; }}

/* page header */
.lr-header {{ display: flex; align-items: flex-end; justify-content: space-between; gap: 24px;
             flex-wrap: wrap; padding-bottom: 18px; margin-bottom: 8px; border-bottom: 2px solid {INK}; }}
.lr-header h1 {{ font-family: Montserrat, sans-serif; font-weight: 300; font-size: clamp(2rem, 4vw, 3.2rem);
                line-height: 1.05; letter-spacing: -0.03em; margin: 0; padding: 0; color: {INK}; }}
.lr-pills {{ display: flex; gap: 8px; flex-wrap: wrap; }}
.lr-pill {{ display: inline-block; font-size: 0.85rem; font-weight: 500; padding: 4px 14px;
           border: 1.5px solid {INK}; border-radius: 999px; color: {INK}; white-space: nowrap; }}
.lr-pill.lime {{ background: {LIME}; border-color: {LIME}; }}
</style>
"""

LOGIN_CSS = f"""
<style>
/* the login screen has no sidebar */
[data-testid="stSidebar"], [data-testid="stSidebarCollapsedControl"],
[data-testid="stExpandSidebarButton"] {{ display: none; }}
[data-testid="stHeader"] {{ background: transparent; }}
[data-testid="stMain"] .block-container {{ padding-top: 12vh; max-width: 1100px; }}

.lr-hero {{ background: {INK}; color: {ON_INK}; border-radius: 36px; padding: 40px 40px 32px;
           min-height: 440px; display: flex; flex-direction: column; justify-content: space-between;
           box-sizing: border-box; }}
.lr-hero .lr-pill {{ border-color: {ON_INK}; color: {ON_INK}; }}
.lr-hero .lr-pill.lime {{ background: {LIME}; border-color: {LIME}; color: {INK}; }}
.lr-hero h1 {{ font-family: Montserrat, sans-serif; font-weight: 300; font-size: clamp(2.2rem, 4.5vw, 3.6rem);
              line-height: 1.02; letter-spacing: -0.035em; color: {ON_INK}; margin: 28px 0 12px; padding: 0; }}
.lr-hero p {{ color: {ON_INK_SOFT}; font-size: 1.05rem; line-height: 1.5; margin: 0; max-width: 30ch; }}
.lr-hero img {{ display: block; width: 100%; height: auto; margin-top: 24px; }}
@media (max-width: 640px) {{ .lr-hero {{ min-height: 0; }} }}

.lr-signin h2 {{ font-family: Montserrat, sans-serif; font-weight: 300; font-size: 2rem; letter-spacing: -0.02em;
                margin: 0 0 4px; padding: 0; color: {INK}; }}
.lr-signin p {{ color: {SOFT}; margin: 0 0 8px; }}
.lr-note {{ display: flex; gap: 8px; align-items: center; color: {MUTE}; font-size: 0.85rem; margin-top: 4px; }}
.lr-note b {{ font-weight: 500; color: {SOFT}; }}

[data-testid="stMain"] [data-testid="stForm"] {{ padding: 28px; }}
</style>
"""

# a lime "line" for the robot to follow, with the robot as a dot on it
TRACK_SVG = f"""
<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 400 110">
  <path d="M8 86 C 70 86, 80 24, 150 24 S 230 92, 290 70 S 360 18, 392 30"
        fill="none" stroke="{LIME}" stroke-width="6" stroke-linecap="round"/>
  <circle cx="290" cy="70" r="11" fill="{PAPER}" stroke="{INK}" stroke-width="3"/>
</svg>
"""
TRACK_IMG = 'data:image/svg+xml;base64,' + base64.b64encode(TRACK_SVG.strip().encode()).decode()


def apply():
    """Adds the shared styles. Call once, right after st.set_page_config."""
    st.html(CSS)


def header(title, *pills):
    """Page title with a bottom rule and pill tags on the right, like the slide headers."""
    tags = ''.join(f'<span class="lr-pill{" lime" if i == 0 else ""}">{p}</span>' for i, p in enumerate(pills))
    st.html(f'<div class="lr-header"><h1>{title}</h1><div class="lr-pills">{tags}</div></div>')


def login_layout():
    """Draws the login screen's left panel and returns the right-hand column for the sign-in form."""
    st.html(LOGIN_CSS)
    hero, form = st.columns([1.15, 1], gap='large', vertical_alignment='center')
    with hero:
        st.html(
            '<div class="lr-hero"><div>'
            '<div class="lr-pills"><span class="lr-pill lime">AIoT</span>'
            '<span class="lr-pill">Edge · ROS 2</span><span class="lr-pill">MQTT / TLS</span></div>'
            '<h1>Line robot<br>dashboard</h1>'
            '<p>Live telemetry from the line-following robot: speed, steering, line tracking and path.</p>'
            f'</div><img alt="" src="{TRACK_IMG}"></div>')
    with form:
        st.html('<div class="lr-signin"><h2>Sign in</h2><p>Enter the dashboard password to continue.</p></div>')
    return form


def login_note():
    st.html('<div class="lr-note">🔒 <span>Checked against a salted <b>PBKDF2-SHA256</b> hash; '
            'the password is never stored in clear.</span></div>')
