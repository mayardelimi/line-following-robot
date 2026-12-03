"""Live Streamlit dashboard for the line-following robot. Start it with ./run.sh

Three data sources, picked in the sidebar:
  Edge (ROS 2)       the simulation's ROS topics, on the same machine
  Cloud (MQTT/TLS)   the telemetry the robot sends to the cloud broker (robot -> MQTT/TLS -> cloud -> here)
  Cloud (ThingSpeak) the records stored in the ThingSpeak channel
"""
import os
import time
from collections import Counter

import altair as alt
import pandas as pd
import streamlit as st

import auth
import theme
from cloud_source import CloudSource, fetch_thingspeak, thingspeak_settings
from robot_state import COLUMNS, HISTORY_SECONDS, image_to_rgb
from telemetry_core import load_env_file, setting
from track_control import TrackError, current_track, load_tracks, switch_track

try:                                        # the cloud views work without ROS installed
    from ros_source import TOPICS, RosSource
    ROS_ERROR = None
except ImportError as exc:
    TOPICS, RosSource, ROS_ERROR = {}, None, exc

load_env_file()
SOURCES = ['Edge (ROS 2)', 'Cloud (MQTT/TLS)', 'Cloud (ThingSpeak)']

# chart colours from the presentation palette (measured = ink, commanded = olive, dashed)
PALETTE = {'light': theme.CHART, 'dark': theme.CHART}
WINDOWS = {'30s': 30, '1m': 60, '5m': 300, '10m': HISTORY_SECONDS}
CONTROLLERS = {'cnn_follower': 'CNN', 'pid_follower': 'PID'}

st.set_page_config(page_title='Line robot dashboard', page_icon=':material/monitoring:', layout='wide')
theme.apply()


@st.cache_resource(show_spinner='Connecting to ROS 2...')
def ros_source():
    return RosSource()                      # one node per server, shared by every browser tab


@st.cache_resource(show_spinner='Connecting to the cloud broker...')
def cloud_source():
    return CloudSource()                    # one MQTT subscription per server


@st.cache_data(ttl=15, show_spinner=False)
def thingspeak_rows(channel_id, read_key):
    return fetch_thingspeak(channel_id, read_key)


def colors():
    return PALETTE['dark' if st.context.theme.type == 'dark' else 'light']


def fmt(value):
    return '—' if value is None else f'{value:.2f}'


# ----------------------------------------------------------------------- charts
def time_chart(frame, series, y_title, window_s):
    """Line chart over time with a crosshair that reads out every series at once.

    series : list of (column, label, palette key)
    """
    palette = colors()
    labels = [label for _, label, _ in series]
    wide = frame[['t'] + [column for column, _, _ in series]].rename(
        columns={column: label for column, label, _ in series})
    long = wide.melt('t', var_name='series', value_name='value')

    x = alt.X('t:Q', title='time (s, 0 = now)', scale=alt.Scale(domain=[-window_s, 0], nice=False),
              axis=alt.Axis(tickCount=6))
    color = alt.Color('series:N', title=None,
                      scale=alt.Scale(domain=labels, range=[palette[key] for _, _, key in series]),
                      legend=alt.Legend(orient='top') if len(series) > 1 else None)
    dash = alt.StrokeDash('series:N', legend=None, scale=alt.Scale(
        domain=labels, range=[[6, 4] if key == 'commanded' else [1, 0] for _, _, key in series]))
    lines = alt.Chart(long).mark_line(strokeWidth=2.5, clip=True).encode(
        x=x, y=alt.Y('value:Q', title=y_title), color=color, strokeDash=dash)

    nearest = alt.selection_point(fields=['t'], nearest=True, on='pointerover', empty=False, clear='pointerout')
    crosshair = alt.Chart(wide).mark_rule(color=theme.MUTE, strokeWidth=1).encode(
        x=x,
        opacity=alt.condition(nearest, alt.value(1), alt.value(0)),
        tooltip=[alt.Tooltip('t:Q', title='seconds ago', format='.1f')]
        + [alt.Tooltip(f'{label}:Q', format='.3f') for label in labels],
    ).add_params(nearest)
    return (lines + crosshair).properties(height=240, padding={'left': 5, 'top': 5, 'right': 12, 'bottom': 5})


def path_chart(frame):
    """Odometry track with equal x/y scale, so corners keep their real shape."""
    path = frame.dropna(subset=['x', 'y']).copy()
    path['order'] = range(len(path))
    span = max(path['x'].max() - path['x'].min(), path['y'].max() - path['y'].min(), 1.0) * 1.1

    def axis(column, title):
        middle = (path[column].max() + path[column].min()) / 2
        scale = alt.Scale(domain=[middle - span / 2, middle + span / 2], nice=False, zero=False)
        return alt.X(f'{column}:Q', title=title, scale=scale) if column == 'x' \
            else alt.Y(f'{column}:Q', title=title, scale=scale)

    tooltip = [alt.Tooltip('x:Q', format='.2f'), alt.Tooltip('y:Q', format='.2f'),
               alt.Tooltip('t:Q', title='seconds ago', format='.1f')]
    base = alt.Chart(path).encode(x=axis('x', 'x (m)'), y=axis('y', 'y (m)'), tooltip=tooltip)
    color = colors()['measured']
    track = base.mark_line(color=color, strokeWidth=2, clip=True).encode(order='order:Q')
    here = alt.Chart(path.tail(1)).mark_point(filled=True, size=140, color=color, opacity=1).encode(
        x=axis('x', 'x (m)'), y=axis('y', 'y (m)'), tooltip=tooltip)
    return (track + here).properties(width=360, height=360)


# --------------------------------------------------------------------- sections
def alerts(sources):
    cmd_publishers = sources['cmd']['publishers']
    if len(cmd_publishers) > 1:
        names = ', '.join(f'{name} ×{count}' for name, count in Counter(cmd_publishers).items())
        st.error(f'{len(cmd_publishers)} nodes are publishing /cmd_vel ({names}). They fight over the robot; '
                 'stop the leftover processes from earlier launches.', icon=':material/error:')

    silent = [TOPICS[name][0] for name in ('odom', 'cmd', 'camera') if sources[name]['value'] is None]
    if len(silent) == 3:
        st.warning('No live data. Start the simulation: '
                   '`ros2 launch line_maze_solver maze_bot_launch.py`. '
                   'If it is already running, check that this dashboard uses the same `ROS_DOMAIN_ID`.',
                   icon=':material/warning:')
    elif silent:
        st.warning(f'Not receiving: {", ".join(silent)}', icon=':material/warning:')


def tiles(sources):
    odom = sources['odom']['value'] or {}
    cmd = sources['cmd']['value']
    status = sources['status']['value']

    mode, mode_note = '—', None
    if status and status.get('mode'):
        mode = str(status['mode']).upper()
    else:
        found = sorted({CONTROLLERS[n] for n in sources['cmd']['publishers'] if n in CONTROLLERS})
        if found:
            mode, mode_note = ' + '.join(found), 'from the /cmd_vel publisher'

    if status is None:
        line, line_note = 'Not reported', 'no controller/status message'
    elif status.get('line_lost'):
        line, line_note = ':material/error: Lost', f'{status.get("lost_frames", 0)} frames'
    else:
        line, line_note = ':material/check_circle: Tracking', None

    if cmd is None:
        motion = None
    elif cmd['speed'] == 0 and cmd['turn_rate'] == 0:
        motion = 'commanding stop'
    else:
        motion = 'commanding drive'

    controller_note = ' · '.join(filter(None, (motion, mode_note))) or None
    values = (
        ('Speed (m/s)', fmt(odom.get('speed')),
         None if cmd is None else f'commanded {cmd["speed"]:.2f}'),
        ('Turn rate (rad/s)', fmt(odom.get('turn_rate')),
         None if cmd is None else f'commanded {cmd["turn_rate"]:.2f}'),
        ('Line', line, line_note),
        ('Controller', mode, controller_note),
    )
    for i, (column, (label, value, note)) in enumerate(zip(st.columns(len(values)), values)):
        with column.container(border=True, height=150, key=f'tile-{i}'):
            st.metric(label, value)
            if note:
                st.caption(note)


def camera_panel(sources, view):
    source = 'overlay' if view == 'Controller overlay' else 'camera'
    message = sources[source]['value']
    if message is None:
        st.info(f'No recent image on {TOPICS[source][0]}', icon=':material/videocam_off:')
        return
    try:
        image = image_to_rgb(message.data, message.height, message.width, message.step, message.encoding)
    except ValueError as exc:
        st.error(str(exc), icon=':material/error:')
        return
    st.image(image, width='stretch', output_format='JPEG')


def topic_table(sources):
    rows = [{
        'Topic': TOPICS[name][0],
        'State': 'live' if info['value'] is not None else ('never received' if info['age'] is None else 'stale'),
        'Received (Hz)': round(info['rate'], 1),
        'Last message (s ago)': None if info['age'] is None else round(info['age'], 1),
        'Publishers': ', '.join(info['publishers']) or 'none',
    } for name, info in sources.items()]
    st.dataframe(pd.DataFrame(rows), hide_index=True, width='stretch')


def render(window_s, view, paused):
    source = ros_source()
    if not source.alive:
        st.error('The ROS thread has stopped. Restart the dashboard.', icon=':material/error:')
        return
    if not paused or 'frozen' not in st.session_state:
        st.session_state.frozen = source.state.snapshot(HISTORY_SECONDS)
    snapshot = st.session_state.frozen
    sources = snapshot['sources']
    frame = pd.DataFrame(snapshot['history'], columns=COLUMNS).astype(float)
    shown = frame[frame['t'] >= -window_s]

    if paused:
        st.info('Paused: the page shows the moment you paused. The robot is not affected.',
                icon=':material/pause_circle:')
    alerts(sources)
    tiles(sources)

    camera_column, path_column = st.columns([3, 2])
    with camera_column:
        st.subheader('Camera')
        camera_panel(sources, view)
    with path_column:
        st.subheader('Path (odometry)')
        if shown[['x', 'y']].dropna().empty:
            st.info('No odometry in this time window', icon=':material/route:')
        else:
            st.altair_chart(path_chart(shown), width='content')

    if shown.empty:
        st.info('Charts appear once data arrives.', icon=':material/show_chart:')
    else:
        left, right = st.columns(2)
        with left:
            st.subheader('Speed')
            st.altair_chart(time_chart(shown, [('speed', 'measured', 'measured'),
                                               ('cmd_speed', 'commanded', 'commanded')], 'm/s', window_s),
                            width='stretch')
        with right:
            st.subheader('Turn rate')
            st.altair_chart(time_chart(shown, [('turn_rate', 'measured', 'measured'),
                                               ('cmd_turn_rate', 'commanded', 'commanded')], 'rad/s', window_s),
                            width='stretch')
        if shown['line_error'].notna().any():
            st.subheader('Line error')
            st.caption('Offset of the line from the image centre: −1 is far left, +1 is far right.')
            st.altair_chart(time_chart(shown, [('line_error', 'line error', 'measured')], 'offset', window_s),
                            width='stretch')

    st.subheader('Topics')
    topic_table(sources)
    st.caption('“Received” is what reaches the dashboard. Large images can be dropped on the way, '
               'so their rate may be lower than the camera publishes.')
    with st.expander('Data table'):
        st.dataframe(shown.iloc[::-1], hide_index=True, width='stretch')
        st.download_button('Download CSV', shown.to_csv(index=False), 'telemetry.csv', 'text/csv',
                           on_click='ignore')


def clear_history():
    ros_source().state.clear_history()
    st.session_state.pop('frozen', None)


def track_picker():
    """Sidebar control that swaps the track in the running simulation."""
    st.header('Track')
    names = list(load_tracks())
    current = current_track()
    choice = st.selectbox('Track', names, index=names.index(current) if current else 0,
                          label_visibility='collapsed')
    if st.button('Apply track', type='primary', width='stretch',
                 help='Changes the floor and moves the robot to the start. Affects the running simulation.'):
        try:
            with st.spinner(f'Loading {choice}...'):
                switch_track(choice)
        except TrackError as exc:
            st.error(str(exc), icon=':material/error:')
        else:
            current = choice
            clear_history()
            st.success(f'Now on {choice}', icon=':material/check_circle:')
    st.caption(f'In the simulation: **{current}**' if current else 'No running simulation found.')


# ------------------------------------------------------------------ cloud views
def cloud_frame(history):
    """MQTT records -> the same columns as the ROS history, t = seconds before now (arrival time)."""
    now = time.time()
    rows = [(arrived - now, p.get('linear_speed'), p.get('cmd_linear'), p.get('turn_rate'),
             p.get('cmd_angular'), p.get('line_error'), p.get('x'), p.get('y')) for arrived, p in history]
    return pd.DataFrame(rows, columns=COLUMNS).astype(float)


def cloud_tiles(last, arrived, robots):
    online = [name for name, state in robots.items() if state == 'online']
    latency = arrived - last['ts']
    line = ':material/error: Lost' if last.get('line_lost') else ':material/check_circle: OK'
    values = (
        ('Speed (m/s)', fmt(last.get('linear_speed')), f'commanded {fmt(last.get("cmd_linear"))}'),
        ('Turn rate (rad/s)', fmt(last.get('turn_rate')), f'commanded {fmt(last.get("cmd_angular"))}'),
        ('Line', line, f'{last.get("lost_frames", 0)} frames lost' if last.get('line_lost') else None),
        ('Controller', str(last.get('mode', '—')).upper(), last.get('robot_id')),
        ('Robot → cloud → here', f'{latency * 1000:.0f} ms',
         f'robot {"online" if online else "offline"} · {time.time() - arrived:.0f} s since last record'),
    )
    for i, (column, (label, value, note)) in enumerate(zip(st.columns(len(values)), values)):
        with column.container(border=True, height=150, key=f'tile-{i}'):
            st.metric(label, value)
            if note:
                st.caption(note)


def render_cloud(window_s, paused):
    try:
        source = cloud_source()
    except Exception as exc:                # e.g. paho-mqtt missing, bad CA file
        st.error(f'Cannot start the MQTT client: {exc}', icon=':material/error:')
        return
    settings = source.settings
    if not paused or 'cloud_frozen' not in st.session_state:
        st.session_state.cloud_frozen = source.snapshot()
    snap = st.session_state.cloud_frozen

    st.caption(f"Broker `{settings['host']}:{settings['port']}` · TLS {'on' if settings['use_tls'] else '**off**'}"
               f" · topic `{source.telemetry_filter}`")
    if snap['error']:
        st.error(snap['error'], icon=':material/lock:')
    elif not snap['connected']:
        st.warning('Not connected to the broker yet. Check MQTT_HOST / MQTT_PORT in .env (see readme.md).',
                   icon=':material/cloud_off:')
    if not snap['history']:
        st.info('No telemetry received from the cloud yet. Start the simulation with the same .env.',
                icon=':material/cloud_sync:')
        return

    arrived, last = snap['history'][-1]
    cloud_tiles(last, arrived, snap['robots'])
    frame = cloud_frame(snap['history'])
    shown = frame[frame['t'] >= -window_s]
    if shown.empty:
        st.info('No record in this time window.', icon=':material/show_chart:')
        return
    left, right = st.columns(2)
    with left:
        st.subheader('Speed')
        st.altair_chart(time_chart(shown, [('speed', 'measured', 'measured'),
                                           ('cmd_speed', 'commanded', 'commanded')], 'm/s', window_s),
                        width='stretch')
    with right:
        st.subheader('Turn rate')
        st.altair_chart(time_chart(shown, [('turn_rate', 'measured', 'measured'),
                                           ('cmd_turn_rate', 'commanded', 'commanded')], 'rad/s', window_s),
                        width='stretch')
    if shown[['x', 'y']].dropna().shape[0]:
        st.subheader('Path (from the cloud records)')
        st.altair_chart(path_chart(shown), width='content')
    with st.expander('Last record (raw JSON as received)'):
        st.json(last)


def render_thingspeak():
    config = thingspeak_settings()
    if not config['channel_id']:
        st.info('Fill in THINGSPEAK_CHANNEL_ID (and THINGSPEAK_READ_API_KEY for a private channel) in .env, '
                'then restart the dashboard. See readme.md.', icon=':material/key:')
        return
    try:
        rows = thingspeak_rows(config['channel_id'], config['read_key'])
    except Exception as exc:
        st.error(f'Cannot read ThingSpeak: {exc}', icon=':material/cloud_off:')
        return
    st.caption(f"Channel {config['channel_id']} · HTTPS · {len(rows)} records · refreshed every 15 s "
               '(the robot uploads at most every 15 s)')
    if not rows:
        st.info('The channel has no records yet.', icon=':material/cloud_sync:')
        return
    frame = pd.DataFrame(rows)
    frame['created_at'] = pd.to_datetime(frame['created_at'])
    last = rows[-1]
    values = (('Speed (m/s)', fmt(last['linear_speed'])), ('Turn rate (rad/s)', fmt(last['turn_rate'])),
              ('Line', 'Lost' if last['line_lost'] else 'Tracking'), ('Controller', str(last['mode']).upper()),
              ('Last upload', str(last['created_at']).replace('T', ' ').replace('Z', ' UTC')))
    for i, (column, (label, value)) in enumerate(zip(st.columns(len(values)), values)):
        with column.container(border=True, key=f'tile-{i}'):
            st.metric(label, value)
    palette = colors()
    for title, series, unit in (('Speed', [('linear_speed', 'measured', 'measured'),
                                           ('cmd_linear', 'commanded', 'commanded')], 'm/s'),
                                ('Turn rate', [('turn_rate', 'measured', 'measured'),
                                               ('cmd_angular', 'commanded', 'commanded')], 'rad/s'),
                                ('Line lost', [('line_lost', 'line lost (1 = yes)', 'measured')], '')):
        long = frame[['created_at'] + [c for c, _, _ in series]].rename(
            columns={c: label for c, label, _ in series}).melt('created_at', var_name='series')
        labels = [label for _, label, _ in series]
        st.subheader(title)
        st.altair_chart(alt.Chart(long).mark_line(strokeWidth=2, interpolate='step-after' if not unit else 'linear')
                        .encode(x=alt.X('created_at:T', title='time'), y=alt.Y('value:Q', title=unit or None),
                                color=alt.Color('series:N', title=None, legend=alt.Legend(orient='top'),
                                                scale=alt.Scale(domain=labels,
                                                                range=[palette[k] for _, _, k in series])),
                                tooltip=['created_at:T', 'series:N', alt.Tooltip('value:Q', format='.3f')])
                        .properties(height=220), width='stretch')
    with st.expander('Records'):
        st.dataframe(frame.iloc[::-1], hide_index=True, width='stretch')


# ------------------------------------------------------------------------ login
def login_gate():
    """Stops the page until the right password is entered, if a dashboard password is configured."""
    stored, plain = setting('DASHBOARD_PASSWORD_HASH'), setting('DASHBOARD_PASSWORD')
    if not (stored or plain) or st.session_state.get('logged_in'):
        return
    form_column = theme.login_layout()
    with form_column, st.form('login'):
        password = st.text_input('Password', type='password')
        if st.form_submit_button('Sign in', type='primary', width='stretch'):
            if auth.check(password, stored, plain):
                st.session_state.logged_in = True
                st.rerun()
            time.sleep(1.0)                 # slows down password guessing
            st.error('Wrong password', icon=':material/lock:')
    with form_column:
        theme.login_note()
    st.stop()


# ------------------------------------------------------------------------- page
login_gate()
theme.header('Line robot dashboard', 'AIoT', 'Live telemetry')

with st.sidebar:
    available = SOURCES if RosSource else SOURCES[1:]
    data_source = st.radio('Data source', available,
                           help='Edge reads ROS directly. Cloud shows what reached the cloud broker / ThingSpeak.')
    if RosSource is None:
        st.caption(f'Edge view off: ROS 2 not found ({ROS_ERROR}).')
    if data_source == SOURCES[0]:
        track_picker()
    st.header('View')
    window = st.segmented_control('Time window', list(WINDOWS), default='1m', required=True)
    if data_source == SOURCES[0]:
        camera_view = st.radio('Camera image', ['Controller overlay', 'Raw camera'])
    refresh = st.select_slider('Refresh every', [0.2, 0.5, 1.0, 2.0], value=0.5, format_func=lambda s: f'{s} s')
    pause = st.toggle('Pause')
    if data_source == SOURCES[0] and st.button('Clear history', help='Also clears it for other open tabs'):
        clear_history()
    if st.session_state.get('logged_in') and st.button('Sign out'):
        st.session_state.clear()
        st.rerun()

if data_source == SOURCES[0]:
    st.caption(f'Edge · ROS_DOMAIN_ID {os.environ.get("ROS_DOMAIN_ID", "0")} · it never sends drive commands')
    st.fragment(render, run_every=None if pause else refresh)(WINDOWS[window], camera_view, pause)
elif data_source == SOURCES[1]:
    st.fragment(render_cloud, run_every=None if pause else refresh)(WINDOWS[window], pause)
else:
    st.fragment(render_thingspeak, run_every=None if pause else 15)()
