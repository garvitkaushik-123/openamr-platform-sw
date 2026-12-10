"""docs/safety/03_command_loss_and_stop_table.md (RC2-F11) against the files its values come from.

Pure Python: no ROS import, no node. A row of the table whose number differs from the shipped value, a row with no source,
and a firmware row that carries a number instead of "pending Evans" all fail here. Changing a timeout in a config file
without the table, or the table without the file, fails this test.
"""
import re
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[2]
DOC = REPO / 'docs' / 'safety' / '03_command_loss_and_stop_table.md'
NAV2 = yaml.safe_load((PACKAGE / 'config' / 'nav2_params.yaml').read_text(encoding='utf-8'))
MUX = yaml.safe_load((PACKAGE / 'config' / 'twist_mux.yaml').read_text(encoding='utf-8'))['twist_mux']['ros__parameters']
SIL = yaml.safe_load((REPO / 'ros2' / 'src' / 'openamrobot_sil' / 'config' / 'sil.yaml').read_text(encoding='utf-8'))
RELAY = (PACKAGE / 'openamrobot_nav2' / 'ui_cmd_vel_relay_node.py').read_text(encoding='utf-8')
GATE = (PACKAGE / 'openamrobot_nav2' / 'safety_stop_gate_node.py').read_text(encoding='utf-8')
CRASH = (PACKAGE / 'test' / 'test_gate_crash_full_chain_cmd_vel_bound.py').read_text(encoding='utf-8')

PENDING_ROWS = ('CL-14', 'CL-15', 'CL-16')
IDS = tuple(f'CL-{n:02d}' for n in range(1, 17))


def rows():
    found = {}
    for line in DOC.read_text(encoding='utf-8').splitlines():
        match = re.match(r'\| (CL-\d\d) \|', line)
        if match:
            cells = [c.strip() for c in line.strip().strip('|').split(' | ')]
            found[match.group(1)] = cells
    return found


def constant(text, name):
    match = re.search(rf'^{name}\s*=\s*([0-9.]+)', text, re.M)
    assert match, name
    return float(match.group(1))


def has(row, number, unit):
    """The row names `number` with `unit` (e.g. 0.25 s). 1.0 may be written as 1.0 or 1."""
    candidates = {str(number)}
    if float(number) == int(float(number)):
        candidates |= {str(int(number)), f'{float(number):.1f}'}
    text = row if isinstance(row, str) else ' '.join(row)
    return any(re.search(rf'(?<![0-9.]){re.escape(c)}\s*{re.escape(unit)}', text) for c in candidates)


def test_every_row_exists_and_has_a_source_and_a_value():
    table = rows()
    assert tuple(sorted(table)) == IDS
    for row_id, cells in table.items():
        assert len(cells) == 7, f'{row_id}: the table has seven columns'
        assert cells[5], f'{row_id}: a row without a value source'
        assert cells[3], f'{row_id}: a row without a value'


def test_the_firmware_rows_carry_pending_evans_and_no_invented_number():
    table = rows()
    for row_id in PENDING_ROWS:
        assert 'pending Evans' in ' '.join(table[row_id]), row_id
    for row_id in ('CL-14',):
        assert not re.search(r'[0-9]+\s*(ms|s)\b', ' '.join(table[row_id][3:5])), f'{row_id}: no number before the ruling'


def test_ui_stop_and_drive_link_values():
    table = rows()
    assert has(table['CL-01'][3], constant(GATE, 'TICK_HZ'), 'Hz') and has(table['CL-01'][3], constant(GATE, 'T_READY'), 's')
    assert has(table['CL-02'][3], constant(RELAY, 'STALE_AFTER_S'), 's') and has(table['CL-02'][3], constant(RELAY, 'FUTURE_TOLERANCE_S'), 's')


def test_mux_input_and_lock_timeouts():
    row = rows()['CL-03'][3]
    for topic in ('navigation', 'docking', 'manual', 'software_stop'):
        assert has(row, MUX['topics'][topic]['timeout'], 's'), topic
    assert has(rows()['CL-04'][3], MUX['locks']['software_stop']['timeout'], 's')
    assert MUX['locks']['software_stop']['timeout'] > 0.0, 'a lock timeout of 0 is fail-open'


def test_gate_crash_bound_and_smoother_distance_are_recomputed_from_the_config():
    table = rows()
    assert has(table['CL-05'][4], constant(CRASH, '_KILL_TO_LAST_NONZERO_BOUND_S'), 's')
    smoother = NAV2['velocity_smoother']['ros__parameters']
    value, behaviour = table['CL-06'][3], table['CL-06'][4]
    assert has(value, smoother['velocity_timeout'], 's')
    decel, angular_decel = abs(smoother['max_decel'][0]), abs(smoother['max_decel'][2])
    v, w, t = smoother['max_velocity'][0], smoother['max_velocity'][2], smoother['velocity_timeout']
    assert has(value, decel, 'm/s^2') and has(value, angular_decel, 'rad/s^2')
    assert has(behaviour, round(t * v + v * v / (2 * decel), 3), 'm'), 'the linear distance in CL-06 does not follow from the config'
    assert has(behaviour, round(t * w + w * w / (2 * angular_decel), 3), 'rad'), 'the angular distance in CL-06 does not follow from the config'


def test_controller_and_collision_monitor_values():
    table = rows()
    controller = NAV2['controller_server']['ros__parameters']
    assert has(table['CL-07'][3], controller['controller_frequency'], 'Hz')
    assert has(table['CL-07'][3], controller['failure_tolerance'], 's')
    assert '0.30 s' in table['CL-07'][3] and controller['costmap_update_timeout'] == 0.30
    monitor = NAV2['collision_monitor']['ros__parameters']
    assert has(table['CL-08'][3], monitor['source_timeout'], 's')
    assert has(table['CL-09'][3], monitor['FootprintApproach']['time_before_collision'], 's')
    assert has(table['CL-09'][3], monitor['FootprintApproach']['simulation_time_step'], 's')
    assert monitor['FootprintApproach']['action_type'] in table['CL-09'][3]
    assert has(table['CL-10'][3], monitor['stop_pub_timeout'], 's')


def test_simulated_base_values_are_the_sil_proposals_and_say_so():
    row = rows()['CL-12']
    assert has(row[3], SIL['drive']['heartbeat_ms'], 'ms') and has(row[3], SIL['drive']['link_loss_ms'], 'ms')
    assert 'not bench-validated' in ' '.join(row)


def test_no_latency_is_claimed_without_a_measurement():
    text = DOC.read_text(encoding='utf-8')
    assert 'Latency in this table is computed from configured values or bounded by a named test' in text
    assert 'not measured in this change' in text, 'the open acceptance item must stay visible until a run is recorded'
    assert 'not a safety function' in text
