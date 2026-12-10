# Command loss and stop: one table across the layers

RC2-F11, version 1. Per layer: what triggers it, the timeout, what the base does, and where the value comes from.
Every value is read from a file of this repository or from a named document, never copied from memory. Values the
firmware owner has not ruled on are marked **pending Evans** and are not guessed.

This is functional behaviour of the software stack and of emulators. It is not a safety function and not safety
evidence. The hardwired E-stop chain is not in this table ([`00_safety_overview.md`](00_safety_overview.md)).
Latency in this table is computed from configured values or bounded by a named test. Where a run in simulation is still
needed, the cell says so.

## 1. The chain

```
UI Stop (software) ─▶ /safety/stop_lock_engage ─▶ safety_stop_gate_node ──────────────┐ lock + zero on cmd_vel_stop
UI drive (/ui/cmd_vel, TwistStamped) ─▶ ui_cmd_vel_relay_node ─▶ cmd_vel_joy ─┐       │
Nav2 controller / behavior_server ─▶ cmd_vel_nav ─────────────────────────────┼─▶ twist_mux ─▶ cmd_vel_mux
dock_trigger ─▶ cmd_vel_dock ─────────────────────────────────────────────────┘          │
                                                                  safety_stop_gate_node ─▶ cmd_vel_gated
                              velocity_smoother ─▶ cmd_vel_smoothed ─▶ collision_monitor ─▶ /cmd_vel
                                     simulated base (Gazebo DiffDrive, or SIL: CAN1 ZLAC emulator) / firmware
```

`twist_mux` forwards the selected input as it arrives. It publishes no zero of its own, on a timeout or when a lock
engages (`config/twist_mux.yaml`, header). A lost publisher therefore makes the chain go silent, and the first layer
that acts on silence is `velocity_smoother` (row CL-06), not the mux timeout. The mux timeouts decide which input may be
selected (CL-03).

## 2. The table

| ID | Layer | Trigger | Value | What the base does | Value source | Latency |
|---|---|---|---|---|---|---|
| CL-01 | UI Stop (software) | The UI calls `/safety/stop_lock_engage` | lock republished at 20 Hz; release refused for the first 1.0 s | One zero on `cmd_vel_gated` and `cmd_vel_stop` at engage; every goal of `navigate_to_pose`, `navigate_through_poses`, `dock_robot`, `undock_robot` cancelled, `dock_trigger` aborted; repeated each tick while locked. No automatic resume: release is a deliberate call and is refused while a goal is active or a direct input is still non-zero | `safety_stop_gate_node.py` `TICK_HZ`, `T_READY`; `docs/safety/02_limits_and_watchdog.md` section 1 | pending: simulation run (see section 4) |
| CL-02 | UI drive link | A `/ui/cmd_vel` message older than its stamp allows | 0.25 s stale, 0.01 s future tolerance | The message is dropped, not forwarded. After the link is back only messages judged fresh are forwarded; no backlog is replayed | `ui_cmd_vel_relay_node.py` `STALE_AFTER_S`, `FUTURE_TOLERANCE_S` | decision per message; no queue |
| CL-03 | twist_mux inputs | An input stops publishing | `cmd_vel_nav` 0.5 s, `cmd_vel_dock` 0.3 s, `cmd_vel_joy` 0.25 s, `cmd_vel_stop` 0.5 s | The input is no longer selectable, so a lower-priority input may take over (priority stop 255, manual 100, docking 20, Nav2 10). The mux itself publishes no zero | `config/twist_mux.yaml`; `test_cmd_vel_input_timeouts_match_twist_mux_yaml.py` | up to the input's timeout until a lower input is selected |
| CL-04 | twist_mux stop lock | The lock topic goes silent, or the mux starts without a lock message | 0.3 s lock timeout, nonzero on purpose | Fail-closed: a lock that has received nothing counts as engaged and masks every input below priority 255 | `config/twist_mux.yaml` `locks.software_stop`; `test_twist_mux_startup_and_restart.py` | 0.3 s |
| CL-05 | Stop gate lost | `safety_stop_gate_node` dies while a nonzero command flows | gate lock timeout 0.3 s | `cmd_vel_gated` goes silent, then CL-06 acts. A test requires the last nonzero `/cmd_vel` within 0.5 s of the kill | `docs/safety/02_limits_and_watchdog.md` section 1; `test_gate_crash_full_chain_cmd_vel_bound.py` `_KILL_TO_LAST_NONZERO_BOUND_S` | bound 0.5 s asserted; measured value pending a run (section 4) |
| CL-06 | Nav2 `velocity_smoother` | No command arrives on its input | `velocity_timeout` 0.3 s; `max_decel` -2.5 m/s^2 linear, -3.0 rad/s^2 angular | After 0.3 s the target is zero and the smoother ramps down at `max_decel`; it does not snap to zero. Commanded distance after a lost publisher at the 0.20 m/s limit: at most 0.3 s x 0.20 + 0.20^2 / (2 x 2.5) = 0.068 m; at 0.5 rad/s: 0.192 rad | `config/nav2_params.yaml` `velocity_smoother`; `test_velocity_smoother_publisher_loss_distance.py` (the bound is computed from the config; the test asserts the measured distance under 1.5 times it) | 0.3 s plus 0.08 s ramp, computed |
| CL-07 | Nav2 controller | The controller cannot produce a command | `controller_frequency` 20 Hz, `failure_tolerance` 0.5 s, `costmap_update_timeout` 0.30 s | The goal is aborted after the tolerance. No new command: the chain goes silent and CL-06 acts | `config/nav2_params.yaml` `controller_server` | not measured here |
| CL-08 | Nav2 `collision_monitor` | The `scan_filtered` source goes stale | `source_timeout` 1.0 s | The source is treated as stale and the monitor stops the base, as Nav2 documents it. Reference behaviour of the scene: base stops. Not verified in this repository | `config/nav2_params.yaml` `collision_monitor`; `docs/safety/01_collision_monitor.md`; `ros2/src/openamrobot_build1_scene/config/expected_reactions.yaml` `stale_sensors` (in openamr-upperbody-sw) | not measured here |
| CL-09 | Nav2 `collision_monitor` | An obstacle in the footprint approach zone | `time_before_collision` 0.8 s, `simulation_time_step` 0.1 s, action `approach` | The monitor limits the speed so the base can stop before the polygon; it is the only publisher of `/cmd_vel` | `config/nav2_params.yaml` `collision_monitor.FootprintApproach` | not measured here |
| CL-10 | collision_monitor zero hold | The monitor has issued a stop | `stop_pub_timeout` 2.0 s | The zero is published for 2.0 s after the last stop, then publishing ends | `config/nav2_params.yaml` `collision_monitor` | 2.0 s hold |
| CL-11 | Simulated base, Gazebo | `/cmd_vel` stops | no command timeout is set in the model; limits +/-0.5 and +/-1.0 m/s^2, +/-1.0 m/s and +/-2.0 rad/s in the plugin | The model sets no timeout, so the base would keep the last command unless the plugin has its own. The plugin's default is not verified here | `ros2/src/openamrobot_description/urdf/gazebo_control.xacro` | pending: check the plugin and measure (section 4) |
| CL-12 | Simulated base, SIL (CAN1) | No frame from the host client for the link-loss time | heartbeat 100 ms, link loss 250 ms (object 2000h) | The ZLAC emulator reports link lost and stops, as the drive-bus-loss reference expects. Gazebo paused longer than 1 s counts as a stall: every drive target is zero on resume and motion needs a new command | `ros2/src/openamrobot_sil/config/sil.yaml` `drive`; `docs/architecture/sil-topology.md` sections 3 and 6.3; the reaction is the reference `drive_bus_loss` of openamr-upperbody-sw (`expected_reactions.yaml`), not a measurement. **Proposed D-24 value, not bench-validated** | pending: run with `/sil/stm32/can1_silent` |
| CL-13 | Firmware, Teensy (Gate A) | No fresh `/cmd_vel` | about 200 ms command watchdog | Zeros the motors; independent of the ROS 2 stack | `docs/safety/02_limits_and_watchdog.md` section 2. Owned by `openamr-platform-fw`, value not checked against its source here | about 0.2 s |
| CL-14 | Firmware, STM32 (Gate B, Options A and B) | Command loss | **pending Evans** | **pending Evans** | no ruling yet (open item #10 and firmware tasks RC2-F02, F03, F05) | pending |
| CL-15 | ZLAC8015D link loss, real drive | Loss of the CAN1 link | 250 ms is the proposal D-24; factory value 0 means off. **pending Evans** | pending Evans | `docs/architecture/sil-topology.md` section 3. Not bench-validated | pending |
| CL-16 | Lift, CTL-017 (CAN3) | Permit stale or withdrawn, or heartbeat lost | heartbeat consumer 300 ms (v1 proposal); permit freshness 200 ms is a SIL test value. **pending Evans** | Lift halts, target dropped, no resume without a new command (emulator). Real values and reaction are firmware | `docs/architecture/sil-topology.md` section 3; `openamrobot_sil` `config/sil.yaml` `lift.permit`; scenarios in openamr-upperbody-sw `scn05`, `scn18` | emulator only |

## 3. What the table says about the whole chain

- The first layer that acts on a lost publisher is the smoother (0.3 s), so the longest software stretch of silence before
  the base receives a ramping-down command is 0.3 s (CL-06). The firmware watchdog (CL-13, about 0.2 s) then acts on
  `/cmd_vel` that no longer refreshes. The two are independent; the table does not add them, because they run in parallel
  on different signals.
- The slowest software link is the 1.0 s `source_timeout` (CL-08), for a stale scan.
- An UI Stop is the one case that does not wait for a timeout: the zero is published at the engage call (CL-01).
- ArmStatus (RC2-D04) is not in the chain yet. When it lands, base motion is gated on both arms STOWED or CARRY and OTHER
  and UNKNOWN stop the base with no automatic resume; the CARRY limits come from the SAFETY-PROPOSAL. No row exists for it
  until then.

## 4. Open items

- **Latency in simulation (acceptance item):** not measured in this change. The two tests that print a measurement
  (`test_gate_crash_full_chain_cmd_vel_bound.py` and `test_velocity_smoother_publisher_loss_distance.py`, run with `-s`)
  give CL-05 and CL-06; CL-01, CL-11 and CL-12 need a measurement of the time from the event to the first zero on `/cmd_vel`
  and on the base's wheels. Record each as a row value only with the run's SHA and the real-time factor.
- **CL-11:** check whether the Gazebo DiffDrive plugin holds the last command and, if it does, say so here.
- **CL-14, CL-15, CL-16:** wait for the rulings in open item #10. Until then no firmware value is written into this table.
- **CL-08:** confirm the stale-source behaviour with a run; today it is Nav2's documented behaviour.
- The legacy docking fallback `opennav_docking::SimpleChargingDock` publishes directly and bypasses the mux and the gate
  (#117); the table does not cover it.
