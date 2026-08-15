# Roadmap / current status

Living status doc — not architecture reference (that's [CLAUDE.md](CLAUDE.md)). Update this as
work actually lands; keep it honest about what's done vs. planned, same convention as
CLAUDE.md's "Known rough edges".

## Team / environment context

- Shared dev server: `89.47.113.147` (Ubuntu 22.04, ROS 2 Humble, PX4-Autopilot, Gazebo
  Harmonic all pre-provisioned). A teammate actively develops there through the GCS web UI /
  XRDP desktop — **don't touch their live session or restart running nodes without checking
  first.** Do our own testing on the same box carefully (separate terminal, avoid killing
  shared processes), or coordinate a time window.
- **Process gap to fix before layering more work**: `/root/ros2_ws` on that server is **not
  git-tracked** — it's a manually-copied workspace, disconnected from this repo's GitHub
  history. Right now the only safe way to change something there is a small, targeted,
  manually-verified patch (what we've done so far for the security fixes). Before doing
  anything bigger, agree on turning it into a real `git clone` of this repo (backup the
  current tree first, since it may contain teammate work not yet reflected here) so changes
  stop drifting silently in both directions.
- GCS web UI (camera feed, telemetry, map, AI Mission Commander chat) is loopback-only by
  design (see CLAUDE.md, "GCS web dashboard"). Reach it from your own machine via SSH local
  port forward, never by opening the port:
  ```bash
  ssh -L 8000:127.0.0.1:8000 root@89.47.113.147
  ```
  then open `http://localhost:8000/static/index.html` locally. (If port 8000 is already busy
  on your machine, forward to a different local port, e.g. `-L 8001:127.0.0.1:8000` and open
  `localhost:8001` instead.)

## Goal

Give the drone(s) mission instructions **both manually (typed free text) and via an LLM**,
across both flight stacks, with room to grow into object detection / object tracking /
autonomous navigation without reworking the planner (see `mission_planner/README.md`).

## Done

- [x] `mission_planner/` subsystem: plan schema, `MissionPlanner`, `PlanExecutor` (handler
      registry, OCP), `RuleBasedLLMProvider` (deterministic TR/EN interpreter — no real LLM
      vendor chosen yet, on purpose), rclpy-free unit tests.
- [x] Wired into the **MAVROS stack** only so far: `gcs_server_node.py`'s chat now
      understands free-text TAKEOFF/LAND/GOTO/SCAN/TRACK/KAMIKAZE in Turkish or English.
- [x] Security pass on the shared server: GCS now binds loopback-only by default
      (`GCS_HOST`/`GCS_PORT` env override), `ufw` enabled + persisted (only 22/3389 open, plus
      10317:10318/udp for Gazebo Transport sim discovery — opening ufw broke local Gazebo
      world discovery until this was added), `fail2ban` installed for sshd (was seeing
      thousands of brute-force attempts/day).
- [x] `launch_gz_harmonic_swarm.sh` now defaults to `HEADLESS=1` (Gazebo's 3D GUI client was
      costing a full CPU core for a window nobody was watching); `SHOW_GUI=1` opts back in.
- [x] **Map-based mission assignment, Phase 0 (foundation)**: a new `NAV_TO_POINT` instruction
      type (absolute local-frame point, vs. `GOTO`'s relative offset) plus
      `mission_planner/manual_plan.py` — a second, LLM-free way to produce a `MissionPlan`
      directly from a list of `{x, y, z}` points (a multi-point route is just several
      `NAV_TO_POINT` instructions in one plan, no new "route" concept needed). Wired into the
      GCS web map: a "Haritadan Görev Ata" toggle lets the operator click points on the map,
      which get sent as a `waypoint_mission` WS message and executed through the exact same
      `PlanExecutor`/`DroneCommandPort` pipeline chat commands use. This is what keeps manual
      (map) control available as its own independent path regardless of which `LLMProvider`
      (or none) the chat side is using.
- [x] **Bridge `mission_planner` to the PX4-native swarm stack — narrow first cut.**
      `mpc_python_node.py` gained two new subscriptions (`uav/mission_mode`,
      `uav/gcs_waypoint`, namespaced per-drone same as its existing `yolo_target`
      subscription) and now re-evaluates its `FLY`-state target every tick via the new
      pure `mission_planner/fly_target.select_fly_target()` (unit tested, staleness-checked)
      instead of only once at the `TAKEOFF → FLY` transition — **purely additive, zero lines
      removed**, confirmed by diff; the teammate's in-progress arm/offboard/`_cmd_counter`
      tuning in the `INIT`/`TAKEOFF` states was not touched at all. New
      `mission_planner/ros_bridge_px4_native.py` (`Px4NativeCommandAdapter`) is the
      `DroneCommandPort` for this stack, selected via `UAV_STACK=px4_native` (env, set by
      `swarm_launch.py`; `uav_mpc_launch.py`/MAVROS default is unaffected).
      `NAV_TO_POINT` **and** `GOTO` (relative, e.g. "10 metre ileri git") both work now:
      `mpc_python_node.py` also republishes its own position (`uav/local_position`,
      NED->ENU converted, purely additive again) so `Px4NativeCommandAdapter.
      get_local_position()` has a real source instead of a placeholder. **Deliberately
      still narrow**: the swarm already arms/takes off on its own, so `TAKEOFF`/`LAND`/
      `arm` stay logged no-ops, not silently-broken; only one drone (`UAV_TARGET_NS`,
      default `px4_1`) receives commands, no multi-drone selection yet.
      **Not yet verified against a real running drone** — built and unit-tested locally,
      the Ubuntu server was out of scope this pass; see "Not done yet" below.

## Not done yet — next steps, roughly in order

1. **Fix the git-tracking gap above** before anything else — otherwise further server-side
   work risks clobbering or losing the teammate's in-progress autonomy work.
2. **Verify the PX4-native bridge (just built) against the real running swarm.** Needs the
   shared server + teammate coordination (see "Team / environment context" above): sync this
   code over, send a `NAV_TO_POINT` from the map, tail `mpc_python_node.py`'s log for the
   target it picked, confirm the drone's odometry actually moves toward it. Then widen scope:
   multi-drone target selection, `TAKEOFF`/`LAND` equivalents if still wanted once the
   teammate's autonomy work has landed.
3. **Reserved instruction types** (`DETECT_OBJECT`, `FOLLOW_OBJECT`, `AUTONOMOUS_NAV` —
   schema-ready, executor currently raises `UnsupportedInstructionError`): implement real
   handlers once the PX4-native autonomy work lands, reusing `yolo_target_tracker.py`'s
   existing detection pipeline where possible instead of duplicating it.
4. **Pick and wire a real LLM provider.** Still deliberately deferred — see
   `mission_planner/README.md`, "Adding a real LLM provider". `RuleBasedLLMProvider` is the
   only one that exists today.
5. **Get the security/launch-script fixes onto the server properly** once step 1 (git) is
   sorted — right now they're only applied as manually-verified in-place patches, not through
   a real deploy/merge process.
6. **Map-based mission assignment, Phase 1 — basic task richness.** Per-point action selection
   in the map UI (not just `NAV_TO_POINT` — also "SCAN here"/"LAND here" per clicked point,
   extending the `waypoint_mission` payload with an `action` field per point; reuses
   already-implemented handlers, no new executor work). Confirm-before-execute step for
   map-drawn missions (misclicks are easy). Point reordering/undo in the UI.
7. **Map-based mission assignment, Phase 2 — LLM + map hybrid.** Chat/LLM-driven plans render
   their points on the map for operator review before executing (this is where "manual control
   stays available even when the LLM is involved" really shows — LLM proposes, map displays,
   operator can edit points before confirming). LLM can reference already-placed map points.
8. **Map-based mission assignment, Phase 3 — "extreme" scenarios.** Multi-drone assignment from
   the map (different points/routes to different drones — depends on step 2, the PX4-native
   bridging work). Geofence/no-fly polygons drawn on the map, enforced as a plan-validation
   step. Dynamic re-planning on detection events (ties to the reserved `DETECT_OBJECT`/
   `FOLLOW_OBJECT` instruction types). Autonomous route optimization (ties to reserved
   `AUTONOMOUS_NAV`).

## Verifying things still work

- `mission_planner` unit tests (local, no ROS/rclpy needed):
  ```bash
  cd src/uav_mpc_planner/scripts && python3 -m unittest discover -s mission_planner/tests -t . -v
  ```
- End-to-end (needs the shared Ubuntu server): open the GCS web UI via the SSH tunnel above
  and type a command into the AI Mission Commander chat panel.
