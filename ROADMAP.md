# Roadmap / current status

Living status doc — not architecture reference (that's [CLAUDE.md](CLAUDE.md)). Update this as
work actually lands; keep it honest about what's done vs. planned, same convention as
CLAUDE.md's "Known rough edges".

## Team / environment context

- **Team boundary (don't blur this):** the teammate owns PX4/infra — `deploy/*.sh`,
  `launch_gz_harmonic_swarm.sh` (they've since hardened it: a single shared Gazebo world +
  `PX4_GZ_STANDALONE=1` per instance to fix a startup race that used to spawn 4 separate
  worlds/windows), and `mpc_python_node.py`'s own control loop (state machine, arm/offboard
  sequencing, MPC solve call). **Our side is the AI/planning layer**: `mission_planner/`
  (schema, executor, LLM/rule-based interpreter, map-click plan builder) and
  `gcs_server_node.py`'s chat+map surface — the point being that a map click *or* a typed/LLM
  command both resolve to the same validated `MissionPlan`, and an adapter (`ros_bridge.py` /
  `ros_bridge_px4_native.py`) is the only thing that knows which infra it's talking to. Our
  integration points into their files stay additive/optional subscriptions
  (`uav/mission_mode`, `uav/gcs_waypoint`, `uav/local_position`) — never edits to their state
  machine or launch logic.
- Shared dev server: `89.47.113.147` (Ubuntu 22.04, ROS 2 Humble, PX4-Autopilot, Gazebo
  Harmonic all pre-provisioned). A teammate actively develops there through the GCS web UI /
  XRDP desktop — **don't touch their live session or restart running nodes without checking
  first.** Do our own testing on the same box carefully (separate terminal, avoid killing
  shared processes), or coordinate a time window.
- **Correction (Aug 16):** `/root/ros2_ws` (mentioned in older notes here) turned out to be
  **stale and abandoned** — the real, actively-used workspace is **`/root/Desktop/uav`**, a
  proper `git clone` of this repo's GitHub history, used by the teammate through their XRDP
  desktop. Ignore `/root/ros2_ws` going forward. `/root/Desktop/uav` has no working
  `git pull`/`push` yet (no GitHub credentials configured there) — until that's fixed
  (a PAT/credential helper), sync new commits over via `scp` + sha256 verification rather
  than git, and run `colcon build` directly over SSH (both confirmed to work fine).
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
- [x] **Map Phase 1 (partial) + `DETECT_OBJECT`/`SCAN_AREA` real handlers.** Each
      map-clicked point can now carry its own `action` (not just "git buraya" — "tara"/
      "in"/"takip et"/"kamikaze" per point, via a Leaflet marker popup + `manual_plan.py`'s
      `_RECOGNIZED_POINT_ACTIONS` mapping). New "🗺️ Alan Belirle" map mode draws a polygon
      + picks a detection target class (`person`/`drone`/free-text "diğer…"), sent as a new
      `area_mission` WS message → `manual_plan.build_plan_from_area()` → `[SCAN_AREA,
      DETECT_OBJECT]`. **`DETECT_OBJECT` moved from reserved to a real, working handler**:
      `target_class` is forwarded to `yolo_target_tracker.py` (new
      `uav/detect_target_class` topic + a small extensible name→COCO-id table,
      `_TARGET_CLASS_NAME_TO_COCO_ID`) — additive change, confirmed by diff (only the
      hardcoded `TARGET_CLASS_IDS` module constant became a runtime-overridable instance
      attribute; detection/EMA/`SCAN → KAMIKAZE` logic itself untouched). **`SCAN_AREA` is
      honestly partial**: the drawn polygon is transmitted for real
      (`geometry_msgs/PolygonStamped` on `uav/scan_area`) but no flight-control node on
      either stack flies a pattern bounded by it yet — that's flight-control work, out of
      our lane per "Team boundary" above; today's existing fixed-radius `SCAN` still
      engages so this isn't a regression, just an honest partial capability (reply text
      says so explicitly). **`FOLLOW_OBJECT` deliberately still reserved** — its intended
      params (`target_class` + `area_vertices`) are documented as a schema.py comment for
      whoever builds it next. Note: "drone" is not a standard COCO class — requesting it
      logs a warning and leaves detection unchanged; reliable drone-detection needs a
      custom-trained model, a product decision, not something faked here.
      **Superseded by the next bullet** -- its two separate, disconnected map paths
      (points-only, area-only) were replaced by one unified ordered mission builder.
- [x] **Rich ordered mission builder: steps, hold/scan, real area-coverage flight.**
      Replaces the previous points/area map tools with one unified, ordered list of
      mission **steps** (`GOTO_POINT` / `HOLD` / `SCAN_AREA`), each carrying real
      params instead of just a point: `GOTO_POINT` keeps the per-point action from
      before; `HOLD` is "wait here N seconds, optionally scanning for a target class"
      (real -- the drone genuinely blocks that long); `SCAN_AREA` now picks a coverage
      strategy (`perimeter` = tour the corners, `coverage` = full lawnmower sweep at a
      given row spacing), a target class, and an on-detection reaction. A new
      `mission_planner/mission_schema.py` (rich, operator-facing step vocabulary) +
      `mission_planner/mission_compiler.py` (the "PX4 doesn't understand actions, only
      commands" translator) compile each step down into the existing low-level
      `MissionPlan`/`Instruction` format unchanged -- `PlanExecutor`,
      `DroneCommandPort`, both adapters, and the chat/LLM path are untouched at that
      layer, so nothing about the "Team boundary" split above moved.
      **The actual unlock**: `SCAN_AREA` no longer just transmits a polygon -- two new
      low-level instructions, `WAYPOINT_SEQUENCE` and `HOLD`, plus a new
      `mission_planner/waypoint_follower.py` (rclpy-free, unit-tested) that
      *sequences* multiple `goto_absolute` calls with real arrival polling
      (`get_local_position()` against each point, with a per-point timeout so one
      stuck waypoint can't hang a whole mission), mean a `coverage`-pattern
      `SCAN_AREA` step now compiles into a real, flyable sequence of waypoints
      (`mission_planner/coverage_pattern.py`, pure/tested geometry: corner tour or
      boustrophedon lawnmower sweep) -- built entirely inside `mission_planner/`, zero
      changes to `mpc_python_node.py`'s state machine on either flight stack. Honestly
      still not everything: `SCAN_AREA`'s `on_detect: "KAMIKAZE"` (the default) relies
      on `yolo_target_tracker.py`'s existing SCAN->KAMIKAZE auto-escalation --
      `on_detect: "FOLLOW"` (bounded pursuit) raises a clear
      `UnsupportedMissionStepError`, same reserved status as before. (`HOLD` briefly
      had a `rotate_deg` "360 derece dön" param -- removed a pass later, see item 3b
      below, since there was no in-place-yaw primitive to back it and it wasn't worth
      keeping as an unimplemented placeholder.)
      GCS web map rebuilt to match: one ordered step-list panel (add point/area/hold
      steps from the map or an inline form, reorder up/down, edit, remove, then send
      the whole ordered mission at once) replaces the old two-separate-toggle UI; one
      `{"type": "mission", "steps": [...]}` WS message replaces the previous
      `waypoint_mission`/`area_mission` messages. `mission_planner/manual_plan.py` (the
      previous pass's points/area builder) is deleted, fully superseded.
      **Not verified against a real drone or the GCS UI end-to-end** -- built and
      unit-tested locally (`waypoint_follower`'s arrival-polling logic is tested with
      injected fake clock/sleep, not real timing); see "Not done yet" below.
- [x] **First live smoke test against the shared server's PX4 SITL swarm (Aug 16-17) —
      full end-to-end confirmation.** Synced this repo's `main` onto the server (`scp`,
      since `git pull` doesn't work there yet -- see "Process gap" correction above) and
      ran `MicroXRCEAgent` + `gcs_server_node` (`UAV_STACK=px4_native`) +
      `mpc_python_node.py` for one drone (`px4_1`; camera/YOLO deliberately skipped to
      limit memory use on an already memory-tight box). **Confirmed working for real**:
      the DDS bridge, `mpc_python_node.py`'s full self-directed
      `INIT->TAKEOFF->FLY->RETURN->LAND` cycle (real altitude climb/descent observed),
      the entire `mission_schema` -> `mission_compiler` -> `PlanExecutor` ->
      `Px4NativeCommandAdapter` chain accepting and executing a `mission` WS payload
      without error, **and** (Aug 17, after adding one log line -- see below) a specific
      `GOTO_POINT` command visibly redirecting the drone: sending `{x:25, y:21, z:6}`
      produced `mpc_python_node.py` log line `GCS target adopted: [25.0, 21.0, -6.0]`
      (z negated -- NED internally) immediately after the WS reply came back. **This is
      the first-ever confirmed live verification of the whole map/chat -> mission_planner
      -> flight-stack chain**, closing out the item that was open since the PX4-native
      bridge was first built.
      **How this got confirmed** (Aug 16's attempt via ad-hoc `rclpy` telemetry probes
      failed under server memory pressure -- DDS discovery got unreliable): added one
      small, purely-additive log line to `mpc_python_node.py`'s `FLY` state (zero lines
      removed, git-diff verified) that logs once per transition when the FLY target
      switches between the built-in demo target and an externally-commanded GCS target
      -- makes this confirmable by tailing the log (`grep "GCS target"`) instead of
      standing up a separate subscriber. Deployed the same way (scp + sha256-verify +
      `colcon build --packages-select uav_mpc_planner`).
      **Found and fixed live**: the `websockets` Python package was missing on the
      server entirely, so `gcs_server_node`'s `/ws` endpoint 404'd on every connection
      attempt regardless of any of our code -- installed via `pip3 install websockets`;
      needs adding to `deploy/06_dependencies_build.sh`'s pip install line so a fresh
      provision doesn't hit this.
      **Found and fixed live**: `GCSServerNode.telemetry`'s position fields (map dot +
      altitude) are now wired for `UAV_STACK=px4_native` too (`pose_cb` reused, now also
      subscribed to the target drone's `uav/local_position`) -- `mode`/`armed` are still
      not wired (no MAVROS-shaped state topic exists on this stack), a known remaining
      partial gap, not faked.

- [x] **Cleanup pass (Aug 17): `websockets` provisioned + `mode`/`armed` telemetry
      wired.** `deploy/06_dependencies_build.sh` now installs `fastapi`/`uvicorn`/
      `websockets` (the last was the missing piece found during the Aug 16 smoke test).
      `mpc_python_node.py` republishes a simple `"ARMED|<mission_state>"` string on
      `uav/status` (same additive pattern as `uav/local_position`, zero lines removed,
      git-diff verified); `gcs_server_node.py` consumes it via a new `status_cb()` for
      `UAV_STACK=px4_native` -- the web UI's mode/armed chips are wired the same way
      position already was. **Deployed and structurally verified** (`ros2 node info`
      confirms the subscription is correctly matched, `mpc_python_node.py`'s log
      confirms `vehicle_status_callback` is firing) but **not independently confirmed
      live through the WS telemetry channel** -- same DDS-under-memory-pressure
      unreliability as the Aug 16 attempt (628Mi free at check time). Confidence is
      still reasonably high since this mirrors the already-proven position-telemetry
      wiring exactly, but flag this honestly rather than claim a live confirmation that
      wasn't actually observed.

- [x] **First live `SCAN_AREA` test (Aug 17) — found and fixed two real bugs.** With
      `GOTO_POINT` confirmed working, tried the first-ever live `SCAN_AREA` (a 3-vertex
      `perimeter` pattern). Found two bugs, both fixed and redeployed the same session,
      user explicitly authorized editing `mpc_python_node.py`/flight-control files
      directly when justified and explained (previous "additive-only" note above was
      about *unreviewed* changes, not a blanket ban):
      1. **`SCAN_AREA` waypoints were silently ignored entirely.** `_handle_scan_area`
         sets `mission_mode="SCAN"` (not `"GOTO"`, deliberately -- so
         `yolo_target_tracker.py`'s SCAN→KAMIKAZE auto-escalation keeps working during
         the coverage flight), but `select_fly_target()` only ever honored
         `mission_mode == "GOTO"`. Fixed in `fly_target.py` (now accepts `"GOTO"` or
         `"SCAN"`) -- confirmed via the "GCS target adopted" log line firing for the
         first time on a `SCAN_AREA` send.
      2. **The adopted target expired in ~2s regardless of `per_point_timeout_s`.**
         `waypoint_follower.follow_waypoints()` published each point once via
         `goto_absolute`, then just polled for arrival -- but `mpc_python_node.py`'s
         `uav/gcs_waypoint` freshness window is ~2 seconds, so any point more than ~2s
         of flight away reverted to the default target before ever being reached.
         Fixed: `follow_waypoints()` now re-publishes the current target every
         `resend_interval_s` (default 1.0s). **Confirmed live**: a target stayed
         adopted for 92 seconds after the fix (vs. ~2s before).
      Both fixes are additive/isolated (`fly_target.py`, `waypoint_follower.py`, both
      already-tested pure modules), 138 unit tests passing, deployed via the same
      scp+build+restart flow.
      **Retried with a fresh drone instance and the improved per-point log line (see
      below) -- found a third, more fundamental issue, not a bug to just patch:**
      external overrides (`select_fly_target`) are only ever consulted inside the
      `elif self.mission_state == "FLY":` branch of `mpc_python_node.py`'s state
      machine. The node's own self-directed demo mission reaches its default target on
      its own schedule (observed anywhere from ~35s to ~150s+ after FLY starts,
      apparently load-dependent) and immediately moves to `RETURN`, at which point
      **no code path checks `mission_mode`/`gcs_waypoint` at all** -- an external
      mission sent after that point (even one already in flight, mid-`WAYPOINT_SEQUENCE`)
      has zero effect, silently. Reproduced live: a `SCAN_AREA` sent 10 seconds after
      the node logged "Target Reached! Returning home..." resulted in all 3 waypoints
      timing out (30s each) with no adoption logged at all, even with the resend fix
      from above working correctly.
      **This is a design-boundary question, not something to unilaterally patch**:
      should an external command extend/pause the self-directed mission's timing, or
      should `RETURN`/`LAND` also honor overrides, or something else? That's a real
      decision about how the autonomous demo mission and externally-commanded missions
      are meant to coexist -- flight-control territory, see "Team boundary" above.
      Needs a decision, ideally with the teammate, not a guess.

## Not done yet — next steps, roughly in order

1. **Decide (with the teammate) how external commands and the self-directed demo
   mission should coexist outside `FLY`.** The real blocker to watching a `SCAN_AREA`
   mission complete: external overrides go silently ignored once the node's own demo
   mission reaches `RETURN`/`LAND` on its own schedule (see "Done" above). Candidate
   directions -- an external command extends/holds the FLY state; `RETURN`/`LAND` also
   check `mission_mode`/`gcs_waypoint`; the demo mission is disabled entirely once any
   external command has ever been received; something else -- needs a real decision,
   not a guess made unilaterally here. `mpc_python_node.py`'s per-point log line (fires
   on every distinct FLY target now, not just the default↔external boundary) is ready
   to confirm whichever fix lands.
1b. **Properly fix git auth on the server** (GitHub PAT/credential helper) so future
   syncs don't need the scp-and-verify workaround.
2. **Multi-drone target selection, `TAKEOFF`/`LAND` equivalents** for the PX4-native
   stack, now that single-drone commanding is confirmed working end-to-end.
3. **Remaining reserved behavior**: `FOLLOW_OBJECT`/`AUTONOMOUS_NAV` (schema-ready,
   executor still raises `UnsupportedInstructionError`) and `SCAN_AREA`'s
   `on_detect: "FOLLOW"` (mission_compiler.py raises `UnsupportedMissionStepError`).
   `FOLLOW_OBJECT`'s intended params are already documented as a comment in
   `schema.py`. Needs either PX4-native autonomy work to land first, or a node-level
   design decision (reactive, like the existing `SCAN → KAMIKAZE` auto-escalation in
   `yolo_target_tracker.py`) about where "pursue, but abandon and resume scanning once the
   target leaves the area" actually lives — flight-control territory, see "Team boundary".
3b. **In-place yaw rotation during `HOLD`** ("360° dön") — deliberately **removed**
   rather than kept as a stored-but-unenforced param (was `HOLD.rotate_deg`, dropped
   the pass after it was added): not worth carrying dead weight in the schema/UI for a
   capability with no flight primitive behind it. `mpc_python_node.py` always points
   its nose along the velocity vector and has no "rotate in place" command.
   Flight-control territory, see "Team boundary" — if a real yaw-setpoint command is
   ever added there, this is a small, self-contained schema/compiler/UI addition to
   bring back, not a redesign.
3c. **Live mission progress streaming to the UI.** `WAYPOINT_SEQUENCE`/`HOLD` block until
   the whole step finishes before `handle_mission` returns its one reply, so a long
   coverage-pattern mission leaves the operator with no feedback ("Görev çalışıyor…")
   until it's entirely done. A per-waypoint-reached / per-step-started push over the
   existing `chat_reply` WS channel (or a new one) would fix this — not done yet, a
   known UX gap named honestly rather than left silent.
3d. **Chat/LLM grammar for `HOLD`/`SCAN_AREA`.** `RuleBasedLLMProvider`'s regex/keyword
   interpreter was not extended this pass to recognize "10 dakika bekle" or area/pattern
   language from free text — area definition is inherently spatial (map-only makes
   sense), but a simple "N dakika/saniye bekle" → `HOLD` recognizer would be a small,
   valuable follow-up.
4. **Pick and wire a real LLM provider.** Still deliberately deferred — see
   `mission_planner/README.md`, "Adding a real LLM provider". `RuleBasedLLMProvider` is the
   only one that exists today.
5. **Get the security/launch-script fixes onto the server properly** once git auth (item
   1 above) is sorted — right now they're synced via a manually-verified scp+build, not
   through a real deploy/merge process.
6. **Map-based mission assignment, Phase 1 — remaining basic-task-richness item.**
   Per-point action selection, and step reordering/editing/removal in the UI, are done
   (see the mission-builder bullet above). Still open: a confirm-before-execute step for
   map-drawn missions (misclicks are easy, especially for a `GOTO_POINT` step's
   `KAMIKAZE` action or a `SCAN_AREA` step's `on_detect: "KAMIKAZE"`).
7. **Map-based mission assignment, Phase 2 — LLM + map hybrid.** Chat/LLM-driven plans render
   their points on the map for operator review before executing (this is where "manual control
   stays available even when the LLM is involved" really shows — LLM proposes, map displays,
   operator can edit points before confirming). LLM can reference already-placed map points.
8. **Map-based mission assignment, Phase 3 — "extreme" scenarios.** Multi-drone assignment from
   the map (different points/routes to different drones — depends on item 2, the PX4-native
   multi-drone work). Geofence/no-fly polygons drawn on the map, enforced as a plan-validation
   step. Dynamic re-planning on detection events (ties to the still-reserved
   `FOLLOW_OBJECT`). Autonomous route optimization (ties to reserved `AUTONOMOUS_NAV`).
   Obstacle-aware coverage patterns (`coverage_pattern.py`'s lawnmower sweep today is a
   plain scanline over the bounding box, not obstacle- or no-fly-zone-aware).

## Verifying things still work

- `mission_planner` unit tests (local, no ROS/rclpy needed):
  ```bash
  cd src/uav_mpc_planner/scripts && python3 -m unittest discover -s mission_planner/tests -t . -v
  ```
- End-to-end (needs the shared Ubuntu server): open the GCS web UI via the SSH tunnel above
  and type a command into the AI Mission Commander chat panel.
