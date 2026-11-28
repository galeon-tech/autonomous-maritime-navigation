# Autonomous maritime navigation

A headless Python benchmark for small-vessel trajectory planning, collision avoidance and explicitly scoped maritime encounter behaviour. No third-party runtime dependencies, GPU or renderer required.

**Research prototype.** This release models two power-driven vessels in sight of one another in open water, using perfect observations. It is not an operational autopilot, hull digital twin, or certification of COLREG compliance.

## Run

Python 3.10 or newer, from the repository root:

```sh
python3 -m unittest discover -s tests -v
python3 -m maritime.cli --scenario head_on --trace --output results/head_on.json
python3 -m maritime.cli --planner all --sweep --output results/benchmark.json
python3 -m maritime.cli --scenario head_on --config scenarios/head_on.json
```

Optional editable installation: `python3 -m pip install -e .`, then `marine-bench`.

The CLI writes JSON and prints outcomes. `--trace` retains states, course/speed commands, encounter roles and infeasibility flags. Scenario JSON exposes initial states, conservative hull radii, goals and exclusion polygons. Coordinates are metres (x east, y north); headings are radians clockwise from north; speed is m/s. Encounter-specific monitors assume the supplied canonical geometry; arbitrary custom scenarios require their own monitor expectations.

## Implemented scope

1. Reduced planar vessel dynamics with bounded acceleration/deceleration, steering angle/rate limits and first-order yaw response. A course/speed controller drives a steerable outboard approximation; no pivoting at zero forward speed.
2. Head-on, crossing on both sides, overtaking and being overtaken. Targets maintain course and speed, deliberately exercising non-yielding traffic.
3. Conservative enclosing hull disks and static exclusion polygons. Collision checks sweep between physics samples, including polygon edges and containment. Physical collisions and configurable clearance-margin violations are separate metrics.
4. Receding-horizon trajectory sampling and goal recovery. Predict the same one-second dynamics used by the environment; replan every two seconds over an 80-second horizon. Reject trajectories below the clearance margin; rank feasible trajectories by goal distance, time, route deviation and command continuity. Goal entry terminates the prediction so long horizons do not prevent arrival.
5. Persistent encounter responsibilities, starboard-constrained give-way/head-on candidates and a stand-on escalation heuristic. Tests assess actual trajectories separately from planner role labels.

The model has no calibrated hull coefficients, sway dynamics, current, wind, waves, noise, grounding chart, multi-target interaction or sensor fusion. Polygon exclusion is geometric, not bathymetry validation. Parameters are deliberately visible in `maritime/core.py` and `maritime/planner.py`.

## Planners

- `sampling`: bounded dynamics rollouts with geometric rejection and encounter constraints.
- `cpa`: simple 45-degree starboard/slowdown policy for risk encounters. Shares encounter classification, not the trajectory search. It does not avoid exclusion polygons and is intentionally limited.
- `waypoint`: no avoidance, a negative control demonstrating that dangerous encounters are actually dangerous.

No feasible sample triggers heading hold and deceleration, with an explicit failure flag. This is not a universal safe fallback. Infeasible runs remain in results. There is no terminal safety proof, and greedy sampling may deadlock or fail in complex geometry.

## COLREG coverage and limits

Source: [IMO COLREG overview](https://www.imo.org/en/ourwork/safety/pages/preventing-collisions.aspx).

| Rule area | Implemented experiment | Limit |
| --- | --- | --- |
| 7: collision risk | Constant-velocity CPA and swept predicted trajectories | Perfect observations; no lookout model |
| 8: avoiding action | Persistent manoeuvres, clearance monitoring, substantial-turn proxy | No general proof of early/substantial action or complete safe-passing assessment |
| 13: overtaking | Classify relative stern sector; preserve responsibility until opening/clear | Speed-based classification is simplified; not all geometries covered |
| 14: head-on | Starboard candidates; independent initial-turn and 15-degree-turn checks | Angular thresholds are configurable research approximations |
| 15–16: crossing/give-way | Starboard response; canonical crossing checked for passing astern | Not an exhaustive rule interpretation or general astern constraint |
| 17: stand-on | Initially hold course/speed, then act against non-yielding targets | CPA-time trigger approximates escalation; does not distinguish every legal permission/duty stage |

The default separation margin is 20 m, not a statutory distance. Stand-on response triggers are 40 seconds to CPA for crossing and 75 seconds for overtaking, reflecting this model's slow manoeuvring response. These are tuned experimental assumptions. Risk classification begins within twice the rollout horizon so the optimiser does not manoeuvre before responsibility is recognised.

Rules 5/6 (lookout/safe speed) are not validated by this model. Narrow channels, traffic separation, restricted visibility, special vessel categories, lights and sound signals are outside scope. Unknown vessel status must not be treated as permission to assume the supported scenario in real operation. Maritime expert review and broader testing remain necessary.

## Evaluation

`results/benchmark.json` records eight canonical scenarios, three target-speed variants and three planners (72 runs). This is a regression/parameter-sensitivity suite, **not a held-out generalisation benchmark**. Stationary-target speed variants can turn the obstacle into a moving target; they remain explicitly recorded. Rules with no monitor return an empty check map, not a compliance pass.

Metrics: collisions, minimum hull clearance, margin violations, completion/timeouts, elapsed time, travelled distance, route overhead, steering travel, infeasible replans, runtime p95 and selected rule checks. Runtime is host-dependent. Route overhead on incomplete runs is not comparable to successful-route efficiency.

Tests include actuator bounds, no pivoting, analytic CPA, swept collisions, polygons, encounter roles, rotation, persistent responsibility, stand-on escalation, deterministic physics, all canonical encounters and negative controls. Collision-free results on these scenarios do not imply safety on arbitrary scenarios.

## Architecture

- `core.py`: states, controller/dynamics, CPA and collision geometry.
- `planner.py`: encounter state and candidate search.
- `benchmark.py`: scenarios, closed-loop execution and independent trajectory checks.
- `cli.py`: batch execution and JSON output.

No Dominion code, mission workflows or private application content are included. This implementation uses the Python standard library; no upstream planner code is vendored. Further reference implementations: [Fossen's PythonVehicleSimulator](https://github.com/cybergalactic/PythonVehicleSimulator), [ASV Path Planner](https://github.com/egreuel/asv_path_planner), [CommonOcean](https://commonocean.cps.cit.tum.de/).

## Repository identity

Use `Galeon Engineering <admin@galeonindustries.com>` and the `admin-galeon` GitHub account. In a new clone enable hooks with `git config core.hooksPath .githooks`; follow `AGENTS.md`. Hooks prevent accidental identity leakage, not all forms of attribution. Do not bypass them.

### Recorded initial results

| Planner | Runs | Goal reached | Hull collisions | Clearance-margin violations | Runs failing a monitored rule proxy |
| --- | ---: | ---: | ---: | ---: | ---: |
| Sampling | 24 | 24 | 0 | 3 | 1 |
| CPA baseline | 24 | 20 | 4 | 7 | 2 |
| Waypoint baseline | 24 | 7 | 17 | 21 | 6 |

The sampling planner still breaches the 20 m margin in two crossing stand-on variants and one being-overtaken case. The faster overtaking target also triggers a manoeuvre before the monitor's fixed ten-second holding window ends. These are retained failures, not successful compliance results. The current CPA-time escalation heuristic needs replacement with a manoeuvrability-aware decision criterion, and the independent monitor needs scenario-specific expected intervention windows. The passing unit suite covers canonical cases; the broader sweep deliberately exposes these remaining limitations. No thresholds or cases are removed from the output to conceal failures.

## Interactive 2D replay

Open `results/replay.html` directly in a browser (offline, no server or external assets required). The bundled replay includes all eight canonical scenarios and all three planners. To generate another replay, including speed variations:

```sh
python3 -m maritime.cli --planner all --sweep --html results/replay.html --output results/traces.json
```

Use Play/Pause, the time slider or single-second steps. Choose a scenario and planner; jump directly to minimum clearance or the first infeasible replan. The sidebar separates instantaneous state from whole-run results and shows margin breaches and failed rule proxies.

Solid lines show recorded travel. The dashed teal line is an 80-second **held-command projection from the displayed state**, calculated using the Python vessel model. It is not the original candidate search or a guarantee of future motion. Hull disks and the margin ring are drawn to map scale; boat symbols are enlarged. Exclusion polygons and the goal are included. Use “All recorded tracks” to include distant targets in the map bounds.

HTML export retains traces automatically and does not change planning decisions. Replay tests verify export, initial states, non-mutation and script-safe data embedding.

## React Navigation Lab

The interactive application runs new simulations in the existing Python engine. Install Node.js 20.19+ or 22.12+ (or a compatible newer release) and Python 3.10+, then from the repository root:

```sh
cd web
npm ci
npm run build
cd ..
python3 -m maritime.server
```

Open **http://127.0.0.1:4324**. The server binds only to loopback. This is a local research tool, not a publicly hosted compute service. Static hosting alone cannot run new Python simulations; the standalone HTML replay remains suitable for sharing without a server.

The UI provides scenario/planner selection, own/target initial positions, headings, speeds and hull disks, destination, cruise speed, clearance margin and assumed motion-response limits. Settings feed the same model in planning, simulation and projections. Engine power and mass are deliberately absent because the model does not support them.

After editing settings, click **Run simulation**. The previous result stays labelled until the new run completes. Inspect playback, nearest approach, infeasible decisions, clearance, outcomes and rule proxies. Canonical monitors are disabled for modified configurations because their fixed geometry and timing assumptions do not generalise to arbitrary edits.

For frontend development, keep the Python server running and run `npm run dev` in `web/`. Vite proxies `/api` to port 4324. Build with `npm run build` for TypeScript checks and static assets. Backend tests include request validation and model/projection consistency.

API: `GET /api/templates`, `POST /api/run` (JSON with scenario, planner, vessel overrides, model, cruise_speed and margin). Payloads and parameter ranges are bounded; only one simulation runs at a time. The browser handles rendering only; it does not reimplement vessel dynamics or planning.

### On-map telemetry and multiple contacts

The map now contains the live telemetry. Motion is separated into course/speed setpoints, acceleration command, commanded steering angle, actual steering angle, speed and heading. Commands are recorded before each physics step; actual values are shown after that step. Propulsion currently uses an acceleration/deceleration-limited speed controller: **the acceleration command is not motor power, throttle percentage or calibrated thrust**. Steering rate and yaw lag explain the direction response. A genuine power/thrust model remains future work.

Two additional presets are available: `multi_head_on` (two target vessels) and `multi_crossing` (three targets). All targets advance independently and participate in candidate collision checking and measured minimum clearance. Rule policy still follows the primary target; multi-vessel COLREG arbitration is not implemented. Multi-contact presets therefore have no compliance monitor pass. Targets retain constant course/speed; only the primary target is editable in the current UI.
