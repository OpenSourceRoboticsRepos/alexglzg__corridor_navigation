# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

ROS 2 (Jazzy) implementation of "Fast Motion Planning for Non-Holonomic Mobile Robots via a Rectangular
Corridor Representation of Structured Environments" (ICRA 2026). An occupancy grid is decomposed offline
into a graph of overlapping rectangular corridors; online, a start/goal query is answered by a graph search
over corridor transition regions, followed by an analytical, kinematically feasible unicycle trajectory
through the corridor sequence (computed by the external `kappa_planner` library).

All code is Python (ament_python packages) plus one ament_cmake interface package.

## Packages

- `corridor_navigation_interfaces` — `msg/Corridor` (id, center, width, height, yaw), `msg/Edge`,
  `msg/Graph`, `srv/GetGraph`.
- `corridor_gen` — `corridor_generator_node`: subscribes `/map` (transient local), converts it to a grey image
  (flip vertically), runs `core/linemap.py::LineMap.process()` (LSD line detection → straightening →
  snap points → half/full-snap extension → rectangle generation → edges), publishes `/floorplan_markers`,
  `/floorplan_updated` (Empty), serves `get_graph`. Parameters `map_threshold` (250), `robot_clearance`
  (0.3 m), `debug_mode`.
- `corridor_planner` — `planner_node`: calls `/get_graph` at start and on `/floorplan_updated`; builds the
  networkx corridor graph (corridor polygons shrunk by 0.237 m), transition regions (shapely intersections)
  and a transition-point graph. Queries come from `/initialpose` + `/goal_pose` (RViz tools) or
  `/initial_point` + `/target_point`; `try_plan_path` → shortest path → corridor sequence → corridor tilts →
  `core/plan_motion.py` (`kappa_planner.MotionPlanner.compute_trajectory_analytical`). Publishes the sampled
  trajectory on `/rosbot2pro/planned_path` (nav_msgs/Path) and markers; logs `Corridor count`,
  `Path length`, `Total planning time: N ms`. Vehicle: unicycle 0.34×0.237 m, v_max 0.5, ω_max 2.0
  (hard-coded). Failures inside the motion planner are swallowed (`No valid trajectory found.`).
- `corridor_bringup` — `full_system.launch.py` (map_server + lifecycle + gen + planner + RViz, map
  `small_rooms/room_map_8`), `map_server.launch.py`, `nav2_comparison.launch.py`, maps
  (`small_rooms` 8 × 330×630 px PGM @1 cm, `large_rooms` 12 HouseExpo PNG @1 cm, `testmaps` 5 RGB PNG @5 mm),
  Nav2 benchmarking params.

External dependency: `kappa-motion-planner` (https://github.com/soniadesantis/kappa-motion-planner, LGPL,
`pip install`, module `kappa_planner`; repo carries COLCON_IGNORE). It has no releases and its API keeps
changing; the Docker image pins the `paper-version` branch tip `44a749e`. The commit contemporaneous with this
repo's HEAD (`7e898f6`, 2026-05-19) crashes on most queries; `main` fails more often too.

## Build / run (native)

```bash
pip install -r requirements.txt && pip install git+https://github.com/soniadesantis/kappa-motion-planner@44a749e
colcon build && source install/setup.bash
ros2 launch corridor_bringup full_system.launch.py   # needs RViz for the 2D pose / goal tools
```

There are no functional unit tests; `*/test/` contain only the ament flake8 / pep257 / copyright lint
templates (`colcon test`).

## Docker (replication)

- `Dockerfile` (root): `ros:jazzy-ros-base` + nav2_map_server/lifecycle_manager + tf_transformations +
  apt Python deps + kappa_planner (pinned) + `colcon build` in `/ws`. CPU only, no GPU needed.
- `docker/run_demo.sh` (default CMD): (1) `docker/bench_corridor_gen.py` — offline LineMap benchmark on all
  bundled maps (rectangles, edges, time; cf. paper Table I); (2) for each map in `DEMO_MAPS`,
  `docker/demo.launch.py` = headless full_system (no RViz) + `docker/demo_client.py`, which samples random
  start/goal poses inside corridors, publishes `/initialpose`/`/goal_pose`, and checks the published
  path (success, planning time from `/rosout`, length, heading change, curvature, clearance against the
  map); (3) `colcon test`. Ends with `[demo] RESULT: PASS|FAIL` (PASS = bench OK on >= 90% of maps and
  >= 50% of queries planned). Expect ~40% of random queries to fail inside kappa (narrow doorways).

```bash
docker build --progress=plain -t osrr/alexglzg__corridor_navigation:demo .
docker run --rm --name osrr_corridor -e ROS_DOMAIN_ID=139 osrr/alexglzg__corridor_navigation:demo
docker run --rm -e ROS_DOMAIN_ID=139 -e DEMO_MAPS="large_rooms/map_18" -e QUERIES=20 -e RUN_TESTS=0 \
    osrr/alexglzg__corridor_navigation:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/alexglzg__corridor_navigation:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/alexglzg__corridor_navigation:demo osrr/alexglzg__corridor_navigation:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
