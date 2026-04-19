# Lane-Aware Multi-Robot Traffic Control

A multi-robot coordination system built for structured environments like warehouses and factories. Robots navigate a lane graph, respect traffic rules, avoid collisions through a reservation system, and dynamically reroute around congestion.

---

## Demo

![Simulation running with 8 robots, live heatmap, and metrics panel]

- 8 robots navigating simultaneously
- Live congestion heatmap on every lane
- Real-time metrics: trips completed, delay, deadlocks resolved
- Robots queue, reroute, and self-organise without collisions

---

## Features

| Feature | Description |
|---|---|
| Lane graph | 15-node directed/undirected graph with typed lanes |
| Lane metadata | Max speed, safety level, lane type, capacity, congestion score |
| A\* path planning | Cost = distance + congestion penalty + safety penalty |
| Lane reservations | One robot per lane enforced — others queue |
| Priority system | Higher-priority robots win contested reservations |
| Deadlock detection | Wait-for graph with cycle detection every 30 steps |
| Deadlock resolution | Lowest-priority robot in cycle forced to replan |
| Dynamic replanning | Blocked robots recompute paths around congestion |
| Live heatmap | Edge colours update in real time (green → yellow → red) |
| Lane speed control | Speed adapts to congestion level and lane safety rating |
| Human zones | Hard speed cap regardless of congestion |
| Metrics panel | Step, time, congestion avg, trips done, delay, deadlocks |

---

## Project Structure

```
refactored/
├── main.py                        # Entry point — build graph, spawn robots, run
│
├── graph/
│   ├── node.py                    # Waypoint with (x, y) coordinates
│   ├── edge.py                    # Directed lane with metadata + dynamic state
│   └── laneGraph.py               # Graph structure with O(1) edge lookup
│
├── robots/
│   ├── robot.py                   # Individual robot — planning, movement, state
│   └── robotManager.py            # Owns all robots, drives updates, handles replans
│
├── traffic/
│   ├── reservationSystem.py       # Lane reservation tracking (who holds what)
│   ├── laneManager.py             # Physical occupancy, congestion scores, lane speed
│   └── deadlockHandler.py         # Wait-for graph, cycle detection, resolution
│
├── planning/
│   └── pathPlanner.py             # A* with congestion + safety weighted edge cost
│
├── simulation/
│   ├── simulator.py               # Main loop — updates robots, checks deadlocks, metrics
│   └── pygameVisualizer.py        # Renders graph heatmap, robots, metrics panel
│
└── utils/
    ├── constants.py               # All tunable parameters in one place
    └── helpers.py                 # Distance, colour interpolation, position lerp
```

---

## Getting Started

**Requirements:** Python 3.10+ and pygame.

```bash

# 2. Install dependency
pip install pygame

# 3. Run
python main.py
```

**Controls**

| Key | Action |
|---|---|
| `P` | Pause / resume |
| `ESC` | Quit |

---

## How It Works

### 1. Graph & Lanes

The environment is a 15-node grid graph. Nodes are waypoints; edges are directed lanes. Every lane carries:

- `maxSpeed` — hard speed ceiling for that lane
- `safetyLevel` — multiplier applied to robot speed (human zones = 0.5)
- `laneType` — Normal / Narrow / Intersection / HumanZone
- `capacity` — max robots allowed simultaneously (default 1)
- `congestionScore` — live ratio of occupancy to capacity (0.0 – 1.0)
- `usageCount` — historical traffic count, drives heatmap thickness

### 2. Path Planning

Each robot runs A* before moving. Edge cost is:

```
cost = distance + (ALPHA × congestionScore) + (BETA × 1/safetyLevel)
```

This naturally steers robots away from congested or unsafe lanes without any hardcoded rules. Constants `ALPHA` and `BETA` are tunable in `utils/constants.py`.

### 3. Lane Reservation

Before entering a lane, a robot requests a reservation. If the lane is at capacity the request is denied — the robot stays put and retries next tick. On arrival at the destination node, the reservation is released immediately so the next queued robot can proceed.

This is the mechanism that prevents robots from ever sharing the same lane at the same time.

### 4. Priority

When multiple robots compete for the same lane, `RobotManager` processes them in descending priority order each step. Higher-priority robots submit their reservation first and win. Each robot is assigned a random priority (1–5) at spawn.

### 5. Deadlock Detection & Resolution

Every 30 simulation steps:

1. A **wait-for graph** is built — an edge from Robot A to Robot B means A is waiting for a lane that B currently holds.
2. **Cycle detection** (iterative DFS) finds any circular waits.
3. The **lowest-priority robot** in each cycle is forced to replan a different route and its reservation is released, breaking the cycle.

### 6. Dynamic Replanning

A robot marked `BLOCKED` or with `replanRequired = True` is given a fresh A* path from its current position on the next tick. Because congestion scores are updated every step, the new path automatically avoids whatever caused the blockage.

---

## Tunable Parameters

All in `utils/constants.py`:

| Parameter | Default | Effect |
|---|---|---|
| `ROBOT_SPEED_DEFAULT` | `80.0` px/s | Base robot speed |
| `CAPACITY_DEFAULT` | `1` | Max robots per lane |
| `ALPHA_CONGESTION` | `50.0` | How strongly planner avoids congested lanes |
| `BETA_SAFETY` | `30.0` | How strongly planner avoids unsafe lanes |
| `DEADLOCK_CHECK_INTERVAL` | `30` | Steps between deadlock scans |
| `FPS` | `60` | Simulation and render rate |

---

## Lane Types

| Type | Behaviour |
|---|---|
| `Normal` | Standard lane, full speed |
| `Narrow` | Reduced capacity |
| `Intersection` | Capacity = 1, planner penalises routing through |
| `HumanZone` | Max speed 20 px/s, safety level 0.5 — planner avoids unless necessary |

---

## Metrics Panel

The right-hand panel shows live data throughout the simulation:

- **Step / Time** — simulation progress
- **Avg Congestion** — network-wide average (0.0 = all clear, 1.0 = fully jammed)
- **Deadlocks** — cumulative count of deadlock cycles resolved
- **Moving / Waiting / Blocked / Arrived** — per-status robot counts
- **Trips Done** — robots that reached their goal
- **Total Delay** — cumulative seconds spent waiting across all robots

---

## Architecture Notes

- `ReservationSystem` and `LaneManager` are intentionally separate. The reservation system tracks *who* is allowed in a lane; the lane manager tracks the physical occupancy count and congestion score. This separation makes it straightforward to extend either independently.
- `Robot._move()` always calls both `laneManager.releaseLane()` and `reservationSystem.releaseReservation()` on arrival. Missing the reservation release was the root cause of the original codebase's visualisation freeze.
- `STATUS_ARRIVED` is a terminal state. Arrived robots are excluded from replanning loops so they don't restart their journey.
- The `LaneGraph` uses an internal `_edgeMap` dictionary for O(1) edge lookup by `(fromId, toId)` instead of scanning the adjacency list linearly.

---

## Built With

- Python 3.12
- pygame 2.6