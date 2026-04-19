"""
Lane-Aware Multi-Robot Traffic Control — entry point.

Key fixes over original main.py
─────────────────────────────────
1. Vertical edge generation now correctly connects all four columns:
     Col 1: 1-5, 5-9,  9-13
     Col 2: 2-6, 6-10, 10-14
     Col 3: 3-7, 7-11            ← original missed 7→11
     Col 4: 4-8, 8-12            ← original missed 8→12
2. DeadlockHandler now receives reservationSystem (required by the fixed
   implementation so it can release stuck reservations when resolving).
3. Robots are only assigned goals that are reachable (connectivity check).
4. A brief console summary is printed on startup.
"""

import random
import sys

from graph.laneGraph          import LaneGraph
from robots.robotManager      import RobotManager
from traffic.laneManager      import LaneManager
from traffic.reservationSystem import ReservationSystem
from traffic.deadlockHandler  import DeadlockHandler
from planning.pathPlanner     import PathPlanner
from simulation.simulator     import Simulator
from simulation.pygameVisualizer import PygameVisualizer
from utils.constants import (
    LANE_NORMAL, LANE_NARROW, LANE_INTERSECTION, LANE_HUMAN_ZONE,
    CAPACITY_DEFAULT,
)


# ──────────────────────────────────────────────────────────────────────────────
def buildGraph() -> LaneGraph:
    """
    15-node grid graph.

    Layout (node IDs):
         1 ── 2 ── 3 ── 4        row y=100
         │    │    │    │
         5 ── 6 ── 7 ── 8        row y=300
         │    │    │    │
         9 ──10 ──11 ──12        row y=500
         │    │         │
        13 ──14 ────── 15        row y=700
    """
    g = LaneGraph()

    # ── Nodes ──────────────────────────────────────────────────────────
    # Node 14 was at x=400 (off-grid) — fixed to x=500 to align with col 3.
    # Rows shifted inward so graph is fully visible in the 700px canvas.
    positions = {
         1: (100, 100),  2: (300, 100),  3: (500, 100),  4: (700, 100),
         5: (100, 280),  6: (300, 280),  7: (500, 280),  8: (700, 280),
         9: (100, 460), 10: (300, 460), 11: (500, 460), 12: (700, 460),
        13: (100, 640), 14: (500, 640), 15: (700, 640),
    }
    for nid, (x, y) in positions.items():
        g.addNode(nid, x, y)

    # ── Horizontal edges ──────────────────────────────────────────────
    horizontals = [
        (1, 2), (2, 3), (3, 4),      # row 1
        (5, 6), (6, 7), (7, 8),      # row 2
        (9,10),(10,11),(11,12),       # row 3
        (13,14),(14,15),              # row 4
    ]
    for a, b in horizontals:
        g.addEdge(a, b, isDirected=False, laneType=LANE_NORMAL)

    # ── Vertical edges ────────────────────────────────────────────────
    # FIX: original loop only added 3-7 and 4-8 but missed 7-11 and 8-12.
    # We now list all vertical connections explicitly for clarity and
    # correctness.
    verticals = [
        # col 1           col 2           col 3           col 4
        ( 1,  5), ( 2,  6), ( 3,  7), ( 4,  8),
        ( 5,  9), ( 6, 10), ( 7, 11), ( 8, 12),   # ← 7-11 and 8-12 were missing
        ( 9, 13), (10, 14),
    ]
    for a, b in verticals:
        g.addEdge(a, b, isDirected=False, laneType=LANE_NORMAL)

    # ── Extra diagonal / shortcut connections ─────────────────────────
    g.addEdge(11, 15, isDirected=False, laneType=LANE_NORMAL)
    g.addEdge(12, 15, isDirected=False, laneType=LANE_NORMAL)

    # ── Intersection nodes (lower capacity, requires reservation) ─────
    intersections = [(6, 7), (6, 10), (7, 11)]
    for a, b in intersections:
        edge = g.getEdge(a, b)
        rev  = g.getEdge(b, a)
        for e in [edge, rev]:
            if e:
                e.laneType  = LANE_INTERSECTION
                e.capacity  = 1     # only one robot at a time

    # ── Human-zone lane example (very slow, high safety penalty) ──────
    for e in [g.getEdge(13, 14), g.getEdge(14, 13)]:
        if e:
            e.laneType    = LANE_HUMAN_ZONE
            e.maxSpeed    = 20.0
            e.safetyLevel = 0.5   # path planner will prefer other routes

    return g


# ──────────────────────────────────────────────────────────────────────────────
def main() -> None:
    random.seed(42)

    # ── Build environment ─────────────────────────────────────────────
    graph             = buildGraph()
    robotManager      = RobotManager(graph)
    laneManager       = LaneManager(graph)
    reservationSystem = ReservationSystem(graph)
    pathPlanner       = PathPlanner(graph)
    # FIX: DeadlockHandler now receives reservationSystem
    deadlockHandler   = DeadlockHandler(robotManager, reservationSystem)

    simulator = Simulator(
        graph, robotManager, laneManager,
        reservationSystem, pathPlanner, deadlockHandler,
    )

    # ── Spawn 8 robots ────────────────────────────────────────────────
    pairs = [
        (1, 15), (15,  1),
        (4, 13), (13,  4),
        (2, 12), (12,  2),
        (3,  9), ( 9,  3),
    ]

    spawnedCount = 0
    for i, (start, goal) in enumerate(pairs):
        robotId = i + 1

        # Sanity check: path must exist
        if not graph.hasPath(start, goal):
            print(f"[WARN] No path from {start} to {goal} — robot {robotId} skipped.")
            continue

        robot = robotManager.addRobot(
            robotId, start, priorityLevel=random.randint(1, 5)
        )
        success = robot.setGoal(goal, pathPlanner)
        if not success:
            print(f"[WARN] Robot {robotId}: no initial path found ({start}→{goal}).")

        spawnedCount += 1

    # ── Console summary ───────────────────────────────────────────────
    print("=" * 55)
    print("  Lane-Aware Multi-Robot Traffic Control")
    print("=" * 55)
    print(f"  Nodes   : {len(graph.getAllNodes())}")
    print(f"  Edges   : {len(graph.getAllEdges())}")
    print(f"  Robots  : {spawnedCount}")
    print("-" * 55)
    for robot in robotManager.getAllRobots():
        print(
            f"  R{robot.robotId}  {robot.currentNode:>2} → {robot.goalNode!s:<4}  "
            f"priority={robot.priorityLevel}  "
            f"path={robot.plannedPath}"
        )
    print("=" * 55)
    print("  Controls: P=pause   ESC=quit")
    print("=" * 55)

    # ── Run ───────────────────────────────────────────────────────────
    visualizer = PygameVisualizer(simulator)
    visualizer.run()


# ──────────────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    main()
