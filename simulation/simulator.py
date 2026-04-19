from utils.constants import DEADLOCK_CHECK_INTERVAL


class Simulator:
    """
    Orchestrates one simulation tick:
      1. Robot updates (movement & decisions)
      2. Periodic deadlock detection + resolution
      3. Dynamic replanning for blocked robots
      4. Metric refresh

    Fix over original
    ─────────────────
    - Congestion is now refreshed every step (laneManager.updateAllCongestion)
      so the heatmap reflects actual traffic.
    - DeadlockHandler now receives reservationSystem so it can properly
      build the wait-for graph and release stuck reservations.
    - completedTrips is tracked accurately via Robot.tripsDone.
    - getMetrics exposes per-status counts for the overlay.
    """

    def __init__(
        self,
        graph,
        robotManager,
        laneManager,
        reservationSystem,
        pathPlanner,
        deadlockHandler,
    ):
        self.graph             = graph
        self.robotManager      = robotManager
        self.laneManager       = laneManager
        self.reservationSystem = reservationSystem
        self.pathPlanner       = pathPlanner
        self.deadlockHandler   = deadlockHandler

        self.currentTime:   float = 0.0
        self.simulationStep: int  = 0
        self.deadlocksResolved: int = 0

    # ─────────────────────────────────────────────────── main loop
    def step(self, dt: float) -> None:
        # 1. Move robots
        self.robotManager.updateRobots(
            dt, self.reservationSystem, self.laneManager
        )

        # 2. Refresh congestion scores so heatmap and planner see live data
        self.laneManager.updateAllCongestion()

        # 3. Deadlock detection (periodic)
        if self.simulationStep % DEADLOCK_CHECK_INTERVAL == 0:
            cycles = self.deadlockHandler.detectDeadlocks()
            if cycles:
                resolved = self.deadlockHandler.resolveDeadlocks(cycles)
                self.deadlocksResolved += len(resolved)
                if resolved:
                    print(
                        f"[step {self.simulationStep}] "
                        f"Deadlock resolved for robots {resolved}"
                    )

        # 4. Replan blocked / flagged robots
        self.robotManager.handleReplans(self.pathPlanner)

        self.simulationStep += 1
        self.currentTime    += dt

    # ─────────────────────────────────────────────────── metrics
    def getMetrics(self) -> dict:
        allEdges      = self.graph.getAllEdges()
        avgCongestion = (
            sum(e.congestionScore for e in allEdges) / len(allEdges)
            if allEdges else 0.0
        )

        statusCounts = self.robotManager.countByStatus()
        totalTrips   = sum(r.tripsDone for r in self.robotManager.getAllRobots())
        totalDelay   = sum(r.totalDelay for r in self.robotManager.getAllRobots())

        return {
            "step":            self.simulationStep,
            "time":            self.currentTime,
            "robots":          len(self.robotManager.getAllRobots()),
            "avgCongestion":   avgCongestion,
            "completedTrips":  totalTrips,
            "totalDelay":      totalDelay,
            "deadlocks":       self.deadlocksResolved,
            "statusCounts":    statusCounts,
        }
