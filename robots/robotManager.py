from .robot import Robot
from utils.constants import STATUS_ARRIVED, STATUS_WAITING, STATUS_BLOCKED


class RobotManager:
    """
    Owns all robots and drives their per-step updates.

    Fix over original
    ─────────────────
    handleReplans previously replanned any robot whose plannedPath was empty
    and goalNode was set — including robots that had just arrived.  That caused
    arrived robots to immediately start moving back to their goal endlessly.
    Now STATUS_ARRIVED robots are excluded.
    """

    def __init__(self, graph):
        self.graph  = graph
        self.robots: dict[int, Robot] = {}

    # ──────────────────────────────────────── robot lifecycle
    def addRobot(
        self,
        robotId:       int,
        startNode:     int,
        priorityLevel: int = 1,
    ) -> Robot:
        robot = Robot(robotId, startNode, self.graph, priorityLevel)
        self.robots[robotId] = robot
        return robot

    def getRobot(self, robotId: int) -> Robot | None:
        return self.robots.get(robotId)

    def getAllRobots(self) -> list[Robot]:
        return list(self.robots.values())

    # ──────────────────────────────────────── per-step updates
    def updateRobots(self, dt: float, reservationSystem, laneManager) -> None:
        # Higher-priority robots move first to reduce contention
        ordered = sorted(self.robots.values(), key=lambda r: -r.priorityLevel)
        for robot in ordered:
            robot.update(dt, reservationSystem, laneManager)

    def handleReplans(self, pathPlanner) -> None:
        """
        Replan for robots that:
        (a) explicitly requested a replan (replanRequired flag), OR
        (b) are BLOCKED with a goal but no path.

        Arrived robots are intentionally excluded.
        """
        for robot in self.robots.values():
            if robot.status == STATUS_ARRIVED:
                continue

            needsReplan = robot.replanRequired or (
                robot.status == STATUS_BLOCKED
                and robot.goalNode is not None
                and not robot.plannedPath
            )

            if needsReplan:
                newPath = pathPlanner.planPath(
                    robot.currentNode, robot.goalNode, robot.robotId
                )
                robot.plannedPath    = newPath or []
                robot.replanRequired = False

                if newPath and len(newPath) > 1:
                    robot.status = STATUS_WAITING
                # If no path found, stay BLOCKED and retry next cycle

    # ──────────────────────────────────────── stats helpers
    def countByStatus(self) -> dict[str, int]:
        counts: dict[str, int] = {}
        for r in self.robots.values():
            counts[r.status] = counts.get(r.status, 0) + 1
        return counts

    def allArrived(self) -> bool:
        return all(r.status == STATUS_ARRIVED for r in self.robots.values())
