from utils.constants import (
    STATUS_MOVING, STATUS_WAITING, STATUS_BLOCKED, STATUS_ARRIVED,
    ROBOT_SPEED_DEFAULT,
)
from utils.helpers import getInterpolatedPosition, calculateDistance


class Robot:
    """
    A single robot navigating the lane graph.

    Bug-fixes over the original
    ───────────────────────────
    1. _move now receives reservationSystem and calls releaseReservation()
       on arrival — the original omission caused reservations to fill up
       permanently, freezing all robots after a few moves.
    2. STATUS_ARRIVED introduced so robots that finish don't get replanned
       endlessly by RobotManager.handleReplans.
    3. Speed is queried from LaneManager so lane-specific limits apply.
    4. position update is inside an else-branch so it doesn't overwrite
       the final node position after arrival.
    5. _tryToMove stores currentNode/nextNode in the attempt so that
       the reservation can always be released on the correct edge.
    """

    def __init__(
        self,
        robotId:       int,
        startNode:     int,
        graph,
        priorityLevel: int = 1,
    ):
        self.robotId       = robotId
        self.graph         = graph
        self.priorityLevel = priorityLevel

        # Navigation state
        self.currentNode:  int           = startNode
        self.nextNode:     int | None    = None
        self.goalNode:     int | None    = None
        self.plannedPath:  list[int]     = []
        self.status:       str           = STATUS_WAITING
        self.replanRequired: bool        = False

        # Edge being traversed (for reservation release on arrival)
        self._reservedFrom: int | None = None
        self._reservedTo:   int | None = None

        # Visual position (pixel coords, updated every frame)
        startNodeObj   = self.graph.nodes[startNode]
        self.position  = (float(startNodeObj.xCoord), float(startNodeObj.yCoord))
        self.progress  = 0.0        # 0.0 → 1.0 along current edge
        self.speed     = ROBOT_SPEED_DEFAULT

        # Metrics
        self.totalDelay: float = 0.0
        self.tripsDone:  int   = 0

    # ──────────────────────────────────────────────────── public interface
    def setGoal(self, goalNodeId: int, pathPlanner) -> bool:
        """Assign a goal and plan the initial path. Returns True on success."""
        if goalNodeId == self.currentNode:
            self.status = STATUS_ARRIVED
            return True

        self.goalNode    = goalNodeId
        self.plannedPath = pathPlanner.planPath(self.currentNode, self.goalNode, self.robotId) or []

        if len(self.plannedPath) > 1:
            self.status = STATUS_WAITING
            return True

        # No path — stay waiting
        self.status = STATUS_WAITING
        return False

    def update(self, dt: float, reservationSystem, laneManager) -> None:
        """Advance simulation by dt seconds."""
        if self.status == STATUS_WAITING:
            self._tryToMove(reservationSystem, laneManager)
            if self.status == STATUS_WAITING:
                self.totalDelay += dt

        elif self.status == STATUS_MOVING:
            self._move(dt, reservationSystem, laneManager)

        elif self.status == STATUS_BLOCKED:
            # Will be replanned by RobotManager; just count delay
            self.totalDelay += dt

        # STATUS_ARRIVED → no action needed

    # ──────────────────────────────────────────────────── private helpers
    def _tryToMove(self, reservationSystem, laneManager) -> None:
        """Attempt to start traversing the next edge in plannedPath."""
        if not self.plannedPath or len(self.plannedPath) <= 1:
            # Nothing left to do
            if self.goalNode and self.currentNode == self.goalNode:
                self.status = STATUS_ARRIVED
            return

        nextNodeId = self.plannedPath[1]

        # 1. Reserve the lane
        if not reservationSystem.requestReservation(
            self.currentNode, nextNodeId, self.robotId
        ):
            self.status = STATUS_WAITING
            return

        # 2. Physically occupy the lane
        if not laneManager.occupyLane(self.currentNode, nextNodeId):
            # Shouldn't normally happen, but clean up reservation
            reservationSystem.releaseReservation(
                self.currentNode, nextNodeId, self.robotId
            )
            self.status = STATUS_WAITING
            return

        # Both succeeded — start moving
        self._reservedFrom = self.currentNode
        self._reservedTo   = nextNodeId
        self.nextNode      = nextNodeId
        self.progress      = 0.0
        self.status        = STATUS_MOVING

    def _move(self, dt: float, reservationSystem, laneManager) -> None:
        """Advance progress along the current edge."""
        if self.nextNode is None:
            self.status = STATUS_WAITING
            return

        startObj = self.graph.nodes[self.currentNode]
        endObj   = self.graph.nodes[self.nextNode]

        # Speed adapted to lane conditions
        effectiveSpeed = laneManager.getLaneSpeed(
            self.currentNode, self.nextNode, self.speed
        )

        dist = calculateDistance(
            startObj.xCoord, startObj.yCoord,
            endObj.xCoord,   endObj.yCoord,
        )

        if dist > 0:
            self.progress += (effectiveSpeed / dist) * dt
        else:
            self.progress = 1.0

        if self.progress >= 1.0:
            # ── Arrived at next node ──────────────────────────────────
            # Release lane occupancy
            laneManager.releaseLane(self._reservedFrom, self._reservedTo)
            # FIX: release reservation (original code never did this,
            #       causing permanent slot leakage → all robots frozen)
            reservationSystem.releaseReservation(
                self._reservedFrom, self._reservedTo, self.robotId
            )

            self.currentNode    = self.nextNode
            self.nextNode       = None
            self._reservedFrom  = None
            self._reservedTo    = None
            self.progress       = 0.0
            self.plannedPath.pop(0)

            # Snap position to node centre
            curObj       = self.graph.nodes[self.currentNode]
            self.position = (float(curObj.xCoord), float(curObj.yCoord))

            if self.currentNode == self.goalNode:
                self.status   = STATUS_ARRIVED
                self.tripsDone += 1
                self.plannedPath = []
            else:
                # Try to continue on next tick
                self.status = STATUS_WAITING
        else:
            # ── Still in transit – interpolate visual position ────────
            self.position = getInterpolatedPosition(
                (startObj.xCoord, startObj.yCoord),
                (endObj.xCoord,   endObj.yCoord),
                self.progress,
            )

    def __repr__(self) -> str:
        return (
            f"Robot({self.robotId}, node={self.currentNode}, "
            f"status={self.status}, goal={self.goalNode})"
        )
