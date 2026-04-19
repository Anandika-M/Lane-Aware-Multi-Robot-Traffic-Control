from utils.constants import CAPACITY_DEFAULT, LANE_NORMAL


class Edge:
    """
    Directed lane between two nodes.
    Undirected edges are represented as two Edge objects (forward + reverse).
    """

    def __init__(
        self,
        fromNode,
        toNode,
        isDirected: bool = True,
        maxSpeed: float = 80.0,
        safetyLevel: float = 1.0,
        laneType: str = LANE_NORMAL,
        capacity: int = CAPACITY_DEFAULT,
        isReservationRequired: bool = True,
    ):
        self.fromNode = fromNode
        self.toNode   = toNode

        # Lane metadata
        self.isDirected            = isDirected
        self.maxSpeed              = maxSpeed
        self.safetyLevel           = safetyLevel        # 1.0 = fully safe, lower = more dangerous
        self.laneType              = laneType
        self.capacity              = capacity
        self.isReservationRequired = isReservationRequired

        # Dynamic state
        self.currentOccupancy: int   = 0
        self.congestionScore:  float = 0.0
        self.usageCount:       int   = 0

    # ------------------------------------------------------------------ helpers
    def updateCongestion(self) -> None:
        """Recompute congestion score from current occupancy."""
        if self.capacity > 0:
            self.congestionScore = min(1.0, self.currentOccupancy / self.capacity)
        else:
            self.congestionScore = 1.0

    def incrementUsage(self) -> None:
        self.usageCount += 1

    def isFull(self) -> bool:
        return self.currentOccupancy >= self.capacity

    def __repr__(self) -> str:
        return (
            f"Edge({self.fromNode.nodeId}->{self.toNode.nodeId}, "
            f"occ={self.currentOccupancy}/{self.capacity}, "
            f"cong={self.congestionScore:.2f})"
        )
