class LaneManager:
    """
    Manages physical lane occupancy (currentOccupancy) and congestion scores.
    Works alongside ReservationSystem: the ReservationSystem tracks *who* is
    allowed in; LaneManager tracks the physical count and updates heatmap data.
    """

    def __init__(self, graph):
        self.graph = graph

    def occupyLane(self, fromId: int, toId: int) -> bool:
        edge = self.graph.getEdge(fromId, toId)
        if edge is None:
            return False
        edge.currentOccupancy += 1
        edge.incrementUsage()
        edge.updateCongestion()
        return True

    def releaseLane(self, fromId: int, toId: int) -> bool:
        edge = self.graph.getEdge(fromId, toId)
        if edge is None:
            return False
        edge.currentOccupancy = max(0, edge.currentOccupancy - 1)
        edge.updateCongestion()
        return True

    def getCongestionScore(self, fromId: int, toId: int) -> float:
        edge = self.graph.getEdge(fromId, toId)
        return edge.congestionScore if edge else 1.0

    def updateAllCongestion(self) -> None:
        for edge in self.graph.getAllEdges():
            edge.updateCongestion()

    def getLaneSpeed(self, fromId: int, toId: int, baseSpeed: float) -> float:
        """
        Reduce robot speed based on lane congestion and safety level.
        Returns the effective speed for the given lane.
        """
        edge = self.graph.getEdge(fromId, toId)
        if edge is None:
            return baseSpeed

        # Cap at lane's max speed
        speed = min(baseSpeed, edge.maxSpeed)

        # Slow down proportionally with congestion
        speed *= (1.0 - 0.5 * edge.congestionScore)

        # Safety level penalty (human zones etc.)
        speed *= edge.safetyLevel

        return max(speed, 5.0)   # never zero
