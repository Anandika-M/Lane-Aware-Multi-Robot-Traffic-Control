import heapq
from utils.helpers import calculateDistance
from utils.constants import ALPHA_CONGESTION, BETA_SAFETY


class PathPlanner:
    """
    A* path planner that weighs edge cost by distance, congestion, and
    safety level.  Penalised edges (high congestion / low safety) are
    avoided in favour of cleaner routes.
    """

    def __init__(self, graph):
        self.graph = graph

    # ---------------------------------------------------------- public API
    def planPath(
        self,
        startNodeId: int,
        goalNodeId:  int,
        robotId:     int | None = None,
    ) -> list[int] | None:
        """
        Return an ordered list of node IDs from start to goal, or None if
        no path exists.
        """
        if startNodeId == goalNodeId:
            return [startNodeId]

        openSet: list[tuple[float, int]] = []
        heapq.heappush(openSet, (0.0, startNodeId))

        cameFrom: dict[int, int]     = {}
        gScore:   dict[int, float]   = {n: float("inf") for n in self.graph.nodes}
        gScore[startNodeId]          = 0.0

        inOpen: set[int] = {startNodeId}

        while openSet:
            _, current = heapq.heappop(openSet)
            inOpen.discard(current)

            if current == goalNodeId:
                return self._reconstructPath(cameFrom, current)

            for neighbourId, edge in self.graph.getNeighbors(current):
                cost = self._edgeCost(edge)
                tentative = gScore[current] + cost

                if tentative < gScore.get(neighbourId, float("inf")):
                    cameFrom[neighbourId] = current
                    gScore[neighbourId]   = tentative
                    fScore = tentative + self._heuristic(neighbourId, goalNodeId)
                    heapq.heappush(openSet, (fScore, neighbourId))
                    inOpen.add(neighbourId)

        return None   # no path found

    # ---------------------------------------------------------- internals
    def _heuristic(self, nodeId: int, goalId: int) -> float:
        n1 = self.graph.nodes[nodeId]
        n2 = self.graph.nodes[goalId]
        return calculateDistance(n1.xCoord, n1.yCoord, n2.xCoord, n2.yCoord)

    def _edgeCost(self, edge) -> float:
        dist = calculateDistance(
            edge.fromNode.xCoord, edge.fromNode.yCoord,
            edge.toNode.xCoord,   edge.toNode.yCoord,
        )
        congestionCost = ALPHA_CONGESTION * edge.congestionScore
        safetyPenalty  = BETA_SAFETY * (
            1.0 / edge.safetyLevel if edge.safetyLevel > 0 else 10.0
        )
        return dist + congestionCost + safetyPenalty

    def _reconstructPath(self, cameFrom: dict, current: int) -> list[int]:
        path = [current]
        while current in cameFrom:
            current = cameFrom[current]
            path.append(current)
        path.reverse()
        return path
