from .node import Node
from .edge import Edge


class LaneGraph:
    """Graph whose vertices are waypoints and edges are directed lanes."""

    def __init__(self):
        self.nodes: dict[int, Node] = {}
        self.edges: list[Edge]      = []

        # nodeId → list of (neighborId, Edge)
        self.adjacencyList: dict[int, list[tuple[int, Edge]]] = {}

        # (fromId, toId) → Edge  fast lookup
        self._edgeMap: dict[tuple[int, int], Edge] = {}

    # ------------------------------------------------------------------ build
    def addNode(self, nodeId: int, x: float, y: float) -> Node:
        node = Node(nodeId, x, y)
        self.nodes[nodeId] = node
        self.adjacencyList[nodeId] = []
        return node

    def addEdge(self, fromId: int, toId: int, **kwargs) -> Edge:
        if fromId not in self.nodes or toId not in self.nodes:
            raise ValueError(f"Node {fromId} or {toId} not in graph.")

        fromNode = self.nodes[fromId]
        toNode   = self.nodes[toId]
        isDirected = kwargs.pop("isDirected", True)

        fwd = Edge(fromNode, toNode, isDirected=isDirected, **kwargs)
        self.edges.append(fwd)
        self.adjacencyList[fromId].append((toId, fwd))
        self._edgeMap[(fromId, toId)] = fwd

        if not isDirected:
            rev = Edge(toNode, fromNode, isDirected=isDirected, **kwargs)
            self.edges.append(rev)
            self.adjacencyList[toId].append((fromId, rev))
            self._edgeMap[(toId, fromId)] = rev

        return fwd

    # ------------------------------------------------------------------ query
    def getEdge(self, fromId: int, toId: int) -> Edge | None:
        return self._edgeMap.get((fromId, toId))

    def getNeighbors(self, nodeId: int) -> list[tuple[int, Edge]]:
        return self.adjacencyList.get(nodeId, [])

    def getAllNodes(self) -> list[Node]:
        return list(self.nodes.values())

    def getAllEdges(self) -> list[Edge]:
        return self.edges

    def hasPath(self, startId: int, goalId: int) -> bool:
        """BFS connectivity check."""
        if startId == goalId:
            return True
        visited = {startId}
        queue   = [startId]
        while queue:
            cur = queue.pop(0)
            for nid, _ in self.adjacencyList.get(cur, []):
                if nid == goalId:
                    return True
                if nid not in visited:
                    visited.add(nid)
                    queue.append(nid)
        return False
