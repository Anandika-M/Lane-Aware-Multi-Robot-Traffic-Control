class Node:
    """A waypoint / intersection in the lane graph."""

    def __init__(self, nodeId: int, xCoord: float, yCoord: float):
        self.nodeId  = nodeId
        self.xCoord  = xCoord
        self.yCoord  = yCoord

    def getPos(self) -> tuple:
        return (self.xCoord, self.yCoord)

    def __repr__(self) -> str:
        return f"Node({self.nodeId}, {self.xCoord}, {self.yCoord})"
