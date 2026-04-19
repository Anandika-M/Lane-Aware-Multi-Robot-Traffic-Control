class ReservationSystem:
    """
    Tracks lane reservations so that capacity limits are enforced.

    Fix over original:
    - reservations[key] is always a list (was sometimes initialised
      as an empty dict entry but appended to without creation).
    - releaseReservation is now called correctly by Robot._move on arrival.
    """

    def __init__(self, graph):
        self.graph = graph
        # (fromId, toId) → [robotId, ...]
        self._reservations: dict[tuple[int, int], list[int]] = {}

    # ---------------------------------------------------------------- internal
    def _key(self, fromId: int, toId: int) -> tuple[int, int]:
        return (fromId, toId)

    # -------------------------------------------------------------- public API
    def requestReservation(self, fromId: int, toId: int, robotId: int) -> bool:
        """
        Try to reserve the lane (fromId → toId) for robotId.
        Returns True on success, False if at capacity.
        """
        edge = self.graph.getEdge(fromId, toId)
        if edge is None:
            return False

        if not edge.isReservationRequired:
            return True

        key = self._key(fromId, toId)
        holders = self._reservations.setdefault(key, [])

        # Already reserved by this robot – idempotent OK
        if robotId in holders:
            return True

        if len(holders) < edge.capacity:
            holders.append(robotId)
            return True

        return False

    def releaseReservation(self, fromId: int, toId: int, robotId: int) -> bool:
        """Release the reservation held by robotId on lane fromId → toId."""
        key = self._key(fromId, toId)
        holders = self._reservations.get(key, [])
        if robotId in holders:
            holders.remove(robotId)
            if not holders:
                del self._reservations[key]
            return True
        return False

    def isReservedBy(self, fromId: int, toId: int, robotId: int) -> bool:
        return robotId in self._reservations.get(self._key(fromId, toId), [])

    def getOccupancyCount(self, fromId: int, toId: int) -> int:
        return len(self._reservations.get(self._key(fromId, toId), []))

    def getReservations(self) -> dict:
        """Read-only snapshot for debugging / deadlock detection."""
        return {k: list(v) for k, v in self._reservations.items()}
