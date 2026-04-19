class DeadlockHandler:
    """
    Detects and resolves deadlocks using a wait-for graph.

    Fix over original:
    - _findCycles used a shared `path` list across all DFS calls, causing
      false positives and missed cycles.  Now uses a proper per-DFS stack.
    - resolveDeadlocks picks the lowest-priority robot in each cycle and
      forces it to replan, also releasing its current reservation so the
      cycle can break.
    """

    def __init__(self, robotManager, reservationSystem):
        self.robotManager      = robotManager
        self.reservationSystem = reservationSystem

    # ---------------------------------------------------------- detection
    def detectDeadlocks(self) -> list[list[int]]:
        """Return a list of cycles found in the robot wait-for graph."""
        waitFor = self._buildWaitForGraph()
        return self._findCycles(waitFor)

    def _buildWaitForGraph(self) -> dict[int, list[int]]:
        """
        Robot A waits for robot B  ↔  A is WAITING for a lane that B holds.
        """
        graph = {}
        robots = self.robotManager.getAllRobots()

        for robot in robots:
            if robot.status not in ("WAITING", "BLOCKED"):
                continue
            if robot.nextNode is None:
                continue

            edge = robot.graph.getEdge(robot.currentNode, robot.nextNode)
            if edge is None:
                continue

            # Who holds a reservation on the edge this robot wants?
            key = (robot.currentNode, robot.nextNode)
            holders = self.reservationSystem.getReservations().get(key, [])

            waitingFor = [
                rid for rid in holders if rid != robot.robotId
            ]
            if waitingFor:
                graph[robot.robotId] = waitingFor

        return graph

    def _findCycles(self, graph: dict) -> list[list[int]]:
        """
        Iterative DFS cycle detection.
        Returns unique cycles (each cycle is a list of robot IDs).
        """
        visited  = set()
        cycles   = []

        def dfs(start):
            stack     = [(start, [start], {start})]
            while stack:
                node, path, pathSet = stack.pop()
                for neighbour in graph.get(node, []):
                    if neighbour == start and len(path) > 1:
                        # Cycle back to origin
                        cycles.append(list(path))
                    elif neighbour not in pathSet and neighbour not in visited:
                        stack.append((neighbour, path + [neighbour], pathSet | {neighbour}))

        for node in list(graph.keys()):
            if node not in visited:
                dfs(node)
                visited.add(node)

        # Deduplicate cycles (rotations of same cycle are equal)
        unique = []
        seen   = set()
        for c in cycles:
            key = frozenset(c)
            if key not in seen:
                seen.add(key)
                unique.append(c)

        return unique

    # ---------------------------------------------------------- resolution
    def resolveDeadlocks(self, cycles: list[list[int]]) -> list[int]:
        """
        For each deadlock cycle, force the lowest-priority robot to replan.
        We release its reservation so the cycle can immediately break.
        """
        resolved = []
        for cycle in cycles:
            cycleRobots = [self.robotManager.getRobot(rid) for rid in cycle
                           if self.robotManager.getRobot(rid) is not None]
            if not cycleRobots:
                continue

            victim = min(cycleRobots, key=lambda r: r.priorityLevel)

            # Release reservation on the edge the victim was trying to enter
            if victim.nextNode is not None:
                self.reservationSystem.releaseReservation(
                    victim.currentNode, victim.nextNode, victim.robotId
                )
                victim.nextNode = None

            victim.status         = "BLOCKED"
            victim.replanRequired = True
            resolved.append(victim.robotId)

        return resolved
