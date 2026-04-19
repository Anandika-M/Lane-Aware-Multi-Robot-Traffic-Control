import pygame
import math
from utils.constants import (
    WINDOW_WIDTH, WINDOW_HEIGHT, FPS,
    COLOR_BACKGROUND, COLOR_NODE, COLOR_NODE_HIGHLIGHT,
    COLOR_TEXT, COLOR_TEXT_DIM,
    COLOR_ROBOT_MOVING, COLOR_ROBOT_WAITING, COLOR_ROBOT_BLOCKED, COLOR_ROBOT_ARRIVED,
    ROBOT_RADIUS,
    STATUS_MOVING, STATUS_WAITING, STATUS_BLOCKED, STATUS_ARRIVED,
)
from utils.helpers import interpolateColor, lerpColor


# ── Status → colour map ───────────────────────────────────────────────────────
_STATUS_COLOR = {
    STATUS_MOVING:  COLOR_ROBOT_MOVING,
    STATUS_WAITING: COLOR_ROBOT_WAITING,
    STATUS_BLOCKED: COLOR_ROBOT_BLOCKED,
    STATUS_ARRIVED: COLOR_ROBOT_ARRIVED,
}

# ── Panel layout ──────────────────────────────────────────────────────────────
PANEL_W     = 200          # right-side info panel width
CANVAS_W    = WINDOW_WIDTH - PANEL_W
CANVAS_H    = WINDOW_HEIGHT


class PygameVisualizer:
    """
    Renders the lane graph heatmap, robot positions, and metrics.

    Fixes / improvements over original
    ────────────────────────────────────
    1. Robot position is always (int, int) — avoids pygame coord errors.
    2. Arrow drawn only when edge is long enough to avoid zero-length
       triangles that triggered a pygame polygon error.
    3. Each robot gets a stable colour derived from its ID (seeded random
       called once at construction, not every frame).
    4. Overlay panel shows per-status counts, deadlock counter, and a
       mini congestion legend.
    5. Arrived robots are drawn with a different colour and a small checkmark
       so it's visually obvious they completed their trip.
    6. Node rendering uses a highlight colour for nodes that currently have
       a robot sitting on them.
    7. Edge thickness capped sensibly and grows with normalised usageCount
       so early-sim edges aren't invisible.
    """

    def __init__(self, simulator):
        pygame.init()
        pygame.display.set_caption("Lane-Aware Multi-Robot Traffic Control")

        self.simulator = simulator
        self.screen    = pygame.display.set_mode((WINDOW_WIDTH, WINDOW_HEIGHT))
        self.clock     = pygame.time.Clock()

        # Fonts
        self.fontSm  = pygame.font.SysFont("Consolas", 13)
        self.fontMd  = pygame.font.SysFont("Consolas", 15, bold=True)
        self.fontLg  = pygame.font.SysFont("Consolas", 17, bold=True)

        # Pre-compute stable robot colours (seeded by ID once)
        import random
        self._robotColors: dict[int, tuple] = {}
        for robot in self.simulator.robotManager.getAllRobots():
            rng = random.Random(robot.robotId * 1337)
            self._robotColors[robot.robotId] = (
                rng.randint(80, 220),
                rng.randint(80, 220),
                rng.randint(80, 220),
            )

        # Track max usage for normalisation
        self._maxUsage: int = 1

        # Pause flag
        self._paused: bool = False

    # ─────────────────────────────────────────────────────────── main loop
    def run(self) -> None:
        running = True
        while running:
            dt = self.clock.tick(FPS) / 1000.0   # seconds

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    elif event.key == pygame.K_p:
                        self._paused = not self._paused

            if not self._paused:
                self.simulator.step(dt)

            self._render()

        pygame.quit()

    # ─────────────────────────────────────────────────────────── render
    def _render(self) -> None:
        self.screen.fill(COLOR_BACKGROUND)

        # Keep clip to canvas area while drawing graph
        self.screen.set_clip(pygame.Rect(0, 0, CANVAS_W, CANVAS_H))
        self._drawEdges()
        self._drawNodes()
        self._drawRobots()
        self.screen.set_clip(None)

        # Right panel (no clip)
        self._drawPanel()

        # Pause notice
        if self._paused:
            surf = self.fontLg.render("  PAUSED  (P to resume)  ", True,
                                       (20, 20, 30), (241, 196, 15))
            self.screen.blit(surf, (CANVAS_W // 2 - surf.get_width() // 2, 10))

        pygame.display.flip()

    # ─────────────────────────────────────────────────────────── edges
    def _drawEdges(self) -> None:
        allEdges = self.simulator.graph.getAllEdges()

        if allEdges:
            self._maxUsage = max(1, max(e.usageCount for e in allEdges))

        for edge in allEdges:
            sx, sy = int(edge.fromNode.xCoord), int(edge.fromNode.yCoord)
            ex, ey = int(edge.toNode.xCoord),   int(edge.toNode.yCoord)

            # ── Heatmap colour ─────────────────────────────────────
            # With capacity=1, congestionScore is binary (0.0 or 1.0),
            # so using it alone gives only green or red — never yellow.
            # Fix: blend live occupancy (40%) with a historical heat (60%)
            # derived from usageCount so lanes warm up gradually:
            #   low traffic  → green
            #   medium traffic → yellow
            #   heavy traffic  → red
            historicalHeat = min(1.0, edge.usageCount / max(1, self._maxUsage))
            blendedScore   = 0.4 * edge.congestionScore + 0.6 * historicalHeat
            color          = interpolateColor(blendedScore)

            normUsage = edge.usageCount / self._maxUsage
            thickness = max(2, int(2 + normUsage * 6))   # 2 – 8 px

            pygame.draw.line(self.screen, color, (sx, sy), (ex, ey), thickness)
            self._drawArrow((sx, sy), (ex, ey), color)

    def _drawArrow(self, start: tuple, end: tuple, color: tuple) -> None:
        """Small directional arrow on the edge, skipped if edge is too short."""
        dx = end[0] - start[0]
        dy = end[1] - start[1]
        length = math.hypot(dx, dy)

        if length < 30:
            return   # FIX: avoid zero-length triangle / degenerate polygon

        angle     = math.atan2(dy, dx)
        arrowDist = min(length * 0.4, 35)

        ax = start[0] + math.cos(angle) * arrowDist
        ay = start[1] + math.sin(angle) * arrowDist

        size = 7
        p1   = (ax, ay)
        p2   = (ax - size * math.cos(angle - math.pi / 6),
                ay - size * math.sin(angle - math.pi / 6))
        p3   = (ax - size * math.cos(angle + math.pi / 6),
                ay - size * math.sin(angle + math.pi / 6))

        pygame.draw.polygon(self.screen, color, [p1, p2, p3])

    # ─────────────────────────────────────────────────────────── nodes
    def _drawNodes(self) -> None:
        # Determine which nodes have a robot currently on them
        occupiedNodes: set[int] = set()
        for robot in self.simulator.robotManager.getAllRobots():
            if robot.nextNode is None:   # robot is sitting at currentNode
                occupiedNodes.add(robot.currentNode)

        for node in self.simulator.graph.getAllNodes():
            color  = COLOR_NODE_HIGHLIGHT if node.nodeId in occupiedNodes else COLOR_NODE
            cx, cy = int(node.xCoord), int(node.yCoord)

            pygame.draw.circle(self.screen, color, (cx, cy), 7)
            pygame.draw.circle(self.screen, (30, 35, 45), (cx, cy), 7, 1)  # outline

            tag = self.fontSm.render(str(node.nodeId), True, COLOR_TEXT_DIM)
            self.screen.blit(tag, (cx + 9, cy - 9))

    # ─────────────────────────────────────────────────────────── robots
    def _drawRobots(self) -> None:
        import math

        # Group robots by their raw pixel position so we can fan them out
        # when multiple robots sit at the exact same node.
        posGroups: dict[tuple[int,int], list] = {}
        for robot in self.simulator.robotManager.getAllRobots():
            key = (int(robot.position[0]), int(robot.position[1]))
            posGroups.setdefault(key, []).append(robot)

        for (bx, by), robots in posGroups.items():
            n = len(robots)
            for idx, robot in enumerate(robots):
                # Fan robots out in a small circle around the base position
                # so they're never drawn on top of each other.
                if n > 1:
                    angle  = (2 * math.pi / n) * idx - math.pi / 2
                    offset = ROBOT_RADIUS * 1.6   # gap between circles
                    px = int(bx + math.cos(angle) * offset)
                    py = int(by + math.sin(angle) * offset)
                else:
                    px, py = bx, by

                # Pick colour by status
                if robot.status in (STATUS_WAITING, STATUS_BLOCKED, STATUS_ARRIVED):
                    color = _STATUS_COLOR[robot.status]
                else:
                    color = self._robotColors.get(robot.robotId, COLOR_ROBOT_MOVING)

                # Shadow
                pygame.draw.circle(self.screen, (0, 0, 0), (px + 2, py + 2), ROBOT_RADIUS)

                # Body
                pygame.draw.circle(self.screen, color, (px, py), ROBOT_RADIUS)

                # White ring for arrived robots
                if robot.status == STATUS_ARRIVED:
                    pygame.draw.circle(self.screen, (255, 255, 255),
                                       (px, py), ROBOT_RADIUS, 2)

                # Robot ID label
                label = self.fontSm.render(f"R{robot.robotId}", True, (255, 255, 255))
                self.screen.blit(label, (px - label.get_width() // 2,
                                         py - ROBOT_RADIUS - 14))

    # ─────────────────────────────────────────────────────────── panel
    def _drawPanel(self) -> None:
        """Right-hand metrics panel."""
        panelRect = pygame.Rect(CANVAS_W, 0, PANEL_W, WINDOW_HEIGHT)
        pygame.draw.rect(self.screen, (18, 22, 30), panelRect)
        pygame.draw.line(self.screen, (40, 50, 70),
                         (CANVAS_W, 0), (CANVAS_W, WINDOW_HEIGHT), 1)

        metrics = self.simulator.getMetrics()
        x, y    = CANVAS_W + 12, 14

        def heading(text: str) -> None:
            nonlocal y
            surf = self.fontMd.render(text, True, (140, 160, 200))
            self.screen.blit(surf, (x, y))
            y += surf.get_height() + 4
            pygame.draw.line(self.screen, (40, 50, 70),
                             (x, y), (x + PANEL_W - 24, y), 1)
            y += 6

        def row(label: str, value: str, valueColor: tuple = COLOR_TEXT) -> None:
            nonlocal y
            lSurf = self.fontSm.render(label, True, COLOR_TEXT_DIM)
            vSurf = self.fontSm.render(value, True, valueColor)
            self.screen.blit(lSurf, (x, y))
            self.screen.blit(vSurf, (x + PANEL_W - 24 - vSurf.get_width(), y))
            y += lSurf.get_height() + 5

        # ── Title ─────────────────────────────────────────────────────
        title = self.fontLg.render("TRAFFIC SIM", True, (200, 215, 240))
        self.screen.blit(title, (CANVAS_W + (PANEL_W - title.get_width()) // 2, y))
        y += title.get_height() + 14

        # ── Simulation ────────────────────────────────────────────────
        heading("SIMULATION")
        row("Step",   str(metrics["step"]))
        row("Time",   f"{metrics['time']:.1f}s")
        if self._paused:
            row("State", "PAUSED", (241, 196, 15))
        else:
            row("State", "RUNNING", (46, 204, 113))
        y += 6

        # ── Traffic ───────────────────────────────────────────────────
        heading("TRAFFIC")
        cong      = metrics["avgCongestion"]
        congColor = interpolateColor(cong)
        row("Avg Congestion", f"{cong:.2f}", congColor)
        row("Deadlocks",      str(metrics["deadlocks"]),
            (231, 76, 60) if metrics["deadlocks"] > 0 else COLOR_TEXT)
        y += 6

        # ── Robots ────────────────────────────────────────────────────
        heading("ROBOTS")
        row("Total",   str(metrics["robots"]))
        sc = metrics["statusCounts"]
        row("Moving",  str(sc.get(STATUS_MOVING,  0)), COLOR_ROBOT_MOVING)
        row("Waiting", str(sc.get(STATUS_WAITING, 0)), COLOR_ROBOT_WAITING)
        row("Blocked", str(sc.get(STATUS_BLOCKED, 0)), COLOR_ROBOT_BLOCKED)
        row("Arrived", str(sc.get(STATUS_ARRIVED, 0)), COLOR_ROBOT_ARRIVED)
        y += 6

        # ── Performance ───────────────────────────────────────────────
        heading("PERFORMANCE")
        row("Trips Done", str(metrics["completedTrips"]))
        row("Total Delay", f"{metrics['totalDelay']:.1f}s")
        y += 6

        # ── Legend ────────────────────────────────────────────────────
        heading("HEATMAP KEY")
        self._drawLegend(x, y)

    def _drawLegend(self, x: int, y: int) -> None:
        labels = [
            ("Free",     interpolateColor(0.0)),
            ("Moderate", interpolateColor(0.5)),
            ("Congested",interpolateColor(1.0)),
        ]
        for label, color in labels:
            pygame.draw.rect(self.screen, color,
                             pygame.Rect(x, y + 3, 12, 12))
            surf = self.fontSm.render(label, True, COLOR_TEXT_DIM)
            self.screen.blit(surf, (x + 18, y))
            y += surf.get_height() + 6

        # Status dot legend
        y += 6
        statusLabels = [
            ("Moving",  COLOR_ROBOT_MOVING),
            ("Waiting", COLOR_ROBOT_WAITING),
            ("Blocked", COLOR_ROBOT_BLOCKED),
            ("Arrived", COLOR_ROBOT_ARRIVED),
        ]
        for label, color in statusLabels:
            pygame.draw.circle(self.screen, color, (x + 6, y + 6), 6)
            surf = self.fontSm.render(label, True, COLOR_TEXT_DIM)
            self.screen.blit(surf, (x + 18, y))
            y += surf.get_height() + 6

        # Controls hint at bottom
        y = WINDOW_HEIGHT - 50
        hint = self.fontSm.render("P  pause / resume", True, COLOR_TEXT_DIM)
        self.screen.blit(hint, (CANVAS_W + 12, y))
        hint2 = self.fontSm.render("ESC  quit", True, COLOR_TEXT_DIM)
        self.screen.blit(hint2, (CANVAS_W + 12, y + 18))
