# ─────────────────────────────────────────────
#  System Constants
# ─────────────────────────────────────────────

# Window
WINDOW_WIDTH  = 900
WINDOW_HEIGHT = 900
FPS           = 60

# Colors (RGB)
COLOR_BACKGROUND     = (12, 14, 18)
COLOR_NODE           = (80, 90, 110)
COLOR_NODE_HIGHLIGHT = (140, 160, 200)
COLOR_TEXT           = (210, 220, 235)
COLOR_TEXT_DIM       = (100, 110, 130)
COLOR_EDGE_LOW       = (46,  204, 113)   # green  – free
COLOR_EDGE_MEDIUM    = (241, 196,  15)   # yellow – moderate
COLOR_EDGE_HIGH      = (231,  76,  60)   # red    – congested

COLOR_ROBOT_MOVING  = (52, 152, 219)    # blue
COLOR_ROBOT_WAITING = (230, 126,  34)   # orange
COLOR_ROBOT_BLOCKED = (192,  57,  43)   # dark-red
COLOR_ROBOT_ARRIVED = (39,  174,  96)   # green

# Robot
ROBOT_RADIUS         = 9
ROBOT_SPEED_DEFAULT  = 80.0   # pixels/second
MIN_SAFETY_DISTANCE  = 20.0

# Path planning weights
ALPHA_CONGESTION = 50.0
BETA_SAFETY      = 30.0

# Simulation
SIM_STEP_TIME    = 1.0 / FPS   # matches render rate
CAPACITY_DEFAULT = 1   # one robot per lane at a time – prevents visual overlap
DEADLOCK_CHECK_INTERVAL = 30   # steps between deadlock scans

# Robot statuses
STATUS_MOVING  = "MOVING"
STATUS_WAITING = "WAITING"
STATUS_BLOCKED = "BLOCKED"
STATUS_ARRIVED = "ARRIVED"

# Lane types
LANE_NORMAL      = "Normal"
LANE_NARROW      = "Narrow"
LANE_INTERSECTION = "Intersection"
LANE_HUMAN_ZONE  = "HumanZone"
