"""Arena geometry, shared by the world generator, the planner and the evaluator.

The rules (v1.4, 6.3) give: flat arena about 8 x 6 m with walls, a start zone, a task-card
stand, three pickup stations (70 x 70 cm boxes), two drop-off stations, an obstacle zone and
a 60 x 80 cm parking bay. The exact drawing is published at training, so the positions below
are our own assumption and will be replaced then.

Frame: origin at the arena centre, x to the east, y to the north, metres, yaw in radians.
"""
from dataclasses import dataclass

ARENA_X = 8.0
ARENA_Y = 6.0
WALL_T = 0.1          # wall thickness
WALL_H = 0.4

ROBOT_LENGTH = 0.50   # along the heading
ROBOT_WIDTH = 0.49
TOP_SPEED = 0.7       # m/s


@dataclass(frozen=True)
class Zone:
    name: str
    x: float          # centre
    y: float
    sx: float         # size along x
    sy: float         # size along y
    yaw: float = 0.0  # heading the robot should have when it stops inside


START = Zone("start", -3.3, -2.3, 0.9, 0.9, 0.0)
CARD_STAND = (-2.3, -2.95)          # task card on the south wall, read from the start area
CARD_VIEW = Zone("card_view", -2.3, -2.15, 0.7, 0.7, -1.5708)

PICKUPS = [
    Zone("pickup_0", -2.0, 2.0, 0.7, 0.7, 1.5708),
    Zone("pickup_1", 0.0, 2.0, 0.7, 0.7, 1.5708),
    Zone("pickup_2", 2.0, 2.0, 0.7, 0.7, 1.5708),
]
DROPOFFS = [
    Zone("dropoff_0", 3.45, 1.0, 0.7, 0.7, 0.0),
    Zone("dropoff_1", 3.45, -0.6, 0.7, 0.7, 0.0),
]
# 60 cm wide (across the robot), 80 cm long (along the robot); the robot drives in heading east.
PARK_BAY = Zone("park_bay", 2.0, -2.5, 0.8, 0.6, 0.0)

OBSTACLE_ZONE = Zone("obstacle_zone", 0.0, 0.0, 3.0, 2.4)
STATIC_OBSTACLE_SIZE = 0.3   # footprint (m)
MOVER_SIZE = 0.35
OBSTACLE_HEIGHT = 0.45       # taller than the LiDAR plane (0.32 m) so the 2D scan sees it
ITEM_SIZE = 0.25
ITEM_HEIGHT = 0.4

# item boxes behind each pickup station: (tag id, colour name, rgb)
ITEMS = [
    (10, "red", (0.85, 0.1, 0.1)),
    (11, "green", (0.1, 0.7, 0.2)),
    (12, "blue", (0.1, 0.3, 0.9)),
]


def item_xy(station_index: int) -> tuple[float, float]:
    """Centre of the item box that belongs to a pickup station (against the north wall)."""
    st = PICKUPS[station_index]
    return st.x, ARENA_Y / 2 - ITEM_SIZE / 2 - 0.075


def task_card_id(pickup: int, dropoff: int) -> int:
    return 2 * pickup + dropoff


def decode_task_card(tag_id: int) -> tuple[int, int]:
    return tag_id // 2, tag_id % 2

# Pioneer 3-AT wheels (from the Webots PROTO): centres at (±0.1331, ±0.197) m, radius 0.11 m, width 0.095 m.
WHEEL_CENTRES = [(0.1331, 0.197), (-0.1331, 0.197), (0.1331, -0.197), (-0.1331, -0.197)]
WHEEL_HALF_LEN = 0.11
WHEEL_HALF_WIDTH = 0.0475


def wheel_corners(x, y, yaw):
    """Ground-contact rectangles of the four wheels in the world frame: list of 4x2 arrays."""
    import math
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for wx, wy in WHEEL_CENTRES:
        pts = []
        for dx, dy in ((1, 1), (1, -1), (-1, -1), (-1, 1)):
            px, py = wx + dx * WHEEL_HALF_LEN, wy + dy * WHEEL_HALF_WIDTH
            pts.append((x + c * px - s * py, y + s * px + c * py))
        out.append(pts)
    return out


def footprint_corners(x, y, yaw):
    import math
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = ROBOT_LENGTH / 2, ROBOT_WIDTH / 2
    return [(x + c * px - s * py, y + s * px + c * py) for px, py in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]


def inside(zone, pts, margin=0.0):
    """True if every point lies inside the (axis-aligned) zone shrunk by `margin`."""
    return all(abs(px - zone.x) <= zone.sx / 2 - margin and abs(py - zone.y) <= zone.sy / 2 - margin for px, py in pts)
