"""Write worlds/delivery_arena.wbt from the geometry in lastmeter/arena.py.

Run:  .venv/bin/python tools/make_world.py
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from lastmeter import arena as A  # noqa: E402

PROTO = "https://raw.githubusercontent.com/cyberbotics/webots/76c14a842eba61ea4ac3ec9f13639304b80ef056/projects"


def floor_patch(name, x, y, sx, sy, rgb, yaw=0.0):
    r, g, b = rgb
    return f"""Pose {{
  translation {x} {y} 0.0005
  rotation 0 0 1 {yaw}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor {r} {g} {b} roughness 1 metalness 0 }}
      geometry Box {{ size {sx} {sy} 0.001 }}
    }}
  ]
}}  # {name}
"""


def outline(name, zone, rgb, w=0.03):
    """Four thin lines drawn just outside a zone, so the zone's inside is its full nominal size."""
    x, y, sx, sy = zone.x, zone.y, zone.sx, zone.sy
    parts = [
        floor_patch(f"{name}_n", x, y + sy / 2 + w / 2, sx + 2 * w, w, rgb),
        floor_patch(f"{name}_s", x, y - sy / 2 - w / 2, sx + 2 * w, w, rgb),
        floor_patch(f"{name}_e", x + sx / 2 + w / 2, y, w, sy, rgb),
        floor_patch(f"{name}_w", x - sx / 2 - w / 2, y, w, sy, rgb),
    ]
    return "".join(parts)


def tag_plate(tag_id, x, y, z, yaw, size=0.16):
    """A thin plate carrying an AprilTag texture; the tag faces +x of its own frame."""
    return f"""Pose {{
      translation {x} {y} {z}
      rotation 0 0 1 {yaw}
      children [
        Shape {{
          appearance PBRAppearance {{
            baseColorMap ImageTexture {{ url [ "textures/tag36h11_{tag_id:02d}.png" ] filtering 0 }}
            roughness 1 metalness 0
          }}
          geometry Box {{ size 0.004 {size} {size} }}
        }}
      ]
    }}"""


def item_box(i, station):
    tag_id, colour, (r, g, b) = A.ITEMS[i]
    x, y = A.item_xy(i)
    s, h = A.ITEM_SIZE, A.ITEM_HEIGHT
    return f"""DEF ITEM_{i} Solid {{
  translation {x} {y} {h / 2}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor {r} {g} {b} roughness 1 metalness 0 }}
      geometry Box {{ size {s} {s} {h} }}
    }}
    {tag_plate(tag_id, 0, -s / 2 - 0.003, 0.0, -1.5708)}
  ]
  name "item_{colour}"
  boundingObject Box {{ size {s} {s} {h} }}
}}
"""


def obstacle(defname, x, y, size, rgb, height=None):
    r, g, b = rgb
    h = height or size
    return f"""DEF {defname} Solid {{
  translation {x} {y} {h / 2}
  children [
    Shape {{
      appearance PBRAppearance {{ baseColor {r} {g} {b} roughness 1 metalness 0 }}
      geometry Box {{ size {size} {size} {h} }}
    }}
  ]
  name "{defname.lower()}"
  boundingObject Box {{ size {size} {size} {h} }}
}}
"""


def walls() -> str:
    t, h = A.WALL_T, A.WALL_H
    hx, hy = A.ARENA_X / 2 + t / 2, A.ARENA_Y / 2 + t / 2
    specs = [("n", 0, hy, A.ARENA_X + 2 * t, t), ("s", 0, -hy, A.ARENA_X + 2 * t, t),
             ("e", hx, 0, t, A.ARENA_Y), ("w", -hx, 0, t, A.ARENA_Y)]
    out = []
    for name, x, y, sx, sy in specs:
        out.append(f"""DEF WALL_{name.upper()} Solid {{
  translation {x} {y} {h / 2}
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.8 0.8 0.78 roughness 1 metalness 0 }} geometry Box {{ size {sx} {sy} {h} }} }} ]
  name "wall_{name}"
  boundingObject Box {{ size {sx} {sy} {h} }}
}}
""")
    return "".join(out)


def world() -> str:
    out = [f"""#VRML_SIM R2025a utf8

EXTERNPROTO "../protos/pioneer3/Pioneer3at.proto"

WorldInfo {{
  info [ "Last Meter Sim: Track B delivery arena (layout assumed until the official drawing is published)." ]
  title "Last Meter Sim"
  basicTimeStep 16
}}
Viewpoint {{
  orientation -0.4682 0.4682 0.7493 1.8554
  position -0.000 -5.341 10.336
}}
Background {{ skyColor [ 0.85 0.88 0.92 ] }}
DirectionalLight {{ direction -0.3 0.4 -1 intensity 2.5 castShadows FALSE }}
DirectionalLight {{ direction 0.4 -0.3 -1 intensity 1.2 castShadows FALSE }}
DEF FLOOR Solid {{
  translation 0 0 -0.01
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.55 0.55 0.55 roughness 1 metalness 0 }} geometry Box {{ size {A.ARENA_X} {A.ARENA_Y} 0.02 }} }} ]
  name "floor"
  boundingObject Box {{ size {A.ARENA_X} {A.ARENA_Y} 0.02 }}
}}
{walls()}"""]
    # floor markings
    out.append(floor_patch("start", A.START.x, A.START.y, A.START.sx, A.START.sy, (0.75, 0.9, 0.75)))
    for z in A.PICKUPS:
        out.append(outline(z.name, z, (0.95, 0.75, 0.1)))
    for z in A.DROPOFFS:
        out.append(outline(z.name, z, (0.2, 0.5, 0.95)))
    out.append(outline("park_bay", A.PARK_BAY, (0.95, 0.95, 0.95), w=0.025))
    oz = A.OBSTACLE_ZONE
    out.append(floor_patch("obstacle_zone", oz.x, oz.y, oz.sx, oz.sy, (0.93, 0.88, 0.8)))

    # task card stand on the south wall, tag faces north (+y)
    cx, cy = A.CARD_STAND
    out.append(f"""DEF CARD_STAND Solid {{
  translation {cx} {cy} 0
  children [
    Pose {{ translation 0 0 0.2 children [ Shape {{ appearance PBRAppearance {{ baseColor 0.3 0.3 0.3 }} geometry Box {{ size 0.3 0.04 0.4 }} }} ] }}
    DEF CARD_TAG {tag_plate(0, 0, 0.023, 0.3, 1.5708, 0.2)}
  ]
  name "card_stand"
  boundingObject Pose {{ translation 0 0 0.2 children [ Box {{ size 0.3 0.04 0.4 }} ] }}
}}
""")
    for i, st in enumerate(A.PICKUPS):
        out.append(item_box(i, st))
    # drop-off signs on the east wall
    for z in A.DROPOFFS:
        out.append(obstacle(f"SIGN_{z.name.upper()}", z.x + z.sx / 2 + 0.15, z.y, 0.2, (0.2, 0.5, 0.95)))

    # static obstacles and the moving box (the referee moves them)
    for k, (x, y) in enumerate([(-0.8, 0.5), (0.3, -0.6), (0.9, 0.7)]):
        out.append(obstacle(f"OBS_{k}", x, y, A.STATIC_OBSTACLE_SIZE, (0.6, 0.45, 0.3), A.OBSTACLE_HEIGHT))
    out.append(obstacle("MOVER", 0.0, 1.6, A.MOVER_SIZE, (0.95, 0.5, 0.1), A.OBSTACLE_HEIGHT))

    # the AGV: Pioneer 3-AT with an M10P-like LiDAR and an Astra-like RGB-D camera
    out.append(f"""DEF AGV Pioneer3at {{
  translation {A.START.x} {A.START.y} 0
  rotation 0 0 1 {A.START.yaw}
  controller "agv"
  controllerArgs [ "teleop" ]
  extensionSlot [
    Lidar {{
      translation 0 0 0.32
      name "lidar"
      horizontalResolution 1636
      fieldOfView 6.2832
      numberOfLayers 1
      near 0.1
      minRange 0.15
      maxRange 10
      noise 0.003
      type "fixed"
    }}
    Camera {{
      translation 0.22 0 0.14
      name "camera"
      fieldOfView 1.047
      width 640
      height 480
    }}
    RangeFinder {{
      translation 0.22 0 0.14
      name "depth"
      fieldOfView 1.047
      width 320
      height 240
      minRange 0.6
      maxRange 8
    }}
    Receiver {{
      name "truth"
      channel 7
    }}
    Emitter {{
      name "status"
      channel 8
      range -1
    }}
  ]
}}
DEF REFEREE Robot {{
  name "referee"
  controller "referee"
  controllerArgs [ ]
  supervisor TRUE
  children [
    Emitter {{ name "truth_tx" channel 7 range -1 }}
    Receiver {{ name "status_rx" channel 8 }}
  ]
}}
""")
    return "".join(out)


if __name__ == "__main__":
    path = ROOT / "worlds" / "delivery_arena.wbt"
    path.write_text(world())
    print("wrote", path)
