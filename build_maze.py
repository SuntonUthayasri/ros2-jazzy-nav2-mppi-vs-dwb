import json
import math
import pathlib
import re
import xml.dom.minidom as minidom
import yaml

ws = pathlib.Path.home() / "nav2_mppi_ws"
maps_dir = ws / "maps"
maps_dir.mkdir(parents=True, exist_ok=True)

launch_txt = pathlib.Path(
    "/opt/ros/jazzy/share/nav2_bringup/launch/tb3_simulation_launch.py"
).read_text()

def get_default(name, fallback):
    m = re.search(rf"['\"]{name}['\"][^)]*?default(?:_value)?\s*=\s*['\"]([^'\"]+)['\"]", launch_txt, re.S)
    return float(m.group(1)) if m else fallback

# Spawn cell (0,0) center matches tb3_simulation_launch.py defaults
x0 = get_default("x_pose", -2.0)
y0 = get_default("y_pose", -0.5)
yaw0 = 0.0  # Face +X straight down the entrance corridor

cols, rows = 5, 4
cell = 1.60      # center-to-center cell pitch (1.46 m clear hallway width)
wall_t = 0.14    # wall thickness (m)
wall_h = 1.00    # wall height (m)
res = 0.05       # map resolution (m/pixel)
pad = 0.80       # outer gray margin (m)

# Interior walls: h_walls = (row, col) on bottom edge of cell (row, col)
#                 v_walls = (row, col) on left edge of cell (row, col)
h_walls = {(1, 1), (1, 3), (2, 0), (2, 3), (3, 2), (3, 4)}
v_walls = {(0, 3), (1, 2), (2, 2), (2, 4), (3, 1)}

walls = []
def add_h(r, c):
    bx0 = x0 + (c - 0.5) * cell - wall_t / 2
    bx1 = x0 + (c + 0.5) * cell + wall_t / 2
    by_c = y0 + (r - 0.5) * cell
    walls.append((bx0, bx1, by_c - wall_t / 2, by_c + wall_t / 2))

def add_v(r, c):
    bx_c = x0 + (c - 0.5) * cell
    by0 = y0 + (r - 0.5) * cell - wall_t / 2
    by1 = y0 + (r + 0.5) * cell + wall_t / 2
    walls.append((bx_c - wall_t / 2, bx_c + wall_t / 2, by0, by1))

for c in range(cols):
    add_h(0, c)
    add_h(rows, c)
for r in range(rows):
    add_v(r, 0)
    add_v(r, cols)
for r, c in sorted(h_walls):
    add_h(r, c)
for r, c in sorted(v_walls):
    add_v(r, c)

# --- 1) Generate perfectly aligned PGM + YAML map ---
x_min = x0 - 0.5 * cell - wall_t / 2
x_max = x0 + (cols - 0.5) * cell + wall_t / 2
y_min = y0 - 0.5 * cell - wall_t / 2
y_max = y0 + (rows - 0.5) * cell + wall_t / 2

ox = round(x_min - pad, 4)
oy = round(y_min - pad, 4)
W = int(round((x_max - x_min + 2 * pad) / res))
H = int(round((y_max - y_min + 2 * pad) / res))
pixels = bytearray([205] * (W * H))  # 205 = unknown (gray)

def fill_rect(bx0, bx1, by0, by1, val):
    y_top = oy + H * res
    px0 = max(0, min(W, int(math.floor((bx0 - ox) / res))))
    px1 = max(0, min(W, int(math.ceil((bx1 - ox) / res))))
    py0 = max(0, min(H, int(math.floor((y_top - by1) / res))))
    py1 = max(0, min(H, int(math.ceil((y_top - by0) / res))))
    for py in range(py0, py1):
        base = py * W
        for px in range(px0, px1):
            pixels[base + px] = val

fill_rect(x0 - 0.5 * cell, x0 + (cols - 0.5) * cell,
          y0 - 0.5 * cell, y0 + (rows - 0.5) * cell, 254)  # free (white)
for bx0, bx1, by0, by1 in walls:
    fill_rect(bx0, bx1, by0, by1, 0)  # occupied (black)

(maps_dir / "mini_maze.pgm").write_bytes(
    f"P5\n{W} {H}\n255\n".encode("ascii") + bytes(pixels)
)
(maps_dir / "mini_maze.yaml").write_text(
    f"image: mini_maze.pgm\n"
    f"mode: trinary\n"
    f"resolution: {res}\n"
    f"origin: [{ox}, {oy}, 0.0]\n"
    f"negate: 0\n"
    f"occupied_thresh: 0.65\n"
    f"free_thresh: 0.25\n"
)

# --- 2) Generate Gazebo world reusing Jazzy's tb3_sandbox plugins ---
base_world = pathlib.Path(
    "/opt/ros/jazzy/share/nav2_minimal_tb3_sim/worlds/tb3_sandbox.sdf.xacro"
).read_text()
doc = minidom.parseString(base_world)
world_nodes = doc.getElementsByTagName("world")
if not world_nodes:
    raise RuntimeError("No <world> tag found in tb3_sandbox.sdf.xacro")
world = world_nodes[0]

removed, kept = [], []
has_ground = False
for node in list(world.childNodes):
    if node.nodeType != node.ELEMENT_NODE:
        continue
    if node.tagName == "model":
        name = node.getAttribute("name")
        if "ground" in name.lower():
            has_ground = True
            kept.append(f"model:{name}")
        else:
            world.removeChild(node)
            removed.append(f"model:{name}")
    elif node.tagName == "include":
        if "ground" in node.toxml().lower():
            has_ground = True
            kept.append("include:ground")
        else:
            world.removeChild(node)
            removed.append("include:non-ground")

parts = ['<model name="mini_maze"><static>true</static><link name="walls">']
for i, (bx0, bx1, by0, by1) in enumerate(walls):
    cx, cy, cz = 0.5 * (bx0 + bx1), 0.5 * (by0 + by1), wall_h / 2.0
    sx, sy, sz = bx1 - bx0, by1 - by0, wall_h
    parts.append(
        f'<collision name="w{i}_c"><pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>'
        f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry></collision>'
        f'<visual name="w{i}_v"><pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>'
        f'<geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>'
        f'<material><ambient>0.22 0.28 0.36 1</ambient>'
        f'<diffuse>0.32 0.40 0.52 1</diffuse>'
        f'<specular>0.1 0.1 0.1 1</specular></material></visual>'
    )
parts.append('</link></model>')
maze_el = minidom.parseString("".join(parts)).documentElement
world.appendChild(doc.importNode(maze_el, True))

if not has_ground:
    gp_xml = (
        '<model name="ground_plane"><static>true</static><link name="link">'
        '<collision name="collision"><geometry><plane>'
        '<normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>'
        '<visual name="visual"><geometry><plane>'
        '<normal>0 0 1</normal><size>40 40</size></plane></geometry>'
        '<material><ambient>0.82 0.82 0.82 1</ambient>'
        '<diffuse>0.82 0.82 0.82 1</diffuse></material></visual>'
        '</link></model>'
    )
    gp_el = minidom.parseString(gp_xml).documentElement
    world.appendChild(doc.importNode(gp_el, True))

(maps_dir / "mini_maze.sdf.xacro").write_bytes(doc.toxml(encoding="utf-8"))

# --- 3) Sync initial_pose in both YAMLs + save goal metadata ---
goal_x = round(x0 + (cols - 1) * cell, 4)
goal_y = round(y0 + (rows - 1) * cell, 4)

for fname in ("nav2_params_mppi.yaml", "nav2_params_dwb.yaml"):
    p = ws / "config" / fname
    data = yaml.safe_load(p.read_text())
    amcl = data["amcl"]["ros__parameters"]
    amcl["set_initial_pose"] = True
    amcl["initial_pose"] = {"x": x0, "y": y0, "z": 0.0, "yaw": yaw0}
    p.write_text(yaml.safe_dump(data, sort_keys=False))

meta = {
    "start": {"x": x0, "y": y0, "yaw": yaw0},
    "goal": {"x": goal_x, "y": goal_y, "yaw": 0.0},
    "wall_count": len(walls),
    "map_size_px": [W, H],
}
(maps_dir / "maze_meta.json").write_text(json.dumps(meta, indent=2))

# ASCII preview
print(f"Built mini_maze ({len(walls)} walls, {W}x{H} px map)")
print(f"World removed: {removed} | kept: {kept} | injected_ground: {not has_ground}")
print(f"Start: ({x0}, {y0}, yaw={yaw0})  ->  Goal: ({goal_x}, {goal_y}, yaw=0.0)\n")
for r in range(rows - 1, -1, -1):
    top = "+" + "".join("---+" if (r + 1 == rows or (r + 1, c) in h_walls) else "   +" for c in range(cols))
    print(top)
    mid = "|"
    for c in range(cols):
        tag = " S " if (r, c) == (0, 0) else (" G " if (r, c) == (rows - 1, cols - 1) else "   ")
        sep = "|" if (c + 1 == cols or (r, c + 1) in v_walls) else " "
        mid += tag + sep
    print(mid)
print("+" + "---+" * cols)
