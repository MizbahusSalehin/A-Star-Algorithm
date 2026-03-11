#!/usr/bin/env python3
"""
A* Grid Router (NO same-layer overlaps) for VLSI Design Automation HW-2

This version prevents *same metal layer* overlaps by reserving every used unit
grid edge (track segment) on each routing layer. Once an edge is used by a net,
later nets are forbidden from using that exact same edge on that same layer.

Run (PowerShell / CMD):
  py .\AStar_Router_NoOverlap.py --input .\Rtest_100_250.py --output .\Rtest_100_250_route.py

Notes:
- Pins are on M1. Routing wires are on M2–M9.
- Even layers (M2,M4,M6,M8): vertical-only (±y).
- Odd layers  (M3,M5,M7,M9): horizontal-only (±x).
- Via between adjacent layers costs 2; each wire grid step costs 1.
- No same-layer overlap enforced at the *edge* level:
    * A vertical edge on M2 is (x,y)-(x,y+1) on M2
    * A horizontal edge on M3 is (x,y)-(x+1,y) on M3
  Two nets may still pass through the same (x,y) point if they use different edges,
  and vias are not blocked unless you choose to extend the model.

If a net becomes unroutable due to earlier reservations, the router will raise
an error. A simple mitigation is to change net ordering (we route longer nets first).
"""

import argparse
import importlib.util
import math
import heapq
import itertools
import pprint
from typing import Dict, List, Tuple, Optional, Any, Set

Node = Tuple[int, int, int]  # (x, y, layer_int)
Edge = Tuple[int, int, int, int, int]  # (layer_int, x1, y1, x2, y2) canonical

# ----------------------------
# Layer helpers
# ----------------------------

def layer_to_int(layer: str) -> int:
    return int(layer[1:])

def int_to_layer(i: int) -> str:
    return f"M{i}"

def default_layer_directions() -> Dict[str, str]:
    return {"M2": "V", "M3": "H", "M4": "V", "M5": "H", "M6": "V", "M7": "H", "M8": "V", "M9": "H"}

# ----------------------------
# Occupancy helpers (same-layer overlap prevention)
# ----------------------------

def canon_edge(layer_int: int, x1: int, y1: int, x2: int, y2: int) -> Edge:
    """Canonicalize an undirected unit edge so (a->b) == (b->a)."""
    if (x2, y2) < (x1, y1):
        x1, y1, x2, y2 = x2, y2, x1, y1
    return (layer_int, x1, y1, x2, y2)

def edge_used(layer_int: int, x1: int, y1: int, x2: int, y2: int, occupied_edges: Set[Edge]) -> bool:
    return canon_edge(layer_int, x1, y1, x2, y2) in occupied_edges

def reserve_path_edges(path: List[Node], occupied_edges: Set[Edge]) -> None:
    """Reserve all same-layer unit edges used by the found path."""
    for i in range(len(path) - 1):
        x1, y1, l1 = path[i]
        x2, y2, l2 = path[i + 1]
        if l1 == l2:
            # Wire edge on that layer
            occupied_edges.add(canon_edge(l1, x1, y1, x2, y2))

# ----------------------------
# A* search (3D grid)
# ----------------------------

def heuristic(a: Node, b: Node) -> int:
    (x1, y1, l1) = a
    (x2, y2, l2) = b
    return abs(x1 - x2) + abs(y1 - y2) + 2 * abs(l1 - l2)

def neighbors(n: Node, grid_size: int, occupied_edges: Set[Edge], goal_xy: Tuple[int, int]):
    """
    Generate legal neighbors (node, step_cost) with same-layer edge blocking.

    Strict M1 handling:
      - At M1: only allow via up to M2 (pins live on M1, but no wire routing).
      - From M2..M9: wire moves respect layer direction; via moves adjacent layers.
      - Optional strictness: disallow dropping back to M1 unless at goal (x,y).
        (Prevents pointless M2->M1->M2 detours; also aligns with "route on M2..M9".)
    """
    x, y, li = n
    gx, gy = goal_xy

    if li == 1:
        # only start/end pin layer: no wire moves
        yield (x, y, 2), 2
        return

    # Wire moves: check occupancy on the SAME layer edge
    if li % 2 == 0:
        # Even: vertical-only
        for ny in (y - 1, y + 1):
            if 0 <= ny < grid_size:
                if not edge_used(li, x, y, x, ny, occupied_edges):
                    yield (x, ny, li), 1
    else:
        # Odd: horizontal-only
        for nx in (x - 1, x + 1):
            if 0 <= nx < grid_size:
                if not edge_used(li, x, y, nx, y, occupied_edges):
                    yield (nx, y, li), 1

    # Via moves (adjacent layers). Keep vias allowed; not "same metal layer".
    # Disallow dropping to M1 unless we are exactly at the goal (x,y).
    if li > 1:
        if li - 1 != 1 or (x == gx and y == gy):
            yield (x, y, li - 1), 2
    if li < 9:
        yield (x, y, li + 1), 2

def astar(start: Node, goal: Node, grid_size: int, occupied_edges: Set[Edge]) -> Optional[List[Node]]:
    counter = itertools.count()
    open_heap = []
    g_score: Dict[Node, int] = {start: 0}
    came_from: Dict[Node, Node] = {}

    heapq.heappush(open_heap, (heuristic(start, goal), 0, next(counter), start))

    goal_xy = (goal[0], goal[1])

    while open_heap:
        f_cur, g_cur, _, cur = heapq.heappop(open_heap)
        if g_cur != g_score.get(cur, math.inf):
            continue
        if cur == goal:
            path = [cur]
            while cur in came_from:
                cur = came_from[cur]
                path.append(cur)
            path.reverse()
            return path

        for nb, step_cost in neighbors(cur, grid_size, occupied_edges, goal_xy):
            tentative = g_cur + step_cost
            if tentative < g_score.get(nb, math.inf):
                came_from[nb] = cur
                g_score[nb] = tentative
                heapq.heappush(open_heap, (tentative + heuristic(nb, goal), tentative, next(counter), nb))

    return None

# ----------------------------
# Convert node-path -> segments + cost
# ----------------------------

def compress_path_to_segments(path: List[Node]) -> List[Dict[str, Any]]:
    segments: List[Dict[str, Any]] = []

    def add_seg(s: Node, e: Node):
        segments.append({"start": (s[0], s[1], int_to_layer(s[2])),
                         "end":   (e[0], e[1], int_to_layer(e[2]))})

    i = 0
    while i < len(path) - 1:
        s = path[i]
        nxt = path[i + 1]

        # Via
        if s[2] != nxt[2]:
            add_seg(s, nxt)
            i += 1
            continue

        # Wire: extend in same direction on same layer
        dx = nxt[0] - s[0]
        dy = nxt[1] - s[1]
        dirx = 0 if dx == 0 else int(dx / abs(dx))
        diry = 0 if dy == 0 else int(dy / abs(dy))

        j = i + 1
        while j < len(path) and path[j][2] == s[2]:
            prev = path[j - 1]
            cur = path[j]
            if (cur[0] - prev[0], cur[1] - prev[1]) == (dirx, diry):
                j += 1
            else:
                break

        add_seg(s, path[j - 1])
        i = j - 1

    return segments

def cost_from_segments(segments: List[Dict[str, Any]]) -> int:
    cost = 0
    for seg in segments:
        xs, ys, ls = seg["start"]
        xe, ye, le = seg["end"]
        li, lj = layer_to_int(ls), layer_to_int(le)
        if li != lj:
            cost += 2 * abs(li - lj)
        else:
            cost += abs(xs - xe) + abs(ys - ye)
    return cost

# ----------------------------
# File I/O
# ----------------------------

def load_netlist(py_path: str) -> Dict[str, Any]:
    spec = importlib.util.spec_from_file_location("netlist_module", py_path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Could not load python file: {py_path}")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)  # type: ignore
    if not hasattr(mod, "data"):
        raise RuntimeError(f"{py_path} does not define a top-level variable named 'data'")
    return mod.data  # type: ignore

def write_route_file(out_path: str, route_data: Dict[str, Any]) -> None:
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("# Routed solution (A* on 3D grid, no same-layer overlaps)\n\n")
        f.write("data = ")
        f.write(pprint.pformat(route_data, width=120, sort_dicts=False))
        f.write("\n")

# ----------------------------
# Routing
# ----------------------------

def route_one_net(pin_a: Tuple[int, int], pin_b: Tuple[int, int], grid_size: int, occupied_edges: Set[Edge]) -> Tuple[List[Node], List[Dict[str, Any]], int]:
    start = (pin_a[0], pin_a[1], 1)
    goal  = (pin_b[0], pin_b[1], 1)

    path = astar(start, goal, grid_size, occupied_edges)
    if path is None:
        raise RuntimeError(f"No route found from {pin_a} to {pin_b} with current occupancy.")
    segments = compress_path_to_segments(path)
    cost = cost_from_segments(segments)
    return path, segments, cost

def route_netlist_file(input_py: str, output_py: str) -> Dict[str, Any]:
    netlist = load_netlist(input_py)
    grid_size = int(netlist["grid_size"])

    # Global edge reservations across nets (prevents same-layer overlap).
    occupied_edges: Set[Edge] = set()

    # Order nets: longer Manhattan distance first (helps avoid early blocking of long nets).
    net_items = list(netlist["nets"].items())
    def manhattan(p1, p2): 
        return abs(p1[0] - p2[0]) + abs(p1[1] - p2[1])
    net_items.sort(key=lambda kv: -manhattan(kv[1]["pins"][0], kv[1]["pins"][1]))

    out_nets: Dict[str, Any] = {}
    total_cost = 0
    highest_layer_used = 1

    for net_name, net_info in net_items:
        pins = net_info["pins"]
        if len(pins) != 2:
            raise RuntimeError(f"{net_name} has {len(pins)} pins; this router supports only 2-terminal nets.")
        pin_a, pin_b = pins[0], pins[1]

        path, segments, cost = route_one_net(pin_a, pin_b, grid_size, occupied_edges)

        # Commit reservations so future nets cannot reuse the same metal-layer edges.
        reserve_path_edges(path, occupied_edges)

        # Track highest metal layer used with negligible overhead
        for seg in segments:
            ls = layer_to_int(seg["start"][2])
            le = layer_to_int(seg["end"][2])
            highest_layer_used = max(highest_layer_used, ls, le)

        out_nets[net_name] = {"cost": cost, "pins": pins, "segments": segments}
        total_cost += cost

    route_data = {
        "meta": {
            "grid_size": grid_size,
            "layer_directions": default_layer_directions(),
            "total_cost": total_cost,
        },
        "nets": out_nets,
    }

    print(f"Number of nets routed: {len(out_nets)}")
    print(f"Highest metal layer used: {int_to_layer(highest_layer_used)}")

    write_route_file(output_py, route_data)
    return route_data

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", required=True, help="Input netlist python file")
    ap.add_argument("--output", required=True, help="Output route python file")
    args = ap.parse_args()

    route_netlist_file(args.input, args.output)
    print(f"Wrote route file: {args.output}")

if __name__ == "__main__":
    main()