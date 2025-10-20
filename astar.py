import utils.clients
import utils.http_session
import utils.transport
import utils.session
import math
import time
import heapq
import sys
from collections import defaultdict

def parse_input(path):
    verts = {}
    adj = defaultdict(list)
    source = None
    dest = None
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = [p.strip() for p in line.split(",")]
            if parts[0].upper() == "S":
                source = int(parts[1])
            elif parts[0].upper() == "D":
                dest = int(parts[1])
            elif len(parts) == 2:
                vid = int(parts[0])
                cell = int(parts[1])
                verts[vid] = cell
            elif len(parts) == 3:
                u = int(parts[0])
                v = int(parts[1])
                w = float(parts[2])
                adj[u].append((v, w))
                adj[v].append((u, w))
    return verts, adj, source, dest

def coords(cell_id):
    x = cell_id // 10
    y = cell_id % 10
    return x, y

def h_zero(n, goal, verts):
    return 0.0

def h_euclidean(n, goal, verts):
    xn, yn = coords(verts[n])
    xg, yg = coords(verts[goal])
    return math.hypot(xn - xg, yn - yg)

def h_manhattan(n, goal, verts):
    xn, yn = coords(verts[n])
    xg, yg = coords(verts[goal])
    return abs(xn - xg) + abs(yn - yg)

def astar(verts, adj, source, dest, h_fn):
    start_time = time.perf_counter()
    g = {v: float('inf') for v in verts}
    parent = {}
    pushes = expanded = max_frontier = 0

    g[source] = 0.0
    heap = [(g[source] + h_fn(source, dest, verts), source, g[source])]
    pushes += 1
    max_frontier = 1

    while heap:
        f, node, popped_g = heapq.heappop(heap)
        if popped_g != g[node]:
            continue
        expanded += 1
        if node == dest:
            runtime = time.perf_counter() - start_time
            return {
                "cost": g[dest],
                "path": reconstruct_path(parent, source, dest),
                "expanded": expanded,
                "pushes": pushes,
                "max_frontier": max_frontier,
                "runtime_s": runtime
            }
        for nei, w in adj[node]:
            new_g = g[node] + w
            if new_g < g[nei]:
                g[nei] = new_g
                parent[nei] = node
                heapq.heappush(heap, (new_g + h_fn(nei, dest, verts), nei, new_g))
                pushes += 1
                max_frontier = max(max_frontier, len(heap))

    return {
        "cost": None,
        "path": None,
        "expanded": expanded,
        "pushes": pushes,
        "max_frontier": max_frontier,
        "runtime_s": time.perf_counter() - start_time
    }

def reconstruct_path(parent, s, d):
    if d not in parent:
        return None
    path = [d]
    while path[-1] != s:
        path.append(parent[path[-1]])
    path.reverse()
    return path

def run_modes(path):
    verts, adj, s, d = parse_input(path)
    if s is None or d is None:
        print("Source or destination missing.")
        return
    modes = [("UCS", h_zero), ("A* Euclidean", h_euclidean), ("A* Manhattan", h_manhattan)]
    for name, h in modes:
        res = astar(verts, adj, s, d, h)
        print(f"MODE: {name}")
        if res["cost"] is None:
            print("Optimal cost: NO PATH")
        else:
            print(f"Optimal cost: {res['cost']}")
            print("Path:", " -> ".join(map(str, res["path"])))
        print(f"Expanded: {res['expanded']}")
        print(f"Pushes: {res['pushes']}")
        print(f"Max frontier: {res['max_frontier']}")
        print(f"Runtime (s): {res['runtime_s']:.6f}")
        print()

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: python astar.py <input_file>")
        sys.exit(1)
    run_modes(sys.argv[1])
