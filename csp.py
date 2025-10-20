from collections import defaultdict, deque
import sys

def parse_input(path):
    k = None
    edges = set()
    nodes = set()
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            if line.startswith("colors="):
                k = int(line.split("=")[1])
            else:
                u, v = map(int, line.split(","))
                if u == v:
                    print("failure")
                    sys.exit(0)
                edges.add((min(u,v), max(u,v)))
                nodes.add(u)
                nodes.add(v)
    adj = defaultdict(set)
    for u,v in edges:
        adj[u].add(v)
        adj[v].add(u)
    return k, nodes, adj

def ac3(domains, adj):
    queue = deque([(x, y) for x in adj for y in adj[x]])
    while queue:
        x, y = queue.popleft()
        if revise(domains, x, y):
            if not domains[x]:
                return False
            for z in adj[x]:
                if z != y:
                    queue.append((z, x))
    return True

def revise(domains, x, y):
    removed = False
    to_remove = []
    for vx in list(domains[x]):
        if all(vx == vy for vy in domains[y]):
            domains[x].remove(vx)
            removed = True
    return removed

def select_var(domains, assignment):
    unassigned = [v for v in domains if v not in assignment]
    return min(unassigned, key=lambda v: len(domains[v]))

def order_values(var, domains, adj, assignment):
    counts = []
    for val in domains[var]:
        count = 0
        for nb in adj[var]:
            if nb not in assignment and val in domains[nb]:
                count += 1
        counts.append((count, val))
    return [val for _, val in sorted(counts)]

def backtrack(assignment, domains, adj):
    if len(assignment) == len(domains):
        return assignment
    var = select_var(domains, assignment)
    for val in order_values(var, domains, adj, assignment):
        if all(assignment.get(nb) != val for nb in adj[var]):
            assignment[var] = val
            saved_domains = {v: set(domains[v]) for v in domains}
            domains[var] = {val}
            if ac3(domains, adj):
                result = backtrack(assignment, domains, adj)
                if result:
                    return result
            domains = saved_domains
            del assignment[var]
    return None

def solve(path):
    k, nodes, adj = parse_input(path)
    domains = {v: set(range(1, k+1)) for v in nodes}
    assignment = {}
    if not ac3(domains, adj):
        print("failure")
        return
    result = backtrack(assignment, domains, adj)
    if result:
        print("SOLUTION:", result)
    else:
        print("failure")

if __name__ == "__main__":
    if len(sys.argv) != 2:
        print("Usage: python csp.py <input_file>")
        sys.exit(1)
    solve(sys.argv[1])
