"""The A* planner of the navigation core (overnight queue stage 2; navigation proposal N5; the Smac 2D planner of Nav2: 8-connected A* on the inflated costmap, `cost_travel_multiplier`).

    r = astar(grid, start_xy, goal_xy)
    r["ok"], r["path"] (list of (x, y) world points at cell centres, the start and the goal at their exact positions), r["reason"] ("start blocked", "goal blocked", "no path"), r["expanded"]

8-connected, octile heuristic. A move in direction k (0 to 7, k * 45 degrees) is allowed when the target cell is not blocked for that direction (the footprint turned to the direction of travel,
src/nav_grid.NavGrid.blocked_for) and, for a diagonal move, neither of the two cells it passes between is an obstacle cell (no cutting of corners). The step cost is the distance times
(1 + cost_travel_multiplier * inflation cost / 252) at the target cell. No path is a reported failure with its reason: there is no fallback to a straight line.

astar_heading (NAV-20 to NAV-24; the heading-aware planner, selected by NAV_CFG["planner"] == "heading"):

    r = astar_heading(grid, start_xy, start_heading, goal_xy, goal_heading)
    r adds "headings" (rad, the heading at each path point), "turns" (in-place turn steps), "start_err" and "arrival_err" (rad, lattice heading vs the given heading)

The state is (cell, heading index). The headings are the lattice directions of heading_count (16: the knight-like steps (2, 1), (1, 1), (1, 2) and so on; 8: the eight unit directions). A forward step
moves the origin along the lattice vector of the current heading, and every cell the step passes must be free at that heading (NavGrid.blocked_for_heading, the footprint at the exact heading). An
in-place turn moves the heading index by one (cost turn_cost_m_per_rad times the angle turned), and needs the new heading free at the same cell. The robot only moves forward. The start state is the
current heading (nearest lattice heading), the goal state is the goal cell at the goal heading (nearest lattice heading). The guiding estimate is the 2-D grid distance to the goal over the 16-neighbour
lattice (Euclidean step lengths) through the cells free at some heading: a relaxation of the state graph, so it never overestimates (A* stays optimal). Its step cost includes the inflation term as astar does.

Contents:
    astar, astar_heading.
"""

import heapq
import math

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from src.task_config import NAV_CFG

DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
STEP = [1.0, math.sqrt(2.0)] * 4


def _octile(a, b):
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)


def astar(grid, start_xy, goal_xy, cfg=NAV_CFG):
    """Plans a path on the grid.

    Args:
        grid (NavGrid): The planning grid.
        start_xy (array-like): The start, world metres.
        goal_xy (array-like): The goal, world metres.
        cfg (dict): NAV_CFG ("cost_travel_multiplier"). Defaults to it.

    Returns:
        dict: "ok" (bool), "path" (list of (x, y) or None), "reason" (str), "expanded" (int, the cells expanded), "cost" (float).
    """
    ny, nx = grid.shape
    s, g = grid.cell_of(start_xy), grid.cell_of(goal_xy)
    out = {"ok": False, "path": None, "reason": "", "expanded": 0, "cost": float("inf")}
    if not (0 <= s[0] < nx and 0 <= s[1] < ny) or all(grid.blocked_for(k)[s[1], s[0]] for k in range(8)):
        out["reason"] = "start blocked"
        return out
    if not (0 <= g[0] < nx and 0 <= g[1] < ny) or all(grid.blocked_for(k)[g[1], g[0]] for k in range(8)):
        out["reason"] = "goal blocked"
        return out
    blocked = [grid.blocked_for(k) for k in range(8)]
    mult = float(cfg["cost_travel_multiplier"]) / 252.0
    cost = grid.cost
    mask = grid.mask
    gscore = {s: 0.0}
    came = {}
    heap = [(_octile(s, g), 0.0, s)]
    closed = set()
    expanded = 0
    while heap:
        _, gs, cur = heapq.heappop(heap)
        if cur in closed:
            continue
        closed.add(cur)
        expanded += 1
        if cur == g:
            cells = [cur]
            while cells[-1] in came:
                cells.append(came[cells[-1]])
            cells.reverse()
            path = [np.array(grid.centre_of(*c)) for c in cells]
            path[0], path[-1] = np.asarray(start_xy, float), np.asarray(goal_xy, float)
            out.update(ok=True, path=[tuple(p) for p in path], expanded=expanded, cost=gs)
            return out
        for k, (dx, dy) in enumerate(DIRS):
            nxt = (cur[0] + dx, cur[1] + dy)
            if not (0 <= nxt[0] < nx and 0 <= nxt[1] < ny) or blocked[k][nxt[1], nxt[0]]:
                continue
            if dx and dy and (mask[cur[1], nxt[0]] or mask[nxt[1], cur[0]]):
                continue
            ng = gs + STEP[k] * (1.0 + mult * float(cost[nxt[1], nxt[0]]))
            if ng < gscore.get(nxt, float("inf")):
                gscore[nxt] = ng
                came[nxt] = cur
                heapq.heappush(heap, (ng + _octile(nxt, g), ng, nxt))
    out.update(reason="no path", expanded=expanded)
    return out


# ---------------------------------------------------------------------------------------------- the heading-aware planner (NAV-20 to NAV-24)
# The lattice directions of each heading count: the cell steps a forward move may take (index h is the heading h * 360 / H degrees, not exactly: the lattice angles, see _lattice).
LATTICE = {
    8: [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)],
    16: [(1, 0), (2, 1), (1, 1), (1, 2), (0, 1), (-1, 2), (-1, 1), (-2, 1), (-1, 0), (-2, -1), (-1, -1), (-1, -2), (0, -1), (1, -2), (1, -1), (2, -1)],
}
_LAT = {}


def _lattice(H):
    """For a heading count H: the lattice vectors (cells), their angles (rad), each heading's step length (cells), the cells a forward step passes (offsets from the origin cell, the
    step's end included) and the offsets' extent (min x, max x, min y, max y)."""
    if H not in _LAT:
        if H not in LATTICE:
            raise ValueError(f"heading_count must be one of {sorted(LATTICE)}, got {H}")
        vecs = LATTICE[H]
        thetas = [math.atan2(dy, dx) for dx, dy in vecs]
        length = [math.hypot(dx, dy) for dx, dy in vecs]
        offs = []
        for dx, dy in vecs:
            seen = []
            for t in np.linspace(0.0, 1.0, 4 * max(abs(dx), abs(dy)) + 1):
                c = (int(math.floor(0.5 + t * dx)), int(math.floor(0.5 + t * dy)))     # the origin's centre (0.5, 0.5) moves along the step
                if c not in seen:
                    seen.append(c)
            offs.append(seen)
        ext = [(min(o[0] for o in os_), max(o[0] for o in os_), min(o[1] for o in os_), max(o[1] for o in os_)) for os_ in offs]
        _LAT[H] = (vecs, thetas, length, offs, ext)
    return _LAT[H]


def _nearest(thetas, a):
    return min(range(len(thetas)), key=lambda h: abs(_wrap_angle(thetas[h] - a)))


def _wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _heuristic(grid, goal_cell, B, vecs, length):
    """The 2-D grid distance (metres) from every cell to the goal cell, over the 16-neighbour lattice with Euclidean step lengths, through the cells free at some heading (inf where unreachable).
    A relaxation of the state graph's moves, so it never overestimates."""
    ny, nx = grid.shape
    free = ~np.logical_and.reduce(B).reshape(ny, nx)
    idx = np.arange(ny * nx).reshape(ny, nx)
    rows, cols, w = [], [], []
    for (dx, dy), L in zip(vecs, length):
        y0, y1 = max(0, -dy), ny - max(0, dy)
        x0, x1 = max(0, -dx), nx - max(0, dx)
        if y1 <= y0 or x1 <= x0:
            continue
        src = free[y0:y1, x0:x1] & free[y0 + dy:y1 + dy, x0 + dx:x1 + dx]
        rows.append(idx[y0:y1, x0:x1][src])
        cols.append(idx[y0 + dy:y1 + dy, x0 + dx:x1 + dx][src])
        w.append(np.full(int(src.sum()), L * grid.res))
    N = ny * nx
    G = csr_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))), shape=(N, N))
    d = dijkstra(G, directed=True, indices=goal_cell[1] * nx + goal_cell[0])
    return d


def astar_heading(grid, start_xy, start_heading, goal_xy, goal_heading, cfg=NAV_CFG):
    """Plans a path on the grid over position and heading (see the module docstring).

    Args:
        grid (NavGrid): The planning grid.
        start_xy (array-like): The start, world metres.
        start_heading (float): The robot's heading at the start, radians (the nearest lattice heading is used).
        goal_xy (array-like): The goal, world metres.
        goal_heading (float): The heading at the goal, radians (the nearest lattice heading is used).
        cfg (dict): NAV_CFG ("cost_travel_multiplier", "heading_count", "turn_cost_m_per_rad"). Defaults to it.

    Returns:
        dict: "ok", "path" (list of (x, y): the start and the goal exact, the cell centres between), "headings" (rad, the heading at each path point), "reason" (as astar: "start blocked",
        "goal blocked" (the goal cell is blocked at the goal heading), "no path"), "expanded", "cost" (m), "turns" (in-place turn steps), "start_err", "arrival_err" (rad: the lattice heading
        against the given one).
    """
    H = int(cfg["heading_count"])
    vecs, thetas, length, offs, ext = _lattice(H)
    ny, nx = grid.shape
    s, g = grid.cell_of(start_xy), grid.cell_of(goal_xy)
    hs, hg = _nearest(thetas, start_heading), _nearest(thetas, goal_heading)
    out = {"ok": False, "path": None, "headings": None, "reason": "", "expanded": 0, "cost": float("inf"), "turns": 0,
           "start_err": abs(_wrap_angle(thetas[hs] - start_heading)), "arrival_err": abs(_wrap_angle(thetas[hg] - goal_heading))}
    if not (0 <= s[0] < nx and 0 <= s[1] < ny) or all(grid.blocked_for_heading(t)[s[1], s[0]] for t in thetas):
        out["reason"] = "start blocked"
        return out
    if not (0 <= g[0] < nx and 0 <= g[1] < ny) or grid.blocked_for_heading(thetas[hg])[g[1], g[0]]:
        out["reason"] = "goal blocked"
        return out
    B = [grid.blocked_for_heading(t).ravel() for t in thetas]
    turn_w = float(cfg["turn_cost_m_per_rad"])
    mult = float(cfg["cost_travel_multiplier"]) / 252.0
    cost = grid.cost.ravel()
    step_w = [L * grid.res for L in length]
    dthe = [abs(_wrap_angle(thetas[(h + 1) % H] - thetas[h])) for h in range(H)]     # the turn from h to h + 1 (the turn to h - 1 is the same angle from h - 1)
    flat_offs = [[oy * nx + ox for ox, oy in os_] for os_ in offs]
    hd = _heuristic(grid, g, B, vecs, length).ravel()
    gflat = g[1] * nx + g[0]
    N = ny * nx * H
    gscore = [float("inf")] * N
    came = {}
    closed = bytearray(N)
    st0 = (s[1] * nx + s[0]) * H + hs
    gscore[st0] = 0.0
    heap = [(float(hd[s[1] * nx + s[0]]), 0.0, st0)]
    expanded = 0
    while heap:
        f, gs, st = heapq.heappop(heap)
        if closed[st]:
            continue
        closed[st] = 1
        expanded += 1
        cell, h = divmod(st, H)
        if cell == gflat and h == hg:
            states = [st]
            while states[-1] in came:
                states.append(came[states[-1]])
            states.reverse()
            cells = [divmod(x, H) for x in states]                          # (cell, heading index) along the path
            pts, hdg, turns, last_cell = [], [], 0, None
            for k, (c, hh) in enumerate(cells):
                if k > 0 and cells[k - 1][0] == c:
                    turns += 1
                    hdg[-1] = thetas[hh]
                    continue
                pts.append(tuple(grid.centre_of(c % nx, c // nx)))
                hdg.append(thetas[hh])
            pts[0] = tuple(float(v) for v in start_xy)
            pts[-1] = tuple(float(v) for v in goal_xy)
            out.update(ok=True, path=pts, headings=hdg, expanded=expanded, cost=gs, turns=turns)
            return out
        cy, cx = divmod(cell, nx)
        for h2 in ((h + 1) % H, (h - 1) % H):                              # in-place turn by one heading index
            if B[h2][cell]:
                continue
            ng = gs + turn_w * dthe[h] if h2 == (h + 1) % H else gs + turn_w * dthe[h2]
            nst = cell * H + h2
            if ng < gscore[nst]:
                gscore[nst] = ng
                came[nst] = st
                heapq.heappush(heap, (ng + float(hd[cell]), ng, nst))
        ex0, ex1, ey0, ey1 = ext[h]
        if cx + ex0 < 0 or cx + ex1 >= nx or cy + ey0 < 0 or cy + ey1 >= ny:
            continue
        Bh = B[h]
        if any(Bh[cell + o] for o in flat_offs[h]):                         # the footprint at this heading, at every cell the step passes
            continue
        tcell = cell + vecs[h][1] * nx + vecs[h][0]
        ng = gs + step_w[h] * (1.0 + mult * float(cost[tcell]))
        nst = tcell * H + h
        if ng < gscore[nst]:
            gscore[nst] = ng
            came[nst] = st
            heapq.heappush(heap, (ng + float(hd[tcell]), ng, nst))
    out.update(reason="no path", expanded=expanded)
    return out
