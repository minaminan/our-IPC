#!/usr/bin/env python3
"""Check a static-obstacle layout for a single go-around segment (P4 dry-run).

Rebuilds the occupancy A* would see -- solid box sampled at the publisher's
resolution, then inflated by the profile's `astar/expand_fix` -- and runs an
8-connected grid search from the hover point to the goal. Prints the path
length, how far the aircraft has to swing sideways, the clearance to the real
(un-inflated) box, and an ASCII map.

It is a geometry check, not a flight validation: it uses no ROS, no point cloud
publisher and no controller model.

    python3 check_obstacle_layout.py \
        --hover -0.05 0.0 --goal 0.0 1.85 \
        --box 0.0 0.95 0.6 0.6 --inflation 0.25
"""
import argparse
import heapq
import math

RES = 0.1


def sample_box(cx, cy, sx, sy, sz, res=RES):
    """Volume sampling, matching virtual_obstacle_publisher (7x7x19 for 0.6x0.6x1.8)."""
    pts = []
    nz = max(1, round(sz / res))
    nx = max(1, round(sx / res))
    ny = max(1, round(sy / res))
    for i in range(nx + 1):
        x = cx - sx / 2 + sx * i / nx
        for j in range(ny + 1):
            y = cy - sy / 2 + sy * j / ny
            for k in range(nz + 1):
                pts.append((x, y))
    return pts


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--hover', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    ap.add_argument('--goal', nargs=2, type=float, required=True, metavar=('X', 'Y'))
    ap.add_argument('--box', nargs=4, type=float, action='append', required=True,
                    metavar=('CX', 'CY', 'SX', 'SY'))
    ap.add_argument('--box-z', type=float, default=1.8, help='box height (default 1.8)')
    ap.add_argument('--inflation', type=float, default=0.25)
    ap.add_argument('--margin', type=float, default=0.5,
                    help='extra room around the whole layout for the search window')
    a = ap.parse_args()

    pts = []
    for cx, cy, sx, sy in a.box:
        pts += sample_box(cx, cy, sx, sy, a.box_z)

    xs = [p[0] for p in pts] + [a.hover[0], a.goal[0]]
    ys = [p[1] for p in pts] + [a.hover[1], a.goal[1]]
    lo_x, hi_x = math.floor((min(xs) - a.margin) / RES), math.ceil((max(xs) + a.margin) / RES)
    lo_y, hi_y = math.floor((min(ys) - a.margin) / RES), math.ceil((max(ys) + a.margin) / RES)
    nx, ny = hi_x - lo_x + 1, hi_y - lo_y + 1
    infl2 = a.inflation ** 2

    blocked = [[False] * ny for _ in range(nx)]
    for i in range(nx):
        gx = (lo_x + i) * RES
        for j in range(ny):
            gy = (lo_y + j) * RES
            for px, py in pts:
                if (gx - px) ** 2 + (gy - py) ** 2 <= infl2:
                    blocked[i][j] = True
                    break

    def cell(p):
        return round(p[0] / RES) - lo_x, round(p[1] / RES) - lo_y

    s, g = cell(a.hover), cell(a.goal)
    print('grid %dx%d @%.2f m  起点格 %s  目标格 %s' % (nx, ny, RES, s, g))
    if not (0 <= s[0] < nx and 0 <= s[1] < ny) or not (0 <= g[0] < nx and 0 <= g[1] < ny):
        raise SystemExit('起点或目标落在搜索窗口外，加大 --margin')
    if blocked[s[0]][s[1]]:
        raise SystemExit('起点在膨胀障碍内')
    if blocked[g[0]][g[1]]:
        raise SystemExit('目标在膨胀障碍内')
    # 起终点留出 0.05 m 的自由余量，避免"贴边起点"
    for (ci, cj), name in ((s, '起点'), (g, '目标')):
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                ii, jj = ci + di, cj + dj
                if 0 <= ii < nx and 0 <= jj < ny and blocked[ii][jj]:
                    print('⚠ %s距膨胀边界不足 0.1 m' % name)

    nbr = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    dist = {s: 0.0}
    prev = {}
    pq = [(0.0, s)]
    while pq:
        _, cur = heapq.heappop(pq)
        if cur == g:
            break
        for di, dj in nbr:
            ii, jj = cur[0] + di, cur[1] + dj
            if not (0 <= ii < nx and 0 <= jj < ny) or blocked[ii][jj]:
                continue
            step = RES * math.hypot(di, dj)
            nd = dist[cur] + step
            if nd < dist.get((ii, jj), 1e9):
                dist[(ii, jj)] = nd
                prev[(ii, jj)] = cur
                h = RES * math.hypot(ii - g[0], jj - g[1])
                heapq.heappush(pq, (nd + h, (ii, jj)))

    if g not in dist:
        print('\n✗ A* 规划不出路径 —— 这个布局把目标隔死了')
        return 1

    path = [g]
    while path[-1] != s:
        path.append(prev[path[-1]])
    path.reverse()
    seg = math.hypot(a.goal[0] - a.hover[0], a.goal[1] - a.hover[1])
    pts_world = [((lo_x + i) * RES, (lo_y + j) * RES) for i, j in path]
    # 沿/侧向分解：侧向才是“绕出去多少”，不能用 |Δx| 或 |Δy| 直接当侧向
    ux = (a.goal[0] - a.hover[0]) / seg if seg else 0.0
    uy = (a.goal[1] - a.hover[1]) / seg if seg else 0.0
    along = [(p[0] - a.hover[0]) * ux + (p[1] - a.hover[1]) * uy for p in pts_world]
    lat = [abs(-(p[0] - a.hover[0]) * uy + (p[1] - a.hover[1]) * ux) for p in pts_world]

    # 到真实箱体的水平净距（未膨胀）
    def box_dist(p):
        best = 1e9
        for cx, cy, sx, sy in a.box:
            dx = max(abs(p[0] - cx) - sx / 2, 0.0)
            dy = max(abs(p[1] - cy) - sy / 2, 0.0)
            best = min(best, math.hypot(dx, dy))
        return best

    clear = min(box_dist(p) for p in pts_world)
    print()
    print('直线距离      %.3f m' % seg)
    print('A* 路径长度   %.3f m  (绕行 +%.0f%%)' % (dist[g], 100 * (dist[g] / seg - 1)))
    print('纵向进度      %.3f m（直线 %.3f）' % (max(along), seg))
    print('横向摆出      %.3f m  ← 绕出去多少' % max(lat))
    print('到真实箱体净距 最小 %.3f m  (膨胀 %.2f，理论余量 %.3f)'
          % (clear, a.inflation, clear - a.inflation))
    print('起点净距      %.3f m   目标净距 %.3f m' % (box_dist(a.hover), box_dist(a.goal)))

    print('\nASCII（#=膨胀障碍  *=路径  S起点  G目标）')
    onpath = {(round(p[0] / RES), round(p[1] / RES)) for p in pts_world}
    for j in range(ny - 1, -1, -1):
        row = ''
        for i in range(nx):
            gx, gy = (lo_x + i) * RES, (lo_y + j) * RES
            if (gx, gy) == (round(a.hover[0] / RES), round(a.hover[1] / RES)):
                row += 'S'
            elif (gx, gy) == (round(a.goal[0] / RES), round(a.goal[1] / RES)):
                row += 'G'
            elif (round(gx / RES), round(gy / RES)) in onpath:
                row += '*'
            elif blocked[i][j]:
                row += '#'
            else:
                row += '.'
        print('  ' + row)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
