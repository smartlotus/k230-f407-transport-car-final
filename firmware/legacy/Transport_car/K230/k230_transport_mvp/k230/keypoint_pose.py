"""Bounded metric landmark association for the CanMV MicroPython runtime."""

import math

PI = math.pi
BASELINE = 85.
PAIR_RESIDUAL = 35.
INLIER = 28.
POSITION_GATE = 220.
ANGLE_GATE = .33


def _norm(x, y):
    return math.sqrt(x*x + y*y)


def wrap(angle):
    return (angle + PI) % (2 * PI) - PI


def project(h, u, v):
    den = h[6]*u + h[7]*v + h[8]
    if abs(den) < 1e-8:
        return None
    x = (h[0]*u + h[1]*v + h[2])/den
    y = (h[3]*u + h[4]*v + h[5])/den
    if _norm(x, y) > 1800:
        return None
    return x, y


def _agreement(points, options, anchors, pose):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    matched = []
    for i, (u, v) in enumerate(points):
        xx, yy = x+c*u-s*v, y+s*u+c*v
        closest, error = None, INLIER
        for j in options[i]:
            _, a, b = anchors[j]
            d = _norm(xx-a, yy-b)
            if d <= error:
                closest, error = j, d
        if closest is not None:
            matched.append((error, i, closest))
    matched.sort()
    unique = []
    assigned = set()
    for error, i, j in matched:
        if j not in assigned:
            unique.append((error, i, j))
            assigned.add(j)
    for k, (_, _, j) in enumerate(unique):
        for _, _, n in unique[k+1:]:
            if _norm(anchors[j][1]-anchors[n][1], anchors[j][2]-anchors[n][2]) >= BASELINE:
                return unique
    return ()


def match_points(detections, homography, anchors, prior):
    """Returns wire-ready field pose. Prior supplies identity, never the reported pose."""
    if prior is None or len(detections) < 2:
        return None
    px, py, ay = prior
    pyaw = ay * PI/180000.
    c, s = math.cos(pyaw), math.sin(pyaw)
    points, options = [], []
    for kind, u, v, _ in detections[:8]:
        point = project(homography, u, v)
        if point is None:
            continue
        a, b = point
        x, y = px + c*a-s*b, py + s*a+c*b
        candidates = []
        for i, (cls, xx, yy) in enumerate(anchors):
            if cls == kind and _norm(x-xx, y-yy) <= 380.:
                candidates.append(i)
        if candidates:
            points.append(point)
            options.append(candidates)
    results = []
    for i, (ax, ay) in enumerate(points):
        for j in range(i+1, len(points)):
            bx, by = points[j]
            baseline = _norm(bx-ax, by-ay)
            if baseline < BASELINE:
                continue
            head = math.atan2(by-ay, bx-ax)
            for a in options[i]:
                for b in options[j]:
                    _, mx, my = anchors[a]
                    _, nx, ny = anchors[b]
                    if abs(_norm(nx-mx, ny-my)-baseline) > PAIR_RESIDUAL:
                        continue
                    heading = wrap(math.atan2(ny-my, nx-mx)-head)
                    d_heading = abs(wrap(heading-pyaw))
                    if d_heading > ANGLE_GATE:
                        continue
                    c, s = math.cos(heading), math.sin(heading)
                    x = .5 * (mx+nx-c*(ax+bx)+s*(ay+by))
                    y = .5 * (my+ny-s*(ax+bx)-c*(ay+by))
                    shift = _norm(x-px,y-py)
                    if shift > POSITION_GATE or abs(x) > 4000 or abs(y) > 4000:
                        continue
                    matched = _agreement(points, options, anchors, (x,y,heading))
                    if matched:
                        error = sum(pair[0] for pair in matched)/len(matched)
                        results.append((-len(matched), error+.12*shift+28*d_heading, error, x,y,heading))
    if not results:
        return None
    results.sort()
    count, cost, error, x, y, heading = results[0]
    for other_count, other_cost, _, ox, oy, oa in results:
        if other_count != count or other_cost-cost > 12.:
            break
        if _norm(ox-x,oy-y) > 85. or abs(wrap(oa-heading)) > .18:
            return None
    return (round(x),round(y),round(180000*heading/PI),
            min(75,round(14+error)),min(9400,round(1900+100*error)))
