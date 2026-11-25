"""Associate repeated floor features with local SE(2) geometry and a motion prior."""

from itertools import combinations
import math

import numpy as np

POSITION_GATE = .22
YAW_GATE = .33
INLIER_M = .028
MIN_BASELINE = .085


def angle_delta(a, b):
    return (a - b + math.pi) % math.tau - math.pi


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array(((c,-s),(s,c)))


def camera_floor(uv, calib, height):
    return np.stack(((uv[:,0]-calib["cx"])*height/calib["fx"],
                     (calib["cy"]-uv[:,1])*height/calib["fy"]), axis=1)


def evaluate_pose(local, kinds, anchors, classes, pose, unique):
    expected = local @ rot(pose[2]).T + pose[:2]
    distance = np.linalg.norm(anchors[None,:,:] - expected[:,None,:], axis=2)
    distance[kinds[:, None] != classes] = np.inf
    nearest = distance.argmin(1)
    errors = distance.min(1)
    inliers = []
    occupied = set()
    for i in np.argsort(errors):
        if errors[i] > INLIER_M:
            break
        idx = int(nearest[i])
        if idx not in occupied:
            inliers.append((int(i),idx,float(errors[i])))
            occupied.add(idx)
    if len(inliers) < 2 or len(inliers) < unique:
        return None
    if max(np.linalg.norm(anchors[i]-anchors[j]) for (_,i,_),(_,j,_) in combinations(inliers,2)) < MIN_BASELINE:
        return None
    return inliers


def floor_pose(observations, anchors, classes, calib, height, prior=None):
    if len(observations) < 2:
        return None, "too_few_points"
    # With identical local geometry, ground truth site identity is deliberately absent from detection.
    obs = np.asarray(observations[:8], dtype=np.float64)
    kinds = obs[:,0].astype(int)
    local = camera_floor(obs[:,1:3], calib, height)
    allowed = kinds[:,None] == classes
    if prior is not None:
        guess = local @ rot(prior[2]).T + prior[:2]
        delta = np.linalg.norm(anchors[None,:,:]-guess[:,None,:],axis=2)
        allowed &= delta <= POSITION_GATE + .16
    options = [np.flatnonzero(mask) for mask in allowed]
    fitted = []
    for i,j in combinations(range(len(obs)),2):
        delta = local[j]-local[i]
        base = np.linalg.norm(delta)
        if base < MIN_BASELINE:
            continue
        head = math.atan2(delta[1],delta[0])
        for a in options[i]:
            for b in options[j]:
                w = anchors[b]-anchors[a]
                if abs(np.linalg.norm(w)-base) > .035:
                    continue
                heading = angle_delta(math.atan2(w[1],w[0]),head)
                origin = .5*(anchors[b]+anchors[a] - rot(heading) @ (local[j]+local[i]))
                p_error = np.linalg.norm(origin-prior[:2]) if prior is not None else 0.
                yaw_error = abs(angle_delta(heading, prior[2])) if prior is not None else 0.
                if abs(origin[0]) > 1.55 or abs(origin[1]) > 1.55 or p_error > POSITION_GATE or yaw_error > YAW_GATE:
                    continue
                pose = np.array((*origin,heading))
                inliers = evaluate_pose(local,kinds,anchors,classes,pose,2)
                if inliers is None:
                    continue
                # Refine the rotation and origin with all geometrically agreed points.
                a_pts = local[[a for a,_,_ in inliers]]
                b_pts = anchors[[b for _,b,_ in inliers]]
                ac, bc = a_pts.mean(0), b_pts.mean(0)
                a_pts, b_pts = a_pts-ac, b_pts-bc
                cross = np.sum(a_pts[:,0]*b_pts[:,1] - a_pts[:,1]*b_pts[:,0])
                heading = math.atan2(cross, float(np.sum(a_pts*b_pts)))
                origin = bc-rot(heading)@ac
                pose = np.array((*origin,heading))
                inliers = evaluate_pose(local,kinds,anchors,classes,pose,2)
                if inliers is None:
                    continue
                p_error = np.linalg.norm(origin-prior[:2]) if prior is not None else 0.
                yaw_error = abs(angle_delta(heading,prior[2])) if prior is not None else 0.
                if p_error > POSITION_GATE or yaw_error > YAW_GATE:
                    continue
                residual = float(np.mean([r for _,_,r in inliers]))
                candidate = (len(inliers), residual + .12*p_error + .028*yaw_error, residual, pose)
                fitted.append(candidate)
    if not fitted:
        return None, "no_consensus"
    fitted.sort(key=lambda x:(-x[0],x[1]))
    n, cost, residual, winner = fitted[0]
    for support, alternate_cost, _, alternate in fitted[1:]:
        if support < n or alternate_cost - cost > .012:
            break
        if np.linalg.norm(winner[:2]-alternate[:2]) > .085 or abs(angle_delta(winner[2],alternate[2])) > .18:
            return None, "ambiguous"
    return (winner,residual,n), "matched"
