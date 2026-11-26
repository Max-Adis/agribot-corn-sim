"""Cinématique v9b : IK sans filtre de signe, lacet compensé TIP_Y, jeu vs bac.

Un arrêt à x_rel = 170 mm (proposition initiale) ne laisse que ~6,3 mm de jeu
L2/bac à la saisie. L'arrêt retenu est 190 mm, qui donne ≈ 11 mm (≥ 8,6 mm).
"""
from __future__ import annotations

import math
import os
import struct

# Longueurs mesurées dans Agribot.proto (inchangées).
L1 = math.hypot(0.063393, 0.135946)
L2 = math.hypot(0.226577, 0.105655)
L3 = math.hypot(0.013073, 0.149429)
TIP = 0.060
SHOULDER_X = 0.170
SHOULDER_Y = 0.0
SHOULDER_Z = 0.200
WRIST_Y = -0.031
TIP_Y = WRIST_Y - 0.027
A1_0 = math.atan2(0.135946, 0.063393)
A2_0 = math.atan2(0.105655, -0.226577)
A3_0 = math.atan2(-0.149429, 0.013073)
LIMITS = ((-2.7925, 1.9199), (-0.7854, 3.9270), (-4.4506, 0.2618))
S1_LIM = 2.30

# Arrêt : 190 mm pour tenir le budget de jeu 8,6 mm (170 mm n'y arrive pas).
# À y = +0,515 m (butte 0,475 + jitter), un x_rel < 188 mm n'a plus de solution
# à jeu ≥ 8,6 mm (asymétrie TIP_Y). Fenêtre 188–205 mm.
GRASP_X = 0.190
GRASP_X0 = 0.188
GRASP_X1 = 0.205
GRASP_HEIGHT = 0.015
APPROACH_DZ = 0.050
LIFT_Z = 0.50
RETRACT_Y = 0.15
CLEAR_Q3 = 1.05
GRIP_OPEN = -0.70
GRIP_CLOSED = 0.00
MIN_BIN_CLEAR = 0.0086
# Pose de relâchement au-dessus de l'ouverture (phase 1).
RELEASE_Q = (0.0, math.radians(25.0), math.radians(20.0), math.radians(-55.0))

CHASSIS_LO = (-0.462, -0.220, 0.105)
CHASSIS_HI = (0.4325, 0.220, 0.400)
BIN_LO = (-0.460, -0.220, 0.127)
BIN_HI = (0.110, 0.220, 0.367)
BIN_OPEN_LO = (-0.455, -0.215, 0.133)
BIN_OPEN_HI = (0.105, 0.215, 0.500)
MAST_X, MAST_Y, MAST_Z = 0.290, 0.150, 0.500
WHEEL_XY = ((0.30, 0.24), (0.30, -0.24), (-0.30, 0.24), (-0.30, -0.24))
WHEEL_R = 0.0825
WHEEL_HALF_W = 0.010
WHEEL_Z = 0.0825
PATH_SAMPLES = 7
LINK_GAP = 0.02

# Parois du bac (centre, taille) dans le repère robot.
_BIN_WALLS = (
    ((-0.175, 0.0, 0.124), (0.57, 0.44, 0.018)),
    ((-0.4575, 0.0, 0.247), (0.005, 0.44, 0.24)),
    ((0.1075, 0.0, 0.247), (0.005, 0.44, 0.24)),
    ((-0.175, 0.2175, 0.247), (0.57, 0.005, 0.24)),
    ((-0.175, -0.2175, 0.247), (0.57, 0.005, 0.24)),
)

_MESHES = None


def wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value, low, high):
    return max(low, min(high, value))


def _rot_y(q):
    c, s = math.cos(q), math.sin(q)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rot_z(q):
    c, s = math.cos(q), math.sin(q)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _mul(A, B):
    return tuple(tuple(A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] for j in range(3)) for i in range(3))


def _apply(R, p):
    return (
        R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2],
        R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2],
        R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2],
    )


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


T_S1 = (0.17, 0.0, 0.20)
T_S3 = (0.063393, 0.0, 0.135946)
T_S4 = (-0.226577, -0.031, 0.105655)
T_TIP = (0.018302, -0.027, -0.209201)


def proto_fk(q1, q2, q3, q4):
    R1 = _rot_z(q1)
    R2 = _mul(R1, _rot_y(q2))
    P3 = _add(T_S1, _apply(R2, T_S3))
    R3 = _mul(R2, _rot_y(q3))
    P4 = _add(P3, _apply(R3, T_S4))
    R4 = _mul(R3, _rot_y(-q4))
    tip = _add(P4, _apply(R4, T_TIP))
    return {'elbow': P3, 'wrist': P4, 'tip': tip, 'R2': R2, 'R3': R3, 'R4': R4}


def chain(q2, q3, q4):
    a1 = A1_0 - q2
    a2 = A2_0 - (q2 + q3)
    a3 = A3_0 - q2 - q3 + q4
    points = []
    along = 0.0
    height = 0.0
    for length, angle in ((L1, a1), (L2, a2), (L3 + TIP, a3)):
        along += length * math.cos(angle)
        height += length * math.sin(angle)
        points.append((along, SHOULDER_Z + height))
    return points


def gripper_local(yaw, q2, q3, q4):
    tip = chain(q2, q3, q4)[-1]
    sx = SHOULDER_X - SHOULDER_Y * math.sin(yaw)
    sy = SHOULDER_Y * math.cos(yaw)
    return (
        sx + tip[0] * math.cos(yaw) - TIP_Y * math.sin(yaw),
        sy + tip[0] * math.sin(yaw) + TIP_Y * math.cos(yaw),
        tip[1],
    )


def yaw_and_along(x_rel, y_rel):
    """Lacet et avance planaires pour placer le TCP en (x_rel, y_rel), décalage TIP_Y compris."""
    dx = x_rel - SHOULDER_X
    dy = y_rel - SHOULDER_Y
    d2 = dx * dx + dy * dy
    if d2 < TIP_Y * TIP_Y + 1e-9:
        return None
    along = math.sqrt(d2 - TIP_Y * TIP_Y)
    yaw = wrap(math.atan2(dy, dx) - math.atan2(TIP_Y, along))
    if abs(yaw) > S1_LIM:
        return None
    return yaw, along


def shoulder_yaw(x_rel, y_rel):
    found = yaw_and_along(x_rel, y_rel)
    if found is None:
        return clamp(math.atan2(y_rel, x_rel - SHOULDER_X), -S1_LIM, S1_LIM)
    return found[0]


def reach_along(x_rel, y_rel, yaw):
    sx = SHOULDER_X - SHOULDER_Y * math.sin(yaw)
    sy = SHOULDER_Y * math.cos(yaw)
    return (x_rel - sx) * math.cos(yaw) + (y_rel - sy) * math.sin(yaw)


def solve_arm(along, z_abs, a3_min=-1.75, a3_max=-0.40, miss_max=0.005):
    """Toutes les solutions dans les butées, sans filtre de signe q2/q4.

    Retourne une liste de dicts {q2,q3,q4,a3,miss,lowest}.
    """
    length = L3 + TIP
    out = []
    deg0 = int(math.degrees(a3_min))
    deg1 = int(math.degrees(a3_max))
    if deg0 > deg1:
        deg0, deg1 = deg1, deg0
    for degree in range(deg0, deg1 + 1):
        a3_aim = math.radians(degree)
        wrist_u = along - length * math.cos(a3_aim)
        wrist_z = (z_abs - SHOULDER_Z) - length * math.sin(a3_aim)
        distance = math.hypot(wrist_u, wrist_z)
        if distance > L1 + L2 - 1e-6 or distance < abs(L1 - L2) + 1e-6:
            continue
        cos_beta = (L1 * L1 + distance * distance - L2 * L2) / (2.0 * L1 * distance)
        if abs(cos_beta) > 1.0:
            continue
        beta = math.acos(cos_beta)
        gamma = math.atan2(wrist_z, wrist_u)
        for sign in (1.0, -1.0):
            a1s = gamma + sign * beta
            elbow_u = L1 * math.cos(a1s)
            elbow_z = L1 * math.sin(a1s)
            a2s = math.atan2(wrist_z - elbow_z, wrist_u - elbow_u)
            q2 = wrap(A1_0 - a1s)
            q3 = wrap(A2_0 - a2s - q2)
            q4 = wrap(a3_aim - A3_0 + q2 + q3)
            if not (LIMITS[0][0] <= q2 <= LIMITS[0][1]):
                continue
            if not (LIMITS[1][0] <= q3 <= LIMITS[1][1]):
                continue
            if not (LIMITS[2][0] <= q4 <= LIMITS[2][1]):
                continue
            a1 = A1_0 - q2
            a2 = A2_0 - (q2 + q3)
            a3 = wrap(A3_0 - q2 - q3 + q4)
            height = 0.0
            lowest = 1e9
            for seg, ang in ((L1, a1), (L2, a2), (L3, a3), (TIP, a3)):
                height += seg * math.sin(ang)
                lowest = min(lowest, SHOULDER_Z + height)
            if lowest < 0.02:
                continue
            tip_u = L1 * math.cos(a1) + L2 * math.cos(a2) + length * math.cos(a3)
            tip_z = SHOULDER_Z + L1 * math.sin(a1) + L2 * math.sin(a2) + length * math.sin(a3)
            miss = math.hypot(tip_u - along, tip_z - z_abs)
            if miss <= miss_max:
                out.append({'q2': q2, 'q3': q3, 'q4': q4, 'a3': a3, 'miss': miss, 'lowest': lowest})
    return out


# Enveloppe L2 (chape + tubes) autour de la ligne cinématique, mesurée sur le STL.
L2_RADIUS = 0.042


def _point_to_walls(p):
    best = 1e9
    for center, size in _BIN_WALLS:
        lo = (center[0] - size[0] * 0.5, center[1] - size[1] * 0.5, center[2] - size[2] * 0.5)
        hi = (center[0] + size[0] * 0.5, center[1] + size[1] * 0.5, center[2] + size[2] * 0.5)
        if lo[0] <= p[0] <= hi[0] and lo[1] <= p[1] <= hi[1] and lo[2] <= p[2] <= hi[2]:
            return 0.0
        cx = min(max(p[0], lo[0]), hi[0])
        cy = min(max(p[1], lo[1]), hi[1])
        cz = min(max(p[2], lo[2]), hi[2])
        d = math.sqrt((p[0] - cx) ** 2 + (p[1] - cy) ** 2 + (p[2] - cz) ** 2)
        if d < best:
            best = d
    return best


def bin_estimate_clearance(q):
    """Jeu approché : points du segment L2 moins le rayon du maillage."""
    pts = arm_points(*q)
    elbow, wrist = pts[1], pts[2]
    best = 1e9
    for i in range(6):
        t = i / 5.0
        p = (elbow[0] + (wrist[0] - elbow[0]) * t,
             elbow[1] + (wrist[1] - elbow[1]) * t,
             elbow[2] + (wrist[2] - elbow[2]) * t)
        best = min(best, _point_to_walls(p) - L2_RADIUS)
    # L1 / bec, rayon plus petit
    for a, b, rad in ((pts[0], pts[1], 0.030), (pts[2], pts[3], 0.025)):
        for i in range(4):
            t = i / 3.0
            p = (a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)
            best = min(best, _point_to_walls(p) - rad)
    return best


def pick_solution(cands, yaw, a3_pref=-math.pi / 2, require_clear=True, near=None):
    """Choisit une solution sans collision, jeu bac suffisant, articulations proches de near."""
    ranked = []
    for c in cands:
        q = (yaw, c['q2'], c['q3'], c['q4'])
        if pose_hits(*q):
            continue
        est = bin_estimate_clearance(q)
        near_pen = 0.0
        if near is not None:
            near_pen = -abs(c['q2'] - near[0]) - abs(c['q3'] - near[1]) - abs(c['q4'] - near[2])
        ranked.append((near_pen, est, -abs(c['a3'] - a3_pref), -c['miss'], id(c), c))
    ranked.sort(reverse=True)
    for _n, est, _a, _m, _i, c in ranked[:12]:
        if require_clear and est < MIN_BIN_CLEAR - 0.004:
            continue
        clear = bin_mesh_clearance((yaw, c['q2'], c['q3'], c['q4']))
        if require_clear and clear < MIN_BIN_CLEAR:
            continue
        out = dict(c)
        out['clear'] = clear
        out['yaw'] = yaw
        return out
    if require_clear:
        return pick_solution(cands, yaw, a3_pref, require_clear=False, near=near)
    if not ranked:
        return None
    c = dict(ranked[0][5])
    c['clear'] = bin_mesh_clearance((yaw, c['q2'], c['q3'], c['q4']))
    c['yaw'] = yaw
    return c


def _load_stl_points(path, step=12):
    data = open(path, 'rb').read()
    n = struct.unpack_from('<I', data, 80)[0]
    pts = []
    off = 84
    for i in range(n):
        if i % step == 0:
            tri = struct.unpack_from('<9f', data, off + 12)
            for k in (0, 1, 2):
                pts.append((tri[3 * k] * 0.001, tri[3 * k + 1] * 0.001, tri[3 * k + 2] * 0.001))
        off += 50
    return pts


def _meshes():
    global _MESHES
    if _MESHES is not None:
        return _MESHES
    here = os.path.dirname(os.path.abspath(__file__))
    mesh = os.path.normpath(os.path.join(here, '..', '..', 'meshes'))
    _MESHES = {
        's2': _load_stl_points(os.path.join(mesh, 'link_s2_print.stl'), 12),
        's3': (
            _load_stl_points(os.path.join(mesh, 'link_s3_print.stl'), 12)
            + _load_stl_points(os.path.join(mesh, 'link_s3_alu.stl'), 12)
            + _load_stl_points(os.path.join(mesh, 'link_s3_dark.stl'), 12)
        ),
        's4': (
            _load_stl_points(os.path.join(mesh, 'link_s4_print.stl'), 10)
            + _load_stl_points(os.path.join(mesh, 'link_s4_dark.stl'), 10)
        ),
    }
    return _MESHES


def _min_dist_walls(points):
    best = 1e9
    for center, size in _BIN_WALLS:
        lo = (center[0] - size[0] * 0.5, center[1] - size[1] * 0.5, center[2] - size[2] * 0.5)
        hi = (center[0] + size[0] * 0.5, center[1] + size[1] * 0.5, center[2] + size[2] * 0.5)
        for p in points:
            cx = min(max(p[0], lo[0]), hi[0])
            cy = min(max(p[1], lo[1]), hi[1])
            cz = min(max(p[2], lo[2]), hi[2])
            if lo[0] <= p[0] <= hi[0] and lo[1] <= p[1] <= hi[1] and lo[2] <= p[2] <= hi[2]:
                return 0.0
            d = math.sqrt((p[0] - cx) ** 2 + (p[1] - cy) ** 2 + (p[2] - cz) ** 2)
            if d < best:
                best = d
    return best


def bin_mesh_clearance(q):
    """Jeu minimal (m) des maillages L1/L2/L3 avec les parois du bac."""
    q1, q2, q3, q4 = q
    fk = proto_fk(q1, q2, q3, q4)
    meshes = _meshes()
    clouds = (
        [_add(T_S1, _apply(fk['R2'], p)) for p in meshes['s2']],
        [_add(fk['elbow'], _apply(fk['R3'], p)) for p in meshes['s3']],
        [_add(fk['wrist'], _apply(fk['R4'], p)) for p in meshes['s4']],
    )
    return min(_min_dist_walls(cloud) for cloud in clouds)


def arm_points(yaw, q2, q3, q4):
    a1 = A1_0 - q2
    a2 = A2_0 - (q2 + q3)
    a3 = A3_0 - q2 - q3 + q4
    sx = SHOULDER_X - SHOULDER_Y * math.sin(yaw)
    sy = SHOULDER_Y * math.cos(yaw)
    shoulder = (sx, sy, SHOULDER_Z)
    points = [shoulder]
    along = 0.0
    height = 0.0
    for length, angle, y_off in ((L1, a1, 0.0), (L2, a2, WRIST_Y), (L3 + TIP, a3, TIP_Y)):
        along += length * math.cos(angle)
        height += length * math.sin(angle)
        points.append((
            sx + along * math.cos(yaw) - y_off * math.sin(yaw),
            sy + along * math.sin(yaw) + y_off * math.cos(yaw),
            SHOULDER_Z + height,
        ))
    return points


def _in_aabb(point, low, high):
    return all(low[i] <= point[i] <= high[i] for i in range(3))


def _in_wheel(point):
    x, y, z = point
    for cx, cy in WHEEL_XY:
        if abs(y - cy) <= WHEEL_HALF_W and math.hypot(x - cx, z - WHEEL_Z) <= WHEEL_R:
            return True
        if math.hypot(x - cx, y - cy) < WHEEL_R + 0.015 and z < WHEEL_Z + WHEEL_R:
            return True
    return False


def _in_bin_wall(point):
    if not _in_aabb(point, BIN_LO, BIN_HI):
        return False
    return not _in_aabb(point, BIN_OPEN_LO, BIN_OPEN_HI)


def _in_chassis_solid(point):
    x, y, z = point
    if not (CHASSIS_LO[0] <= x <= CHASSIS_HI[0] and abs(y) <= CHASSIS_HI[1]):
        return False
    if CHASSIS_LO[2] <= z <= WHEEL_Z + WHEEL_R:
        return True
    if x >= MAST_X and abs(y) <= MAST_Y and WHEEL_Z + WHEEL_R <= z <= MAST_Z:
        return True
    return False


def pose_hits(yaw, q2, q3, q4):
    points = arm_points(yaw, q2, q3, q4)
    shoulder = points[0]
    for i in range(6):
        t = i / 5.0
        p = tuple(points[0][k] + (points[1][k] - points[0][k]) * t for k in range(3))
        for j in range(6):
            s = j / 5.0
            q = tuple(points[2][k] + (points[3][k] - points[2][k]) * s for k in range(3))
            if math.dist(p, q) < LINK_GAP:
                return True
    for index in range(3):
        for step in range(PATH_SAMPLES):
            t = step / (PATH_SAMPLES - 1)
            point = tuple(points[index][k] + (points[index + 1][k] - points[index][k]) * t for k in range(3))
            if math.dist(point, shoulder) < 0.06:
                continue
            if _in_wheel(point) or _in_bin_wall(point) or _in_chassis_solid(point):
                return True
    return False


def canopy_y_ok(tip_y, weed_y_sign, lifting_on_ridge):
    """Hors butte, le TCP doit rester dans l'allée (bord du houppier ≈ |y| 0,35 m à pas 0,95 m)."""
    if lifting_on_ridge:
        return True
    return abs(tip_y) < 0.35


def _lerp_q(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(4))


def path_clearance(waypoints):
    """Jeu min maillage/bac et collisions châssis le long des jalons interpolés.

    waypoints : liste de (q1,q2,q3,q4). Retourne (ok, min_clear_m, reason).
    """
    min_c = 1e9
    # Jalons : jeu maillage exact. Interpolations : squelette + rayon L2, maillage si doute.
    for q in waypoints:
        if pose_hits(*q):
            return False, 0.0, 'chassis_or_bin_wall'
        clear = bin_mesh_clearance(q)
        if clear < min_c:
            min_c = clear
        if clear < MIN_BIN_CLEAR:
            return False, min_c, 'bin_clearance'
    for start, end in zip(waypoints, waypoints[1:]):
        for step in range(1, PATH_SAMPLES):
            q = _lerp_q(start, end, step / PATH_SAMPLES)
            if pose_hits(*q):
                return False, 0.0, 'chassis_or_bin_wall'
            est = bin_estimate_clearance(q)
            if est < MIN_BIN_CLEAR + 0.005:
                clear = bin_mesh_clearance(q)
            else:
                clear = est
            if clear < min_c:
                min_c = clear
            if clear < MIN_BIN_CLEAR:
                return False, min_c, 'bin_clearance'
    return True, min_c, ''


def along_for_tcp_y(yaw, y_des):
    s = math.sin(yaw)
    if abs(s) < 1e-6:
        return None
    return (y_des - TIP_Y * math.cos(yaw)) / s


def plan_pick(x_stem, y_stem, z_stem, current_q=None):
    """Planifie W0–W5 pour une tige en coordonnées robot.

    z_stem est l'origine du PROTO (dessus de butte). Saisie à +GRASP_HEIGHT.
    Retourne dict ou None.
    """
    z_aim = z_stem + GRASP_HEIGHT
    found = yaw_and_along(x_stem, y_stem)
    if found is None:
        return None
    yaw, along = found
    # Saisie
    grasp_cands = solve_arm(along, z_aim, a3_min=-1.40, a3_max=-0.50)
    grasp = pick_solution(grasp_cands, yaw, a3_pref=-0.85, require_clear=True)
    if grasp is None:
        return None
    tip = gripper_local(yaw, grasp['q2'], grasp['q3'], grasp['q4'])
    miss = math.sqrt((tip[0] - x_stem) ** 2 + (tip[1] - y_stem) ** 2 + (tip[2] - z_aim) ** 2)
    if miss > 0.005:
        return None

    # Approche au-dessus
    near_g = (grasp['q2'], grasp['q3'], grasp['q4'])
    approach = pick_solution(
        solve_arm(along, z_aim + APPROACH_DZ, a3_min=-1.50, a3_max=-0.20),
        yaw, a3_pref=grasp['a3'], require_clear=True, near=near_g,
    )
    if approach is None:
        approach = grasp

    # Tirage vertical
    lift = None
    for z_lift in (LIFT_Z, 0.45, 0.40, 0.35, 0.30):
        lift = pick_solution(
            solve_arm(along, z_lift, a3_min=-1.60, a3_max=0.30),
            yaw, a3_pref=-0.6, require_clear=True, near=near_g,
        )
        if lift is not None:
            lift['z'] = z_lift
            break
    if lift is None:
        return None

    # Rétraction dans le plan du bras, même lacet, y vers l'allée
    y_des = math.copysign(RETRACT_Y, y_stem if abs(y_stem) > 1e-6 else 1.0)
    retract_along = along_for_tcp_y(yaw, y_des)
    retract = None
    if retract_along is not None and retract_along > 0.05:
        near_l = (lift['q2'], lift['q3'], lift['q4'])
        retract = pick_solution(
            solve_arm(retract_along, lift['z'], a3_min=-3.1, a3_max=3.1, miss_max=0.008),
            yaw, a3_pref=1.0, require_clear=True, near=near_l,
        )
    if retract is None:
        return None

    q_grasp = (yaw, grasp['q2'], grasp['q3'], grasp['q4'])
    q_approach = (yaw, approach['q2'], approach['q3'], approach['q4'])
    q_lift = (yaw, lift['q2'], lift['q3'], lift['q4'])
    q_retract = (yaw, retract['q2'], retract['q3'], retract['q4']) if retract else None
    q_fold = (yaw, 0.0, CLEAR_Q3, 0.0)
    q_slew = (0.0, 0.0, CLEAR_Q3, 0.0)
    q_release = RELEASE_Q
    q_home = (0.0, 0.0, 0.0, 0.0)
    current = current_q if current_q is not None else q_home

    steps = [
        ('raise', (current[0], 0.0, CLEAR_Q3, 0.0), GRIP_OPEN),
        ('slew', (yaw, 0.0, CLEAR_Q3, 0.0), GRIP_OPEN),
        ('approach', q_approach, GRIP_OPEN),
        ('descend', q_grasp, GRIP_OPEN),
        ('grip', q_grasp, GRIP_CLOSED),
        ('lift', q_lift, GRIP_CLOSED),
    ]
    if q_retract is not None:
        steps.append(('retract', q_retract, GRIP_CLOSED))
    steps.extend([
        ('fold', q_fold, GRIP_CLOSED),
        ('transfer', q_slew, GRIP_CLOSED),
        ('release_pose', q_release, GRIP_CLOSED),
        ('open', q_release, GRIP_OPEN),
        ('stow', q_home, 0.0),
    ])

    qs = [current] + [s[1] for s in steps]
    ok, min_c, reason = path_clearance(qs)
    if not ok:
        return None

    return {
        'yaw': yaw,
        'along': along,
        'miss': miss,
        'clear': min_c,
        'grasp': q_grasp,
        'tip': tip,
        'z_aim': z_aim,
        'steps': steps,
        'reason': reason,
    }
