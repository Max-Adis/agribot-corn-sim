"""Fourrière ARRIÈRE : demi-tour A→B, décalages en S, suivi Stanley (odom + IMU).

Pas de spin sur place, et jamais de virage dans la fourrière avant (côté dock).
Les changements de file se font à x>3 : on recule dans l'allée déjà sarclée,
puis un S (ou 2×90° + milieu) à ω bas, puis au moins 1 m de pré-alignement
sur l'axe suivant avant d'entrer. Les commandes roues restent bien sous la
saturation (4,8 rad/s).
"""
from __future__ import annotations

import math

TRACK = 0.480
WHEEL_R = 0.0825
# Mesure nored 2026-11-27 : r_cmd=0,50 m, v=0,12 m/s, arc 120° CCW,
# r_eff (corde)=0,852 m, r_eff (fit)=0,967 m, ratio ≈ 1,70.
# Le frottement pneu/sol reste 1,2 (déjà élevé, pas augmenté).
# On corrige la commande de lacet (modèle cinématique), pas la physique.
SKID = 1.50
# Espace fourrière : buttes jusqu'à |x|=3,20 m, clôture arrière 6,50, dalle dock ≈ -6,20.
RIDGE_END = 3.20
CLEAR = 0.55  # centre robot au-delà du pied de butte (demi-longueur 0,45 + marge)
PREALIGN = 1.20
NOMINAL_R = 0.55
DS = 0.04
# Plafond des manœuvres : bien sous la saturation contrôleur (4,8 rad/s).
WHEEL_CMD_MAX = 2.8  # bien sous 4,8 ; 2,2 sous-virait le 180° A→B (r=0,55, SKID=1,5)
WHEEL_ROLL_MIN = 0.045  # m/s, les deux roues restent en roulement
# Palier d'arrivée en marche arrière (centre robot), loin de la clôture 6,50.
REAR_STAGE_X = 3.95
X_REAR_MIN = 3.85
X_REAR_MAX = 5.90


def wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _straight(x0, y0, x1, y1, tag, ds=DS):
    dist = math.hypot(x1 - x0, y1 - y0)
    yaw = math.atan2(y1 - y0, x1 - x0)
    n = max(int(round(dist / ds)), 1)
    pts = []
    for i in range(n + 1):
        t = i / n
        pts.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0), yaw, tag))
    return pts


def _arc(cx, cy, r, a0, a1, ccw, tag, ds=DS):
    da = a1 - a0
    if ccw:
        if da <= 0.0:
            da += 2.0 * math.pi
    else:
        if da >= 0.0:
            da -= 2.0 * math.pi
    length = abs(da) * r
    n = max(int(round(length / ds)), 1)
    pts = []
    for i in range(n + 1):
        a = a0 + da * i / n
        x = cx + r * math.cos(a)
        y = cy + r * math.sin(a)
        yaw = wrap(a + math.pi / 2.0 if ccw else a - math.pi / 2.0)
        pts.append((x, y, yaw, tag))
    return pts


def _merge(chunks):
    out = []
    for chunk in chunks:
        if not chunk:
            continue
        if out and math.hypot(chunk[0][0] - out[-1][0], chunk[0][1] - out[-1][1]) < 1e-6:
            chunk = chunk[1:]
        out.extend(chunk)
    return out


def _s_curve(x, y, yaw, dy, r, tag='shift'):
    """Deux arcs de rayon r, décalage latéral dy (monde, +Y), cap inchangé."""
    if abs(dy) < 0.015 or r < 0.05:
        return [], x, y, yaw
    c = max(-0.99, min(0.99, 1.0 - abs(dy) / (2.0 * r)))
    beta = math.acos(c)
    heading0 = 0.0 if abs(wrap(yaw)) < 0.5 else math.pi
    plus = dy > 0.0
    # Cap 0, +Y : CCW puis CW. Cap 0, −Y : CW puis CCW.
    # Cap π, +Y : CW puis CCW (droite = +Y). Cap π, −Y : CCW puis CW.
    if heading0 == 0.0:
        first_ccw = plus
    else:
        first_ccw = not plus
    if heading0 == 0.0:
        if first_ccw:
            c1 = (x, y + r)
            a0, a1 = -math.pi / 2.0, -math.pi / 2.0 + beta
        else:
            c1 = (x, y - r)
            a0, a1 = math.pi / 2.0, math.pi / 2.0 - beta
        pts = _arc(c1[0], c1[1], r, a0, a1, first_ccw, tag)
        ex, ey, eh, _ = pts[-1]
        if first_ccw:
            # second CW
            c2 = (ex + r * math.sin(eh), ey - r * math.cos(eh))
            a0b, a1b = eh + math.pi / 2.0, heading0 + math.pi / 2.0
            pts += _arc(c2[0], c2[1], r, a0b, a1b, False, tag)[1:]
        else:
            c2 = (ex - r * math.sin(eh), ey + r * math.cos(eh))
            a0b, a1b = eh - math.pi / 2.0, heading0 - math.pi / 2.0
            pts += _arc(c2[0], c2[1], r, a0b, a1b, True, tag)[1:]
    else:
        # heading π, first_ccw means toward −Y
        if first_ccw:
            c1 = (x, y - r)
            a0, a1 = math.pi / 2.0, math.pi / 2.0 + beta
        else:
            c1 = (x, y + r)
            a0, a1 = -math.pi / 2.0, -math.pi / 2.0 - beta
        pts = _arc(c1[0], c1[1], r, a0, a1, first_ccw, tag)
        ex, ey, eh, _ = pts[-1]
        if first_ccw:
            # second CW, heading back to π
            c2 = (ex + r * math.sin(eh), ey - r * math.cos(eh))
            a0b = eh + math.pi / 2.0
            a1b = math.pi + math.pi / 2.0
            pts += _arc(c2[0], c2[1], r, a0b, a1b, False, tag)[1:]
        else:
            c2 = (ex - r * math.sin(eh), ey + r * math.cos(eh))
            a0b = eh - math.pi / 2.0
            a1b = math.pi - math.pi / 2.0
            pts += _arc(c2[0], c2[1], r, a0b, a1b, True, tag)[1:]
    ex, ey, eh, _ = pts[-1]
    return pts, ex, ey, eh


def build_uturn(x, y, yaw, y_goal, work_yaw, at_rear, radius=NOMINAL_R, prealign=PREALIGN):
    """Polyline (x, y, yaw, tag) depuis la pose odométrique courante jusqu'à l'entrée d'allée.

    Géométrie voulue (rayon nominal). Le suiveur rattrape le glissement.
    """
    dy = y_goal - y
    go_plus_y = dy >= 0.0
    r = max(radius, 0.55)  # assez large pour rouler des deux côtés (pas de pivot)
    mid = abs(dy) - 2.0 * r
    use_bulb = mid < 0.02
    extra = 0.0 if not use_bulb else (2.0 * r - abs(dy))

    # Sortie RELATIVE. À l'avant, ne pas dépasser la rampe du dock (≈ -5,69 m) :
    # le capot (centre − 0,45) doit rester > -5,60, donc le centre ≥ -5,15,
    # sinon les roues patinent sur la dalle et l'odom part en vrille.
    EXIT_FWD = 1.55
    if use_bulb:
        # La poire (S + 180°) déborde encore de ~ r + 2 r sinβ : partir plus près des rangs.
        if at_rear:
            x_turn = min(x + 0.70, 4.25)
            if x_turn < x:
                x_turn = x
        else:
            prealign = min(prealign, 1.05)
            x_turn = max(x - 0.55, -4.05)
            if x_turn > x:
                x_turn = x
    elif at_rear:
        x_turn = x + EXIT_FWD
        x_turn = max(x + 0.45, min(x_turn, x + 1.80))
        x_turn = min(x_turn, 5.70 - r)
    else:
        FRONT_CENTER_LIMIT = -5.15
        prealign = min(prealign, 1.05)
        x_turn = x - EXIT_FWD
        x_turn = min(x - 0.45, max(x_turn, x - 1.80))
        x_turn = max(x_turn, FRONT_CENTER_LIMIT + r)
        x_turn = min(x_turn, -3.80 - prealign)

    chunks = []
    chunks.append(_straight(x, y, x_turn, y, 'exit'))

    if use_bulb:
        # S d'abord (s'éloigner un peu), puis un 180° de rayon r qui tombe sur y_goal.
        y_s = y_goal - (2.0 * r if go_plus_y else -2.0 * r)
        s_pts, xs, ys, hs = _s_curve(x_turn, y, math.pi if not at_rear else 0.0, y_s - y, r, 'shift')
        chunks.append(s_pts)
        if at_rear:
            if go_plus_y:
                chunks.append(_arc(xs, ys + r, r, -math.pi / 2.0, math.pi / 2.0, True, 'arc2'))
            else:
                chunks.append(_arc(xs, ys - r, r, math.pi / 2.0, -math.pi / 2.0, False, 'arc2'))
            # fin (xs, y_goal) cap π
            chunks.append(_straight(xs, y_goal, xs - prealign, y_goal, 'prealign'))
        else:
            if go_plus_y:
                chunks.append(_arc(xs, ys + r, r, -math.pi / 2.0, -math.pi - math.pi / 2.0, False, 'arc2'))
            else:
                chunks.append(_arc(xs, ys - r, r, math.pi / 2.0, math.pi + math.pi / 2.0, True, 'arc2'))
            chunks.append(_straight(xs, y_goal, xs + prealign, y_goal, 'prealign'))
    elif at_rear:
        if go_plus_y:
            chunks.append(_arc(x_turn, y + r, r, -math.pi / 2.0, 0.0, True, 'arc1'))
            if mid > 0.02:
                chunks.append(_straight(x_turn + r, y + r, x_turn + r, y_goal - r, 'shift'))
            chunks.append(_arc(x_turn, y_goal - r, r, 0.0, math.pi / 2.0, True, 'arc2'))
            chunks.append(_straight(x_turn, y_goal, x_turn - prealign, y_goal, 'prealign'))
        else:
            chunks.append(_arc(x_turn, y - r, r, math.pi / 2.0, 0.0, False, 'arc1'))
            if mid > 0.02:
                chunks.append(_straight(x_turn + r, y - r, x_turn + r, y_goal + r, 'shift'))
            chunks.append(_arc(x_turn, y_goal + r, r, 0.0, -math.pi / 2.0, False, 'arc2'))
            chunks.append(_straight(x_turn, y_goal, x_turn - prealign, y_goal, 'prealign'))
    else:
        if go_plus_y:
            chunks.append(_arc(x_turn, y + r, r, -math.pi / 2.0, -math.pi, False, 'arc1'))
            if mid > 0.02:
                chunks.append(_straight(x_turn - r, y + r, x_turn - r, y_goal - r, 'shift'))
            chunks.append(_arc(x_turn, y_goal - r, r, math.pi, math.pi / 2.0, False, 'arc2'))
            chunks.append(_straight(x_turn, y_goal, x_turn + prealign, y_goal, 'prealign'))
        else:
            chunks.append(_arc(x_turn, y - r, r, math.pi / 2.0, math.pi, True, 'arc1'))
            if mid > 0.02:
                chunks.append(_straight(x_turn - r, y - r, x_turn - r, y_goal + r, 'shift'))
            chunks.append(_arc(x_turn, y_goal + r, r, math.pi, 3.0 * math.pi / 2.0, True, 'arc2'))
            chunks.append(_straight(x_turn, y_goal, x_turn + prealign, y_goal, 'prealign'))

    path = _merge(chunks)
    # Dernier point : cap de travail normalisé.
    if path:
        x1, y1, _, tag = path[-1]
        path[-1] = (x1, y1, wrap(work_yaw), tag)
    return path, {'x_turn': x_turn, 'radius': r, 'mid': mid, 'prealign': prealign, 'at_rear': at_rear, 'bulb': use_bulb, 'extra': extra}



def _headed_straight(x0, y0, x1, y1, yaw, tag, ds=DS):
    """Segment dont le cap véhicule est imposé (peut être opposé au déplacement)."""
    dist = math.hypot(x1 - x0, y1 - y0)
    n = max(int(round(dist / ds)) if dist > 1e-9 else 1, 1)
    pts = []
    for i in range(n + 1):
        t = i / n
        pts.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0), wrap(yaw), tag))
    return pts


def _arc_reverse(cx, cy, r, a0, a1, ccw, tag, ds=DS):
    """Arc parcouru en marche arrière : cap véhicule = tangente + π."""
    pts = _arc(cx, cy, r, a0, a1, ccw, tag, ds=ds)
    return [(x, y, wrap(yaw + math.pi), tg) for x, y, yaw, tg in pts]


def _s_curve_reverse(x, y, yaw, dy, r, tag='rshift'):
    """S en marche arrière : déplacement opposé au cap, cap inchangé aux extrémités."""
    travel_yaw = wrap(yaw + math.pi)
    pts, ex, ey, eh = _s_curve(x, y, travel_yaw, dy, r, tag)
    flipped = [(px, py, wrap(ph + math.pi), tg) for px, py, ph, tg in pts]
    return flipped, ex, ey, wrap(eh + math.pi)


def _reverse_two90(xs, ys, y_goal, r, dy):
    """Deux quarts de tour en marche arrière + milieu, cap π → π, x final = xs+2r."""
    chunks = []
    if dy > 0.0:
        chunks.append(_arc_reverse(xs, ys + r, r, -math.pi / 2.0, 0.0, True, 'rarc1'))
        mid0 = (xs + r, ys + r)
        mid1 = (xs + r, y_goal - r)
        if abs(mid1[1] - mid0[1]) > 0.02:
            chunks.append(_headed_straight(mid0[0], mid0[1], mid1[0], mid1[1], -math.pi / 2.0, 'rshift'))
        chunks.append(_arc_reverse(xs + 2.0 * r, y_goal - r, r, math.pi, math.pi / 2.0, False, 'rarc2'))
    else:
        chunks.append(_arc_reverse(xs, ys - r, r, math.pi / 2.0, 0.0, False, 'rarc1'))
        mid0 = (xs + r, ys - r)
        mid1 = (xs + r, y_goal + r)
        if abs(mid1[1] - mid0[1]) > 0.02:
            chunks.append(_headed_straight(mid0[0], mid0[1], mid1[0], mid1[1], math.pi / 2.0, 'rshift'))
        chunks.append(_arc_reverse(xs + 2.0 * r, y_goal + r, r, math.pi, 1.5 * math.pi, True, 'rarc2'))
    return _merge(chunks)


def build_rear_shift(x, y, yaw, y_goal, prealign=2.00, radius=0.80):
    """Décalage latéral en fourrière ARRIÈRE, cap de travail π inchangé.

    On recule (x croissant) pour changer de file, puis on pré-aligne au moins
    1 m en avant (x décroissant) sur l'axe cible. Reste dans x ∈ [3,85, 5,90].
    """
    dy = y_goal - y
    heading = math.pi
    # Palier plus profond (4,40) : plus de marge avant les rangs si le suivi dévie.
    xs = min(max(x, 4.40), 4.50)
    r = max(radius, 0.80)
    kind = 'none'
    if abs(dy) >= 2.0 * r - 0.02:
        r_max = max((X_REAR_MAX - xs) / 2.0, 0.55)
        r = min(r, r_max)
        kind = 'two90'
    elif abs(dy) >= 0.03:
        kind = 's_rev'

    chunks = []
    if abs(xs - x) > 0.04:
        tag = 'exit_rev' if xs > x else 'exit'
        chunks.append(_headed_straight(x, y, xs, y, heading, tag))

    if kind == 's_rev':
        pts, ex, ey, _eh = _s_curve_reverse(xs, y, heading, dy, r, 'rshift')
        chunks.append(pts)
        x_pre0 = ex
        y_end = ey
    elif kind == 'two90':
        mid = abs(dy) - 2.0 * r
        pts = _reverse_two90(xs, y, y_goal, r, dy)
        chunks.append(pts)
        x_pre0, y_end = pts[-1][0], pts[-1][1]
        _ = mid
    else:
        x_pre0, y_end = xs, y

    x_pre1 = x_pre0 - prealign
    if x_pre1 < X_REAR_MIN:
        x_pre1 = X_REAR_MIN
    pre_len = x_pre0 - x_pre1
    chunks.append(_headed_straight(x_pre0, y_goal, x_pre1, y_goal, heading, 'prealign'))
    path = _merge(chunks)
    xs_all = [p[0] for p in path] if path else [x]
    ys_all = [p[1] for p in path] if path else [y]
    meta = {
        'kind': kind,
        'radius': r,
        'prealign': pre_len,
        'x_stage': xs,
        'x_turn': xs,
        'x_end': path[-1][0] if path else x,
        'y_end': path[-1][1] if path else y,
        'x_min': min(xs_all),
        'x_max': max(xs_all),
        'y_min': min(ys_all),
        'y_max': max(ys_all),
        'at_rear': True,
        'mid': (abs(dy) - 2.0 * r) if kind == 'two90' else 0.0,
        'n': len(path),
    }
    return path, meta



def build_dock_stage(x, y, xs=-4.90):
    """Marche arrière cap π jusqu'au palier du 180° (fourrière avant, hors dalle)."""
    y0 = y
    path = _headed_straight(x, y, xs, y0, math.pi, 'exit_rev')
    meta = {
        'kind': 'dock_stage',
        'radius': 0.0,
        'x_min': min(x, xs),
        'x_max': max(x, xs),
        'y_min': min(y, y0),
        'y_max': max(y, y0),
        'x_end': xs,
        'y_end': y0,
        'n': len(path),
        'prealign': 0.0,
        'x_turn': xs,
        'mid': 0.0,
    }
    return path, meta


def build_dock_turn(x, y, yaw, dock_x=-7.0, dock_y=0.0, radius=0.55):
    """Accostage : 180° AVANT r=0,55 en fourrière avant, puis créneau cap 0.

    Le 180° arrière serré sur dalle (r≈0,22) sous-vire ; le 180° arrière r=0,55
    dans la zone avant n'a pas fait tourner le cap (roues saturées, IMU figé).
    On reprend le 180° AVANT prouvé A→B : cap π, ventre vers l'OUEST, r=0,55,
    dans la zone libre entre la bordure (x=−6,0) et les buttes (x=−3,20).
    Le palier est xs=−4,90 (x_min≈−5,45, encore à l'est de la rampe).
    Ensuite créneau arrière cap 0 jusqu'au box ; y est revenu à 0 avant la benne.
    """
    r = max(radius, 0.55)
    xs = -4.90
    heading = math.pi
    chunks = []
    y0 = y
    # Si on n'est pas encore au palier, l'appelant est censé avoir stagé ;
    # on tolère un petit reliquat.
    if x < xs - 0.03:
        chunks.append(_headed_straight(x, y, xs, y0, heading, 'exit_rev'))
    elif x > xs + 0.03:
        chunks.append(_headed_straight(x, y, xs, y0, heading, 'exit'))
    # 180° sud, marche AVANT, ventre ouest. Fin (xs, y0-2r, cap 0).
    chunks.append(_arc(xs, y0 - r, r, math.pi / 2.0, math.pi / 2.0 + math.pi, True, 'arc1'))
    x1, y1, h1, _ = chunks[-1][-1]
    dy = dock_y - y1
    if abs(dy) < 0.02:
        chunks.append(_headed_straight(x1, y1, dock_x, dock_y, 0.0, 'prealign'))
    else:
        r_s = max(0.80, abs(dy) / 2.0 + 0.10)
        pts, ex, ey, eh = _s_curve_reverse(x1, y1, 0.0, dy, r_s, 'rshift')
        clipped = [pt for pt in pts if pt[0] >= dock_x - 0.02]
        if not clipped:
            clipped = [pts[0], (dock_x, dock_y, 0.0, 'prealign')]
        else:
            if clipped[-1][0] > dock_x + 0.08:
                clipped.append((dock_x, dock_y, 0.0, 'prealign'))
            else:
                clipped[-1] = (dock_x, dock_y, 0.0, 'prealign')
        chunks.append(clipped)
    path = _merge(chunks)
    if path:
        x_e, y_e, _, tag = path[-1]
        path[-1] = (x_e, y_e, 0.0, tag)
    xs_all = [p[0] for p in path] if path else [x]
    ys_all = [p[1] for p in path] if path else [y]
    meta = {
        'kind': 'dock_fwd_180',
        'radius': r,
        'x_min': min(xs_all),
        'x_max': max(xs_all),
        'y_min': min(ys_all),
        'y_max': max(ys_all),
        'x_end': path[-1][0] if path else x,
        'y_end': path[-1][1] if path else y,
        'n': len(path),
        'prealign': 1.0,
        'x_turn': xs,
        'mid': 0.0,
    }
    return path, meta


def build_dock_approach(x, y, yaw, dock_x=-7.0, dock_y=0.0):
    """Créneau d'accostage cap 0 : reculer vers le box, y tenu / S si besoin.

    Pas de 180° ici : le cap 0 a déjà été obtenu en fourrière arrière.
    On ne passe jamais cap π à l'ouest de la rampe (cale à x≈−7,56).
    """
    chunks = []
    if abs(wrap(yaw)) > 0.5:
        raise ValueError('build_dock_approach attend un cap ≈ 0, pas %.2f' % yaw)
    dy = dock_y - y
    if abs(dy) >= 0.03:
        r_s = max(0.80, abs(dy) / 2.0 + 0.10)
        pts, ex, ey, eh = _s_curve_reverse(x, y, 0.0, dy, r_s, 'rshift')
        chunks.append(pts)
        x1, y1 = ex, ey
    else:
        x1, y1 = x, y
    # Dernier mètre étiqueté prealign (arrivée du suiveur).
    x_pre = min(x1, dock_x + 1.00)
    if x1 - x_pre > 0.04:
        chunks.append(_headed_straight(x1, y1, x_pre, dock_y, 0.0, 'exit_rev'))
        chunks.append(_headed_straight(x_pre, dock_y, dock_x, dock_y, 0.0, 'prealign'))
    else:
        chunks.append(_headed_straight(x1, y1, dock_x, dock_y, 0.0, 'prealign'))
    path = _merge(chunks)
    path = [pt for pt in path if pt[0] >= dock_x - 0.02]
    if not path:
        path = [(x, y, 0.0, 'prealign'), (dock_x, dock_y, 0.0, 'prealign')]
    else:
        path[-1] = (dock_x, dock_y, 0.0, 'prealign')
    xs_all = [p[0] for p in path]
    ys_all = [p[1] for p in path]
    meta = {
        'kind': 'dock_approach',
        'radius': 0.80,
        'x_min': min(xs_all),
        'x_max': max(xs_all),
        'y_min': min(ys_all),
        'y_max': max(ys_all),
        'x_end': path[-1][0],
        'y_end': path[-1][1],
        'n': len(path),
        'prealign': 1.0,
        'x_turn': x,
        'mid': 0.0,
    }
    return path, meta



def build_rev_uturn(x, y, yaw, y_goal, radius=NOMINAL_R, prealign=PREALIGN):
    """Demi-tour en MARCHE ARRIÈRE en fourrière arrière : cap π → cap 0.

    Cinématiquement, un robot qui recule cap π se déplace comme un robot
    « virtuel » cap 0 en marche avant. On réutilise donc la géométrie du
    demi-tour avant A→B (validée à 2–3 mm) pour ce robot virtuel, puis on
    retourne le cap véhicule de π et on marque les segments en marche arrière.
    Fin : (x≈3,6, y_goal), cap véhicule 0, le robot recule vers −X dans l'allée
    (déjà sarclée) jusqu'au dock, sans jamais tourner côté dock.
    """
    vpath, meta = build_uturn(x, y, 0.0, y_goal, math.pi, True, radius=radius, prealign=prealign)
    remap = {'exit': 'exit_rev', 'shift': 'rshift', 'arc1': 'rarc1', 'arc2': 'rarc2'}
    path = [(px, py, wrap(ph + math.pi), remap.get(tg, tg)) for px, py, ph, tg in vpath]
    if path:
        x1, y1, _, tg = path[-1]
        path[-1] = (x1, y1, 0.0, tg)
    xs_all = [p[0] for p in path]
    ys_all = [p[1] for p in path]
    meta = dict(meta)
    meta.update({
        'kind': 'rev_uturn',
        'x_min': min(xs_all), 'x_max': max(xs_all),
        'y_min': min(ys_all), 'y_max': max(ys_all),
        'n': len(path),
    })
    return path, meta


def wheels_from_vw(v, omega):
    """v signé (m/s), ω (rad/s). Roulement des deux roues, plafond 2,2 rad/s.

    On ne réduit PAS ω en premier : si le différentiel demanderait une roue
    trop lente, on relève cette roue au minimum de roulement (le |v| moyen
    augmente un peu). Couper ω quand |e| est grand empêchait le 180° A→B.
    """
    half = TRACK / 2.0
    v_l = v - omega * half
    v_r = v + omega * half
    if v < 0.0:
        v_l = min(v_l, -WHEEL_ROLL_MIN)
        v_r = min(v_r, -WHEEL_ROLL_MIN)
    elif v > 0.0:
        v_l = max(v_l, WHEEL_ROLL_MIN)
        v_r = max(v_r, WHEEL_ROLL_MIN)
    wl, wr = v_l / WHEEL_R, v_r / WHEEL_R
    m = max(abs(wl), abs(wr), 1e-9)
    if m > WHEEL_CMD_MAX:
        s = WHEEL_CMD_MAX / m
        wl, wr = wl * s, wr * s
    return wl, wr


class PathFollower:
    """Stanley sur la polyline, basse vitesse, marche avant ou arrière selon le cap du chemin."""

    def __init__(self, path, v=0.13, k_stanley=1.4, skid=SKID):
        self.path = path
        self.v = v
        self.k_stanley = k_stanley
        self.skid = skid
        self.idx = 0
        self.arrived = False
        self.hold = 0
        self.e_lat = 0.0
        self.h_err = 0.0
        # Tolérances d'arrivée (pré-alignement). Serrées pour les décalages
        # arrière : un cap à 0,02 rad à l'entrée = 30 mm d'écart 1,5 m plus loin.
        self.tol_e = 0.045
        self.tol_h = 0.07

    def _closest(self, x, y):
        # Cherche autour de l'index courant (la courbe est monotone).
        best_i = self.idx
        best_d = 1e9
        lo = max(0, self.idx - 2)
        hi = min(len(self.path) - 1, self.idx + (8 if abs(self.e_lat) > 0.25 else 25))
        for i in range(lo, hi + 1):
            px, py, _, _ = self.path[i]
            d = (px - x) ** 2 + (py - y) ** 2
            if d < best_d:
                best_d = d
                best_i = i
        # Ne pas reculer le long du chemin (sauf petit glissement).
        if best_i + 2 < self.idx:
            best_i = self.idx
        self.idx = best_i
        return best_i

    def _kappa(self, i):
        i0 = max(0, i - 1)
        i1 = min(len(self.path) - 1, i + 4)
        dist = 0.0
        for k in range(i0, i1):
            dist += math.hypot(self.path[k + 1][0] - self.path[k][0], self.path[k + 1][1] - self.path[k][1])
        if dist < 1e-3:
            return 0.0
        return wrap(self.path[i1][2] - self.path[i0][2]) / dist

    def _segment_reverse(self, i):
        """Vrai si le déplacement le long du chemin est opposé au cap véhicule."""
        if not self.path:
            return False
        i = max(0, min(i, len(self.path) - 1))
        tag = self.path[i][3]
        if tag in ('exit_rev', 'rshift', 'rarc1', 'rarc2') or tag.startswith('r'):
            return True
        if tag in ('exit', 'arc1', 'arc2', 'shift'):
            return False
        # prealign et tags inconnus : déduire du déplacement vs cap véhicule
        # (le créneau d'accostage cap 0 vers x=−7 est en marche arrière).
        j = i if i + 1 < len(self.path) else max(0, i - 1)
        if j + 1 >= len(self.path):
            return False
        x0, y0, yaw0, _ = self.path[j]
        x1, y1, _, _ = self.path[j + 1]
        travel = math.atan2(y1 - y0, x1 - x0)
        return abs(wrap(travel - yaw0)) > (math.pi * 0.5)

    def command(self, x, y, yaw):

        if not self.path:
            self.arrived = True
            return 0.0, 0.0
        i = self._closest(x, y)
        # Point d'anticipation ~0,35 m plus loin.
        look = 0.35
        j = i
        acc = 0.0
        while j + 1 < len(self.path) and acc < look:
            x0, y0, _, _ = self.path[j]
            x1, y1, _, _ = self.path[j + 1]
            acc += math.hypot(x1 - x0, y1 - y0)
            j += 1
        _px, _py, pyaw, _tag = self.path[j]
        px_i, py_i, cyaw, ctag = self.path[i]
        rev = self._segment_reverse(i)
        # Cadre "avant virtuel" = direction de déplacement le long du chemin.
        # En marche arrière, cap véhicule = cap de déplacement + π.
        motion_yaw = wrap(cyaw + (math.pi if rev else 0.0))
        motion_look = wrap(pyaw + (math.pi if self._segment_reverse(j) else 0.0))
        body_motion = wrap(yaw + (math.pi if rev else 0.0))
        # e_ct > 0 si le robot est à gauche du chemin (repère déplacement).
        e = -(x - px_i) * math.sin(motion_yaw) + (y - py_i) * math.cos(motion_yaw)
        self.e_lat = e
        h_err = wrap(motion_yaw - body_motion)
        h_look = wrap(motion_look - body_motion)
        h_err = wrap(0.65 * h_err + 0.35 * h_look)
        self.h_err = wrap(cyaw - yaw)  # erreur de cap véhicule, pour les logs / arrivée
        delta = h_err - math.atan2(self.k_stanley * e, self.v + 0.05)
        v = self.v
        if ctag in ('arc1', 'arc2', 'rarc1', 'rarc2', 'rshift') or abs(delta) > 0.45:
            v = min(v, 0.10)
        if ctag == 'prealign':
            v = min(v, 0.11)
        if ctag in ('exit_rev',):
            v = min(v, 0.11)
        # kappa = d(cap véhicule)/ds le long du chemin (ordre de parcours).
        kappa = self._kappa(i)
        omega_ff = self.skid * v * kappa
        if abs(e) > 0.25:
            v = min(v, 0.11)
            omega_ff *= 0.50
        omega_fb = 2.2 * delta
        omega = clamp(omega_ff + omega_fb, -0.80, 0.80)
        remaining = 0.0
        for k in range(i, len(self.path) - 1):
            remaining += math.hypot(self.path[k + 1][0] - self.path[k][0], self.path[k + 1][1] - self.path[k][1])
        pre_i = next((k for k, p in enumerate(self.path) if p[3] == 'prealign'), len(self.path) - 1)
        along_pre = 0.0
        if i > pre_i:
            for k in range(pre_i, min(i, len(self.path) - 1)):
                along_pre += math.hypot(self.path[k + 1][0] - self.path[k][0], self.path[k + 1][1] - self.path[k][1])
        yaw_err = wrap(cyaw - yaw)
        lined_up = (ctag == 'prealign' and abs(e) < self.tol_e and abs(yaw_err) < self.tol_h
                    and along_pre >= 0.90)
        if lined_up or (remaining < 0.12 and abs(e) < 0.06 and abs(yaw_err) < 0.10 and i >= pre_i):
            self.hold += 1
        else:
            self.hold = 0
        if self.hold > 12:
            self.arrived = True
            return 0.0, 0.0
        v_body = -v if rev else v
        return wheels_from_vw(v_body, omega)

    def info(self):
        i = self.idx
        tag = self.path[i][3] if self.path else ''
        return {
            'idx': i,
            'n': len(self.path),
            'tag': tag,
            'e_lat': self.e_lat,
            'h_err': self.h_err,
            'arrived': self.arrived,
            'reverse': self._segment_reverse(i) if self.path else False,
        }
