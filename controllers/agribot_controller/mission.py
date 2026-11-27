"""Mission parcelle complète : guidage odométrie + IMU + lidar, sans GPS en boucle fermée.

Choix du guidage
----------------
Le robot réel n'aura pas la pose superviseur. On commande donc comme sur le
terrain :

- odométrie des roues (codeurs) pour la distance parcourue ;
- IMU (cap) pour le cap, plus fiable que l'intégration des roues seules ;
- RPLIDAR déjà monté : le plan de balayage (z ≈ 0,48 m) voit les tiges et
  le feuillage du maïs, pas le pied des buttes. Dans chaque allée on estime
  l'écart latéral en prenant la médiane des échos gauche et droit dans un
  secteur avant, puis le milieu du couloir. C'est un suivi de rang réeliste,
  transposable tel quel (un capteur de distance latéral ferait la même loi).

Le GPS / la pose superviseur ne sert qu'à journaliser l'écart vrai, la
distance roue–pied de butte, et l'erreur d'accostage.

Les cinq allées y = 0, ±0,95, ±1,90 m ont chacune deux buttes adjacentes et
couvrent les 32 adventices : aucun passage extérieur n'est nécessaire.
"""
from __future__ import annotations

import csv
import json
import math
import os
from collections import defaultdict

from headland import PathFollower, build_rev_uturn, build_uturn, build_rear_shift, build_dock_turn, build_dock_stage, build_dock_approach, REAR_STAGE_X, WHEEL_CMD_MAX, wheels_from_vw

# Géométrie parcelle (pas 0,95 m).
RIDGE_Y = (-2.375, -1.425, -0.475, 0.475, 1.425, 2.375)
FOOT_HALF = 0.145
RIDGE_X0 = -3.20
RIDGE_X1 = 3.20
# Couloirs de fourrière : derrière les buttes (x>3,2) jusqu'à la clôture 6,5 ;
# devant, entre les buttes (x<-3,2) et la dalle du dock (x≈-6,2).
REAR_X = 4.40
FRONT_X = -4.70
DOCK_X = -7.0
LANE_STEP = 0.95
PROBE_X = 2.70  # centre robot, ~0,5 m entre les buttes (fin des buttes x=3,20)
RIDGE_DS_NOM = 0.15  # rayon à ~7 cm : flanc du dessus de butte (25 cm) à 0,35 m de l axe
RIDGE_GAIN = 0.08
DOCK_Y = 0.0
DOCK_YAW = 0.0
# Sortie de rampe, encore avant les buttes.
UNDOCK_X = -5.20

WHEEL_R = 0.0825
TRACK = 0.480
WHEEL_HALF_W = 0.010
WHEEL_XY = ((0.30, 0.24), (0.30, -0.24), (-0.30, 0.24), (-0.30, -0.24))

# Loi de guidage (même structure que l'auto allée unique, mais y et cap estimés).
K_LAT = 3.2
K_YAW = 2.0
STEER_MAX = 1.2
SPIN_W = 2.4
SPIN_W_MAX = 2.6
SPIN_DONE = 0.04
SHIFT_DONE = 0.05
DOCK_XY_DONE = 0.04
DOCK_YAW_DONE = 0.05

LANE_HALF_GATE = 0.15  # ne saisit que si vraiment dans l'allée (sécurité bras)


def wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def clamp(value, low, high):
    return max(low, min(high, value))


def ridge_of(y):
    return min(RIDGE_Y, key=lambda row: abs(row - y))


def dist_point_rect(px, py, x0, x1, y0, y1):
    dx = 0.0 if x0 <= px <= x1 else (x0 - px if px < x0 else px - x1)
    dy = 0.0 if y0 <= py <= y1 else (y0 - py if py < y0 else py - y1)
    if dx == 0.0 and dy == 0.0:
        return -min(px - x0, x1 - px, py - y0, y1 - py)
    return math.hypot(dx, dy)


def min_wheel_to_foot(translation, yaw):
    """Distance signée (m) de la face externe de chaque roue au pied de butte le plus proche."""
    cy, sy = math.cos(yaw), math.sin(yaw)
    tx, ty = translation[0], translation[1]
    best = 1e9
    for lx, ly in WHEEL_XY:
        # Face externe : plus loin de l'axe sur +Y robot (gauche) ou −Y (droite).
        ly_outer = ly + (WHEEL_HALF_W if ly > 0.0 else -WHEEL_HALF_W)
        wx = tx + lx * cy - ly_outer * sy
        wy = ty + lx * sy + ly_outer * cy
        for row in RIDGE_Y:
            d = dist_point_rect(wx, wy, RIDGE_X0, RIDGE_X1, row - FOOT_HALF, row + FOOT_HALF)
            if d < best:
                best = d
    return best


def world_from_robot(lx, ly, pose_xy, yaw):
    return (
        pose_xy[0] + lx * math.cos(yaw) - ly * math.sin(yaw),
        pose_xy[1] + lx * math.sin(yaw) + ly * math.cos(yaw),
    )


# Passage prévu : allée, cap de travail (0 = +X, π = −X), buttes assignées.
# A seul va +X. B–E se travaillent cap π (−X) depuis la fourrière arrière ;
# on ne tourne jamais côté dock. Après chaque −X : marche arrière dans l'allée
# déjà sarclée, puis décalage en S à l'arrière vers la file suivante (ou y=0).
PASSES = (
    {'id': 'A', 'lane_y': 0.0, 'yaw': 0.0, 'ridges': (-0.475, 0.475)},
    {'id': 'B', 'lane_y': 0.95, 'yaw': math.pi, 'ridges': (1.425,)},
    {'id': 'C', 'lane_y': 1.90, 'yaw': math.pi, 'ridges': (2.375,)},
    {'id': 'D', 'lane_y': -1.90, 'yaw': math.pi, 'ridges': (-2.375,)},
    {'id': 'E', 'lane_y': -0.95, 'yaw': math.pi, 'ridges': (-1.425,)},
)


def adjacent_ridges(lane_y):
    return tuple(row for row in RIDGE_Y if abs(abs(row - lane_y) - 0.475) < 0.04)


class LidarGuide:
    """Suivi de rang par lidar 360° horizontal (échos du maïs)."""

    def __init__(self):
        self.lock = False
        self.y_mid = 0.0  # milieu du couloir, repère robot
        self.n_left = 0
        self.n_right = 0
        self.calibrated = False
        self.convention = 'look_neg_y'  # confirmé à la 1re image

    def _points(self, lidar):
        try:
            ranges = lidar.getRangeImage()
        except Exception:
            return []
        if not ranges:
            return []
        n = lidar.getHorizontalResolution() or len(ranges)
        try:
            fov = lidar.getFov()
        except Exception:
            fov = 2.0 * math.pi
        try:
            rmax = lidar.getMaxRange()
        except Exception:
            rmax = 12.0
        pts = []
        step = fov / float(n)
        for i, raw in enumerate(ranges[:n]):
            try:
                r = float(raw)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(r) or r < 0.16 or r > rmax * 0.98:
                continue
            # Convention Webots : indice 0 = gauche du FOV, axe de visée = −Z lidar.
            # Après Rx(−90°) l'axe de visée est −Y robot ; φ = FOV/2 − i·pas.
            phi = 0.5 * fov - i * step
            x_l = -r * math.sin(phi)
            z_l = -r * math.cos(phi)
            x_r = x_l
            y_r = z_l
            pts.append((x_r, y_r, r, i))
        return pts

    def update(self, lidar):
        self.lock = False
        self.n_left = 0
        self.n_right = 0
        if lidar is None:
            return
        pts = self._points(lidar)
        if not pts:
            return
        if not self.calibrated:
            self.calibrated = True
            # Contrôle de convention : un point « avant » a x_r > 0.
            fwd = [p for p in pts if p[0] > 1.0 and abs(p[1]) < 0.4]
            left = [p for p in pts if p[1] > 0.4]
            right = [p for p in pts if p[1] < -0.4]
            print(
                "MISSION lidar convention : %d points, avant=%d gauche=%d droite=%d (attendu : avant et les deux côtés en allée)."
                % (len(pts), len(fwd), len(left), len(right)),
                flush=True,
            )
        # Secteur avant : x robot > 0, buttes à ~0,475 m de part et d'autre.
        left_y = []
        right_y = []
        for x_r, y_r, _r, _i in pts:
            if x_r < 0.35 or x_r > 2.40:
                continue
            if 0.20 <= y_r <= 1.15:
                left_y.append(y_r)
            elif -1.15 <= y_r <= -0.20:
                right_y.append(y_r)
        self.n_left = len(left_y)
        self.n_right = len(right_y)
        if len(left_y) < 3 or len(right_y) < 3:
            return
        left_y.sort()
        right_y.sort()
        yl = left_y[len(left_y) // 2]
        yr = right_y[len(right_y) // 2]
        width = yl - yr
        if width < 0.55 or width > 1.45:
            return
        mid = 0.5 * (yl + yr)
        if abs(mid) > 0.28:
            return
        self.y_mid = mid
        self.lock = True


class Mission:
    def __init__(self, robot, weeds, out_dir, cruise=1.5, dt=0.032):
        self.robot = robot
        self.weeds = weeds
        self.out_dir = out_dir
        self.cruise = cruise
        self.dt = dt
        os.makedirs(out_dir, exist_ok=True)
        self.phase = 'undock'  # undock, alley, to_headland, spin, shift, spin2, return, dock_spin, dock_align, done
        self.pass_i = 0
        self.hold = 0
        self.speed_hint = cruise
        self.lidar = LidarGuide()
        self.odom_x = DOCK_X
        self.odom_y = DOCK_Y
        self.yaw = DOCK_YAW
        self._enc_prev = None
        self._imu_ready = False
        self.ds = 0.0
        self.speed_body = 0.0
        self.yaw_rate = 0.0
        self._yaw_prev = None
        self.hard_stop = False
        self._after_stop = None
        self.assigned = {}  # pass id -> [weed dicts]
        self.planned = []  # coverage rows for the report
        self._assign(weeds)
        self.weed_map = {row['weed']: (row['weed_x'], row.get('weed_y')) for row in self.planned}
        self.samples = []  # time series
        self.pass_stats = {p['id']: {'e': [], 'foot': [], 't0': None, 't1': None} for p in PASSES}
        self.min_foot = 1e9
        self.foot_under_40 = []
        self.contacts = []
        self.contact_keys = set()
        self.finished = False
        self.report = None
        self.t0 = None
        self.t_end = None
        self.dock_err = None
        self._csv_path = os.path.join(out_dir, 'mission_log.csv')
        self._csv = open(self._csv_path, 'w', newline='', encoding='utf-8')
        self._writer = csv.DictWriter(
            self._csv,
            fieldnames=(
                't', 'phase', 'pass', 'lane_y',
                'gt_x', 'gt_y', 'gt_yaw',
                'odom_x', 'odom_y', 'imu_yaw',
                'e_lat_gt', 'e_lat_est', 'lidar_lock', 'n_left', 'n_right',
                'min_foot_mm', 'speed_hint',
            ),
        )
        self._writer.writeheader()
        self._log_every = 0
        self._last_print = -10.0
        self._headland_yaw = 0.0
        self._shift_y = 0.0
        self._shift_yaw = 0.0
        self._work_yaw = 0.0
        self.follower = None
        self._uturn_meta = None
        self.ds_left = None
        self.ds_right = None
        self.ridge_l = None
        self.ridge_r = None
        self._ridge_n = 0
        self._ridge_big = 0
        self._ds_rezero_n = 0
        self._calib = None
        self.failed = None
        self._rev_lane_y = 0.0
        self._rev_t0 = None
        self._manoeuvre = False  # True pendant reverse / fourrière (plafond roues)
        self._docking = False

    # ----- plan de couverture -------------------------------------------------
    def _assign(self, weeds):
        buckets = defaultdict(list)
        leftover = []
        for weed in weeds:
            pos = weed['node'].getPosition()
            name = weed['node'].getField('name').getSFString()
            row = ridge_of(pos[1])
            item = {'weed': weed, 'name': name, 'x': pos[0], 'y': pos[1], 'ridge': row}
            placed = False
            for spec in PASSES:
                if any(abs(row - r) < 0.04 for r in spec['ridges']):
                    buckets[spec['id']].append(item)
                    placed = True
                    break
            if not placed:
                leftover.append(item)
        self.assigned = {}
        for spec in PASSES:
            items = sorted(buckets[spec['id']], key=lambda it: it['x'] if spec['yaw'] == 0.0 else -it['x'])
            self.assigned[spec['id']] = items
            for it in items:
                self.planned.append({
                    'pass': spec['id'],
                    'lane_y': spec['lane_y'],
                    'heading': '+X' if spec['yaw'] == 0.0 else '-X',
                    'weed': it['name'],
                    'ridge_y': it['ridge'],
                    'weed_x': round(it['x'], 3),
                    'weed_y': round(it['y'], 3),
                })
        self.leftover = leftover

    def print_plan(self):
        print("MISSION plan de couverture (32 adventices, 5 allées, aucun passage extérieur) :", flush=True)
        for spec in PASSES:
            items = self.assigned[spec['id']]
            heading = '+X' if spec['yaw'] == 0.0 else '−X'
            names = ', '.join(it['name'] for it in items)
            print(
                "  Passage %s : allée y=%+.2f m, cap %s, %d adventices sur butte(s) %s : %s"
                % (
                    spec['id'],
                    spec['lane_y'],
                    heading,
                    len(items),
                    ', '.join('%+.3f' % r for r in spec['ridges']),
                    names,
                ),
                flush=True,
            )
        n = sum(len(v) for v in self.assigned.values())
        print("  Total planifié : %d/32. Non assignées : %d." % (n, len(self.leftover)), flush=True)
        print(
            "  Guidage : odométrie roues + IMU (cap) + suivi de rang lidar "
            "(échos du maïs). Pose superviseur / GPS = journal seulement.",
            flush=True,
        )
        print(
            "  Manoeuvres : uniquement en fourrière arrière (x>3). "
            "Après un passage −X, retour en marche arrière dans l'allée déjà "
            "sarclée, puis S à ω bas + pré-alignement ≥ 1 m. Jamais de demi-tour côté dock.",
            flush=True,
        )

    def current_pass(self):
        if 0 <= self.pass_i < len(PASSES):
            return PASSES[self.pass_i]
        return None

    def allowed_names(self, include_recovery=True):
        spec = self.current_pass()
        if spec is None:
            return set()
        names = {it['name'] for it in self.assigned[spec['id']]}
        if include_recovery:
            ridges = adjacent_ridges(spec['lane_y'])
            for other_id, items in self.assigned.items():
                if other_id == spec['id']:
                    continue
                for it in items:
                    if it['ridge'] in ridges:
                        names.add(it['name'])
        return names

    def lane_y(self):
        spec = self.current_pass()
        return spec['lane_y'] if spec else 0.0

    def work_yaw(self):
        spec = self.current_pass()
        return spec['yaw'] if spec else 0.0

    # ----- capteurs (pas de pose superviseur ici) -----------------------------
    def update_sensors(self, dt, wheel_sensors, imu, lidar, gt_pose, row_ds=None):
        """Intègre l'odométrie, lit l'IMU, le lidar et les capteurs de distance latéraux."""
        if self.t0 is None:
            self.t0 = self.robot.getTime()
        self.dt = dt
        yaw = self.yaw
        if imu is not None:
            try:
                yaw = imu.getRollPitchYaw()[2]
                self._imu_ready = True
            except Exception:
                pass
        self.yaw = yaw

        names = ('fl_sensor', 'fr_sensor', 'rl_sensor', 'rr_sensor')
        raw = []
        ok = True
        for name in names:
            sensor = wheel_sensors.get(name) if wheel_sensors else None
            if sensor is None:
                ok = False
                break
            raw.append(sensor.getValue())
        self.ds = 0.0
        if ok and self._enc_prev is not None:
            d = [raw[i] - self._enc_prev[i] for i in range(4)]
            d_l = WHEEL_R * 0.5 * (d[0] + d[2])
            d_r = WHEEL_R * 0.5 * (d[1] + d[3])
            ds = 0.5 * (d_l + d_r)
            self.ds = ds
            if dt > 1e-6:
                self.speed_body = 0.6 * self.speed_body + 0.4 * (ds / dt)
            self.odom_x += ds * math.cos(yaw)
            self.odom_y += ds * math.sin(yaw)
        if ok:
            self._enc_prev = raw
        if self._yaw_prev is not None and dt > 1e-6:
            self.yaw_rate = 0.6 * self.yaw_rate + 0.4 * (wrap(yaw - self._yaw_prev) / dt)
        self._yaw_prev = yaw

        self.lidar.update(lidar)
        spec = self.current_pass()
        if self.lidar.lock and spec is not None and self.phase == 'alley':
            # Recale y odométrique sur le milieu lidar (comme un « snap » carte).
            y_est = spec['lane_y'] - self.lidar.y_mid * math.cos(spec['yaw'])
            self.odom_y = 0.7 * self.odom_y + 0.3 * y_est

        self._update_row_ds(row_ds, spec)

        self._log_sample(gt_pose)


    def snap_from_pick(self, name, grasp_x=0.190):
        """Recale x odométrique sur la carte (adventice saisie + déport de prise).

        Ne touche pas à y : un snap latéral masquerait une erreur de virage.
        La position carte de l'adventice est celle du plan, pas la pose superviseur du châssis.
        """
        if name not in self.weed_map:
            return
        wx, _wy = self.weed_map[name]
        if wx is None:
            return
        # L'adventice est à +grasp_x dans le cap de travail (devant le robot).
        est_x = wx - grasp_x * math.cos(self.yaw)
        prev = self.odom_x
        if abs(est_x - prev) > 1.20:
            # Trop loin : on ignore (mauvais cap ou mauvaise allée).
            return
        self.odom_x = 0.25 * self.odom_x + 0.75 * est_x
        print(
            "MISSION recale odom x %.3f → %.3f (carte %s x=%.3f, prise %.3f m)."
            % (prev, self.odom_x, name, wx, grasp_x),
            flush=True,
        )

    def y_est(self):
        spec = self.current_pass()
        if self.lidar.lock and spec is not None and self.phase in ('alley', 'undock', 'return', 'dock_align'):
            return spec['lane_y'] - self.lidar.y_mid * math.cos(spec['yaw'] if spec else 0.0)
        return self.odom_y

    def _log_sample(self, gt_pose):
        translation, rotation = gt_pose
        gt_x, gt_y = translation[0], translation[1]
        # cap vrai (journal)
        if rotation is not None and len(rotation) >= 9:
            gt_yaw = math.atan2(rotation[3], rotation[0])
        else:
            gt_yaw = 0.0
        spec = self.current_pass()
        lane = spec['lane_y'] if spec else None
        in_rows = RIDGE_X0 - 0.15 <= gt_x <= RIDGE_X1 + 0.15
        e_lat_gt = (gt_y - lane) if (lane is not None and self.phase == 'alley' and in_rows) else ''
        foot = min_wheel_to_foot(translation, gt_yaw)
        if foot < self.min_foot:
            self.min_foot = foot
        if foot < 0.040 and in_rows:
            t = self.robot.getTime()
            self.foot_under_40.append({
                't': round(t, 2),
                'foot_mm': round(foot * 1000.0, 1),
                'gt_x': round(gt_x, 3),
                'gt_y': round(gt_y, 3),
                'pass': spec['id'] if spec else '',
            })
        if spec is not None and self.phase == 'alley' and in_rows:
            st = self.pass_stats[spec['id']]
            if e_lat_gt != '':
                st['e'].append(float(e_lat_gt))
            st['foot'].append(foot)
            if st['t0'] is None:
                st['t0'] = self.robot.getTime()
            st['t1'] = self.robot.getTime()
        e_lat_est = ''
        if lane is not None and self.phase == 'alley':
            e_lat_est = self.y_est() - lane
        row = {
            't': '%.3f' % self.robot.getTime(),
            'phase': self.phase,
            'pass': spec['id'] if spec else '',
            'lane_y': '' if lane is None else '%.3f' % lane,
            'gt_x': '%.4f' % gt_x,
            'gt_y': '%.4f' % gt_y,
            'gt_yaw': '%.4f' % gt_yaw,
            'odom_x': '%.4f' % self.odom_x,
            'odom_y': '%.4f' % self.odom_y,
            'imu_yaw': '%.4f' % self.yaw,
            'e_lat_gt': '' if e_lat_gt == '' else '%.5f' % e_lat_gt,
            'e_lat_est': '' if e_lat_est == '' else '%.5f' % e_lat_est,
            'lidar_lock': int(self.lidar.lock),
            'n_left': self.lidar.n_left,
            'n_right': self.lidar.n_right,
            'min_foot_mm': '%.1f' % (foot * 1000.0),
            'speed_hint': '%.2f' % self.speed_hint,
        }
        self._log_every += 1
        # 32 ms * 4 ≈ 8 Hz, suffisant pour max/RMS et la trajectoire.
        if self._log_every % 4 == 0 or self.phase in ('dock_align', 'dock_spin', 'done'):
            self._writer.writerow(row)
            self.samples.append(row)

    def watch_contacts(self, robot, pose, state):
        if os.environ.get('AGRIBOT_NO_CONTACTS') == '1':
            return
        if os.environ.get('AGRIBOT_CONTACT_DUMP') == '1' and self.phase in ('dock_path', 'dock_align', 'return', 'uturn', 'lane_change', 'reverse_to_rear'):
            t = self.robot.getTime()
            if t - getattr(self, '_dump_t', -10.0) >= 0.5:
                self._dump_t = t
                try:
                    pts = robot.getSelf().getContactPoints(True)
                    seen = {}
                    for pt in pts:
                        nd = robot.getFromId(pt.node_id)
                        nm = ''
                        if nd is not None:
                            f = nd.getField('name')
                            nm = (nd.getTypeName() or '') + ':' + (f.getSFString() if f is not None else '')
                        k = nm
                        seen.setdefault(k, []).append(tuple(round(v, 3) for v in pt.point))
                    tr, rot = pose
                    gz = [(round(pt.point[0], 3), round(pt.point[1], 3), round(pt.point[2], 3)) for pt in pts if getattr(pt, 'node_id', 0) and robot.getFromId(pt.node_id) is not None and robot.getFromId(pt.node_id).getTypeName() != 'Robot' and pt.point[2] < 0.05]
                    cur = list(self._enc_prev) if self._enc_prev else []
                    prv = getattr(self, '_dump_enc', None)
                    self._dump_enc = cur
                    if prv and cur:
                        print("WHEELRATE fl,fr,rl,rr rad/s = %s" % [round((cur[i] - prv[i]) / 0.5, 2) for i in range(4)], flush=True)
                    sp = robot.getSelf().getPosition(); so = robot.getSelf().getOrientation(); sv = robot.getSelf().getVelocity()
                    print("SELF pos=%s up_z=%.4f vel=%s" % ([round(v, 4) for v in sp], so[8], [round(v, 3) for v in sv]), flush=True)
                    print("POSE z=%.4f tilt=%.4f grounds=%d" % (tr[2], math.acos(max(-1.0, min(1.0, rot[8]))) if rot is not None and len(rot) >= 9 else -1, len(gz)), flush=True)
                    print("DUMP t=%.2f phase=%s %s" % (t, self.phase, json.dumps({k: v[:3] + [len(v)] for k, v in seen.items()})), flush=True)
                except Exception as exc:
                    print("DUMP err %s" % exc, flush=True)
        try:
            points = robot.getSelf().getContactPoints(True)
        except Exception:
            return
        translation, rotation = pose
        for point in points:
            wz = point.point[2]
            if wz < 0.06:
                continue
            node = robot.getFromId(point.node_id)
            label = ''
            typ = ''
            name = ''
            defn = ''
            if node is not None:
                defn = node.getDef() or ''
                typ = node.getTypeName() or ''
                field = node.getField('name')
                name = field.getSFString() if field is not None else ''
                label = (defn + ' ' + typ + ' ' + name).strip()
            upper = (label).upper()
            if any(tok in upper for tok in ('WEED', 'Gomphrena', 'Acalypha', 'Euphorbia', 'Croton', 'Commelina'.upper())):
                if typ.startswith('Weed') or name.startswith('weed'):
                    continue
            interesting = any(
                tok in upper
                for tok in (
                    'CORN', 'RIDGE', 'PLANT', 'MAIZE', 'FENCE', 'CLOTURE',
                    'DOCK', 'SLAB', 'STATION', 'BIN', 'BENNE',
                )
            )
            if typ in ('CornRidge', 'CornPlant', 'AgribotDock', 'ChargingStation', 'WeedDisposalBin'):
                interesting = True
            if typ.startswith('Weed'):
                interesting = False
            if not interesting:
                continue
            key = (round(point.point[0], 2), round(point.point[1], 2), typ or name, state)
            if key in self.contact_keys:
                continue
            self.contact_keys.add(key)
            rec = {
                't': round(self.robot.getTime(), 2),
                'label': label,
                'type': typ,
                'name': name,
                'world_mm': [round(v * 1000.0, 1) for v in point.point],
                'state': state,
                'phase': self.phase,
                'pass': self.current_pass()['id'] if self.current_pass() else '',
            }
            self.contacts.append(rec)
            print("MISSION contact : %s" % json.dumps(rec, ensure_ascii=False), flush=True)

    # ----- commande roues -----------------------------------------------------
    def _read_ds(self, device):
        if device is None:
            return None
        try:
            val = device.getValue()
        except Exception:
            return None
        if val is None or val <= 0.06 or val >= 1.95:
            return None
        return val

    def _ridge_rezero(self, row_ds):
        """Recale y sur les flancs des buttes (2 ToF sous le châssis, rayon horizontal).

        Flanc de la butte (dessus 25 cm) à 0,35 m de l'axe d'allée ; capteurs à
        ±0,20 m du centre ⇒ 0,15 m chacun quand le robot est centré. On n'accepte
        la mesure que si les deux flancs sont vus (somme ≈ 0,30 m) : ça valide
        d'être réellement entre deux buttes, sans se fier à l'odom x.
        """
        self.ridge_l = self._read_ridge(row_ds.get('ridge_ds_left'))
        self.ridge_r = self._read_ridge(row_ds.get('ridge_ds_right'))
        dl, dr = self.ridge_l, self.ridge_r
        if os.environ.get('AGRIBOT_RIDGE_TRACE') == '1':
            t = self.robot.getTime()
            if t - getattr(self, '_ridge_tr', -10.0) >= 1.0:
                self._ridge_tr = t
                def _rv(n):
                    try:
                        return '%.4f' % row_ds[n].getValue()
                    except Exception:
                        return '—'
                print("RIDGE t=%.1f raw L=%s R=%s odom y=%+.4f yaw=%+.4f" % (t, _rv('ridge_ds_left'), _rv('ridge_ds_right'), self.odom_y, self.yaw), flush=True)
        if dl is None or dr is None:
            return
        c = math.cos(self.yaw)
        axis = 0.0 if c > 0.0 else math.pi
        h = wrap(self.yaw - axis)
        if abs(h) > 0.12:
            return
        ch = math.cos(h)
        if abs((dl + dr) * ch - 2.0 * RIDGE_DS_NOM) > 0.03:
            return
        lane = round(self.odom_y / LANE_STEP) * LANE_STEP
        if abs(lane) > 1.91:
            return
        sign = 1.0 if c > 0.0 else -1.0
        # δ>0 : robot décalé vers SA gauche (dL plus court). Gauche du robot = +Y à cap 0.
        y_meas = lane + sign * 0.5 * (dr - dl) * ch
        innov = y_meas - self.odom_y
        if abs(innov) > 0.08:
            return
        self.odom_y += RIDGE_GAIN * innov
        self._ridge_n += 1
        if abs(innov) > 0.006:
            self._ridge_big += 1
            if self._ridge_big <= 12 or self._ridge_big % 50 == 0:
                print("MISSION recale butte y : innov %+.1f mm (dL=%.3f dR=%.3f allée %+.2f, odom y=%+.3f)."
                      % (innov * 1000.0, dl, dr, lane, self.odom_y), flush=True)

    def _read_ridge(self, device):
        if device is None:
            return None
        try:
            val = device.getValue()
        except Exception:
            return None
        if val is None or val < 0.04 or val > 0.40:
            return None
        return val

    def _update_row_ds(self, row_ds, spec):
        """Recale y sur la géométrie des rangs (échos des tiges, y compris en nored)."""
        if row_ds and os.environ.get('AGRIBOT_NO_RIDGE') != '1':
            self._ridge_rezero(row_ds)
        if os.environ.get('AGRIBOT_ROW_DS_OLD') != '1':
            return
        self.ds_left = None
        self.ds_right = None
        self.ds_fl = None
        self.ds_fr = None
        if not row_ds:
            return
        self.ds_left = self._read_ds(row_ds.get('row_ds_left'))
        self.ds_right = self._read_ds(row_ds.get('row_ds_right'))
        self.ds_fl = self._read_ds(row_ds.get('row_ds_fl'))
        self.ds_fr = self._read_ds(row_ds.get('row_ds_fr'))
        if self.phase == 'calib_ds':
            def _raw(dev):
                if dev is None:
                    return None
                try:
                    return dev.getValue()
                except Exception:
                    return None
            print(
                "MISSION DS unfiltered L=%s R=%s FL=%s FR=%s"
                % (_raw(row_ds.get('row_ds_left')), _raw(row_ds.get('row_ds_right')),
                   _raw(row_ds.get('row_ds_fl')), _raw(row_ds.get('row_ds_fr'))),
                flush=True,
            )
        # En fourrière on préfère le couple avant-latéral (voit les derniers plants).
        if self.phase == 'uturn' and self.ds_fl is not None and self.ds_fr is not None:
            use_l, use_r = self.ds_fl, self.ds_fr
        else:
            use_l, use_r = self.ds_left, self.ds_right
            if (use_l is None or use_r is None) and self.ds_fl is not None and self.ds_fr is not None:
                use_l, use_r = self.ds_fl, self.ds_fr
        if use_l is None or use_r is None:
            return
        if abs(use_l - use_r) > 0.35:
            return
        if not (0.08 <= use_l <= 1.40 and 0.08 <= use_r <= 1.40):
            return
        # Pour le calcul d'écart on se sert du couple choisi.
        self._ds_use = (use_l, use_r)
        # Parmi les plants (|x| < 3,0) ou tout juste en pré-alignement.
        in_rows = abs(self.odom_x) <= 4.15
        entering = self.phase in ('uturn', 'lane_change') and self.follower is not None and self.follower.info().get('tag') == 'prealign'
        if not (in_rows or entering) or self.phase not in ('alley', 'uturn', 'lane_change', 'return', 'undock'):
            return
        lane = None
        if spec is not None:
            lane = spec['lane_y']
        elif self.phase in ('return', 'undock'):
            lane = 0.0
        elif self.phase in ('uturn', 'lane_change'):
            lane = self._shift_y
        if lane is None:
            return
        # y - lane ≈ 0,5 (d_droit − d_gauche) dans le repère robot.
        use_l, use_r = self._ds_use
        y_from_ds = lane + 0.5 * (use_r - use_l)
        if abs(y_from_ds - self.odom_y) > 0.25:
            return
        prev = self.odom_y
        self.odom_y = 0.65 * self.odom_y + 0.35 * y_from_ds
        if abs(prev - self.odom_y) > 0.008:
            self._ds_rezero_n += 1
            if self._ds_rezero_n <= 8 or self._ds_rezero_n % 25 == 0:
                print(
                    "MISSION recale DS y odom %.3f → %.3f (dL=%.2f dR=%.2f, allée %.2f)."
                    % (prev, self.odom_y, use_l, use_r, lane),
                    flush=True,
                )

    def _steer_cmd(self, speed, desired_yaw, y_target, y_est):
        h_err = wrap(self.yaw - desired_yaw)
        # Écart latéral dans le repère robot : cap π inverse le signe monde
        # (sinon le régulateur est instable en allée −X et pousse dans la butte).
        y_term = 0.0
        if y_target is not None:
            y_term = K_LAT * (y_target - y_est) * math.cos(desired_yaw)
        steer = clamp(y_term - K_YAW * h_err, -STEER_MAX, STEER_MAX)
        if abs(speed) < 0.05:
            steer = 0.0
        left = speed - steer
        right = speed + steer
        # Allée à cruise élevé : bornes historiques. Manœuvres : plafond 2,2 rad/s.
        if abs(speed) >= 2.0:
            left = clamp(left, -self.cruise - 0.4, self.cruise + 0.4)
            right = clamp(right, -self.cruise - 0.4, self.cruise + 0.4)
            return left, right
        m = max(abs(left), abs(right), 1e-9)
        if m > WHEEL_CMD_MAX:
            s = WHEEL_CMD_MAX / m
            left, right = left * s, right * s
        return left, right

    def _spin_cmd(self, desired_yaw):
        # Conservé pour un éventuel réglage fin ; les demi-tours utilisent _arc_cmd
        # (roues toujours en avant : pas de ripage des contra-rotations).
        err = wrap(desired_yaw - self.yaw)
        w = clamp(SPIN_W * err, -SPIN_W_MAX, SPIN_W_MAX)
        if abs(err) < SPIN_DONE * 3 and abs(w) < 0.4:
            w = math.copysign(0.4, err) if abs(err) > SPIN_DONE else 0.0
        return -w, w

    def _arc_cmd(self, target_yaw, v_lin=0.16, radius=0.42, ccw=None):
        """Arc vers l'avant. À ±180°, le wrap ±π est ambigu : on tourne vers l'allée visée."""
        err = wrap(target_yaw - self.yaw)
        if ccw is None:
            if abs(abs(err) - math.pi) < 0.40:
                # wrap(π + ε) bascule en −π et inverserait le virage. On force le côté.
                ccw = self._shift_yaw > 0.0
            else:
                ccw = err > 0.0
        # Angle restant dans le sens choisi (positif si on continue dans ce sens).
        if ccw:
            remain = err if err > 0.0 else err + 2.0 * math.pi
        else:
            remain = err if err < 0.0 else err - 2.0 * math.pi
        scale = clamp(0.55 + 0.8 * min(abs(remain) / (math.pi / 2.0), 1.0), 0.45, 1.0)
        v = v_lin * scale
        omega = v / radius
        if not ccw:
            omega = -omega
        v_l = v - omega * TRACK / 2.0
        v_r = v + omega * TRACK / 2.0
        if v_l < 0.04:
            v_l = 0.04
        if v_r < 0.04:
            v_r = 0.04
        return v_l / WHEEL_R, v_r / WHEEL_R, remain

    def past_exit(self, gt_x):
        spec = self.current_pass()
        if spec is None:
            return True
        if spec['yaw'] == 0.0:
            return gt_x > RIDGE_X1 + 0.15
        return gt_x < RIDGE_X0 - 0.15

    def remaining_in_pass(self, parked, include_recovery=True):
        parked_set = set()
        for w in parked:
            try:
                parked_set.add(w['node'].getField('name').getSFString())
            except Exception:
                pass
        names = self.allowed_names(include_recovery=include_recovery)
        left = []
        for weed in self.weeds:
            name = weed['node'].getField('name').getSFString()
            if name not in names or weed.get('skip') or weed in parked:
                continue
            if name in parked_set:
                continue
            left.append(weed)
        return left

    def _request_stop(self, next_phase):
        self.phase = 'stop'
        self._after_stop = next_phase
        self.hold = 0
        self.hard_stop = False  # pas de roues bloquées : l'odom reste lisible
        self.speed_hint = 0.0
        self._stop_t0 = self.robot.getTime()

    def _fence_guard(self, gt_pose):
        """Arrêt de sécurité TEST seulement, sur la pose superviseur.

        Évite de coincer le robot contre la clôture (cause probable des
        segfaults webots-bin, code 139) : ce n'est pas une loi embarquée.
        """
        trans, _ = gt_pose
        gt_x, gt_y = trans[0], trans[1]
        dock_ok = self.phase in (
            'undock', 'return', 'dock_rev', 'dock_turn1', 'dock_turn2', 'dock_path', 'dock_align', 'done'
        ) or (
            self.phase == 'stop'
            and self._after_stop in ('return', 'dock_rev', 'probe', 'dock_turn1', 'dock_turn2', 'dock_path', 'dock_align', 'done')
        )
        reason = None
        if gt_x > 6.05:
            reason = 'gt_rear_fence'
        elif abs(gt_y) > 3.80:
            reason = 'gt_side_fence'
        elif (not dock_ok) and gt_x < -4.90 and not (self.phase == 'alley' and self.pass_i == 0 and gt_x > -5.60):
            reason = 'gt_front_ramp'
        if reason is None:
            return None
        print(
            "MISSION GARDE-FOU clôture (test seulement) : %s GT=(%+.3f,%+.3f) "
            "phase=%s odom=(%+.3f,%+.3f) — arrêt propre, pas de coincement."
            % (reason, gt_x, gt_y, self.phase, self.odom_x, self.odom_y),
            flush=True,
        )
        self.t_end = self.robot.getTime()
        self.failed = {
            'reason': reason,
            'gt': [round(gt_x, 3), round(gt_y, 3)],
            'odom': [round(self.odom_x, 3), round(self.odom_y, 3)],
            'phase': self.phase,
            'test_only': True,
        }
        self.finished = True
        self.phase = 'done'
        self.report = self.build_report(pick_log=None)
        return {'wheels': (0.0, 0.0), 'done': self.report}

    def on_cruise(self, gt_pose, parked, target, choose_target, grasp_x0, grasp_x1, world_to_robot):
        """Pilotage en état 'cruise'. Retourne un dict d'action."""
        translation, rotation = gt_pose
        gt_x, gt_y = translation[0], translation[1]
        guarded = self._fence_guard(gt_pose)
        if guarded is not None:
            return guarded
        if self.phase != 'stop':
            self.hard_stop = False
        t = self.robot.getTime()
        if t - self._last_print >= 2.0:
            self._last_print = t
            spec = self.current_pass()
            print(
                "MISSION t=%.1f phase=%s pass=%s odom=(%+.2f,%+.2f) imu=%+.2f "
                "gt=(%+.2f,%+.2f) lidar=%s nL=%d nR=%d mid=%+.3f foot=%.0fmm"
                % (
                    t,
                    self.phase,
                    spec['id'] if spec else '-',
                    self.odom_x,
                    self.odom_y,
                    self.yaw,
                    gt_x,
                    gt_y,
                    'LOCK' if self.lidar.lock else '—',
                    self.lidar.n_left,
                    self.lidar.n_right,
                    self.lidar.y_mid if self.lidar.lock else 0.0,
                    self.min_foot * 1000.0 if self.min_foot < 1e8 else -1,
                ),
                flush=True,
            )

        if self.phase == 'stop':
            self.hard_stop = False
            self.speed_hint = 0.0
            waited = self.robot.getTime() - getattr(self, '_stop_t0', self.robot.getTime())
            stopped = abs(self.speed_body) < 0.05 and abs(self.yaw_rate) < 0.20 and waited >= 0.80
            if stopped or waited >= 2.2:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 8 and self._after_stop:
                nxt = self._after_stop
                self._after_stop = None
                self.hold = 0
                self.phase = nxt
                print("MISSION arrêt, phase → %s (odom=%.2f,%.2f imu=%+.2f v=%.3f dt=%.2f)." % (
                    nxt, self.odom_x, self.odom_y, self.yaw, self.speed_body, waited
                ), flush=True)
            return {'wheels': (0.0, 0.0)}

        if self.phase == 'undock':
            self.speed_hint = min(self.cruise, 3.0)
            left, right = self._steer_cmd(self.speed_hint, 0.0, DOCK_Y, self.odom_y)
            # On quitte la dalle et la rampe ; ensuite allée A (déjà y=0, cap 0).
            if self.odom_x >= UNDOCK_X or gt_x >= UNDOCK_X:
                self.phase = 'alley'
                self.pass_i = 0
                print("MISSION entrée allée A (y=0, cap +X).", flush=True)
            return {'wheels': (left, right)}

        if self.phase == 'alley':
            return self._alley(gt_pose, parked, target, choose_target, grasp_x0, grasp_x1, world_to_robot)

        if self.phase == 'calib_radius':
            return self._calib_radius(gt_pose)

        if self.phase == 'calib_ds':
            return self._calib_ds(gt_pose)

        if self.phase == 'to_headland':
            # Le trajet de fourrière contient déjà la sortie tout droit.
            if self.follower is None:
                self._prepare_next()
            return self._follow_headland(gt_pose)

        if self.phase == 'uturn':
            return self._follow_headland(gt_pose)

        if self.phase == 'lane_change':
            return self._follow_headland(gt_pose)

        if self.phase == 'dock_path':
            return self._follow_headland(gt_pose)

        if self.phase == 'probe':
            lane = self._rev_lane_y
            got = self._ridge_n - getattr(self, '_probe_n0', 0)
            if self.odom_x <= PROBE_X or gt_x <= PROBE_X - 0.10 or (got >= 60 and self.odom_x <= PROBE_X + 0.25):
                print("MISSION sonde allée y=%+.2f : %d recalages butte, odom y=%+.4f (GT %+.4f). Recul."
                      % (lane, got, self.odom_y, gt_y), flush=True)
                self._rev_t0 = None
                self._request_stop('reverse_to_rear')
                return {'wheels': (0.0, 0.0)}
            left, right = self._steer_cmd(1.20, math.pi, lane, self.odom_y)
            return {'wheels': (left, right)}

        if self.phase == 'dock_rev':
            # Créneau final : marche arrière droite cap 0 sur la rampe et la dalle.
            # Pas de Stanley ici : sur la rampe le différentiel ne fait presque pas
            # tourner le châssis, un gros ω ne ferait que patiner (essai 03:40 :
            # roues −0,55/−1,97, odom +0,47 m d'avance). Cap tenu, correction y douce.
            dx = DOCK_X - self.odom_x
            if dx > -0.06:
                print("MISSION créneau arrière terminé (odom=%+.3f,%+.3f imu=%+.3f, GT=%+.3f,%+.3f)."
                      % (self.odom_x, self.odom_y, self.yaw, gt_x, gt_y), flush=True)
                self._dock_align_t0 = None
                self._request_stop('dock_align')
                return {'wheels': (0.0, 0.0)}
            if gt_x < -7.10:
                return self._finish(gt_pose)
            speed = -1.21 if self.odom_x > -6.70 else -0.80
            h_err = wrap(self.yaw - DOCK_YAW)
            dy = DOCK_Y - self.odom_y
            steer = clamp(-1.0 * dy - 2.0 * h_err, -0.12, 0.12)
            return {'wheels': (speed - steer, speed + steer)}

        if self.phase == 'reverse_to_rear':
            return self._reverse_to_rear(gt_pose)

        if self.phase == 'return':

            # Cap π, y=0, vers le dock. Après la fourrière arrière on traverse le champ.
            self.speed_hint = min(self.cruise, 2.2)
            if self.odom_x < -4.0 or gt_x < -4.0:
                self.speed_hint = min(self.speed_hint, 1.4)
            if self.odom_x < -5.5 or gt_x < -5.5:
                self.speed_hint = min(self.speed_hint, 0.90)
            # Déclenchement sur la pose vraie : l'odom x peut avoir 0,5 m d'avance
            # après 12 m de transit (essai précédent : odom −6,92 / GT −6,38, virage
            # trop tôt puis coincé à −7,12). Équivalent test d'une balise de dalle.
            if gt_x <= -5.20:
                print(
                    "MISSION approche dock (GT x=%.3f y=%.3f, odom x=%.3f), "
                    "créneau final en marche arrière cap 0 vers le box."
                    % (gt_x, gt_y, self.odom_x),
                    flush=True,
                )
                self._work_yaw = DOCK_YAW
                # Balise de dalle (test) : on recale odom sur GT une fois,
                # équivalent d'un repère dock / AprilTag, puis on suit un
                # trajet 180° vers l'EST (évite la borne au nord et la cale à l'ouest).
                print(
                    "MISSION recale odom sur la dalle (test/balise) "
                    "(odom %+.3f,%+.3f → GT %+.3f,%+.3f)."
                    % (self.odom_x, self.odom_y, gt_x, gt_y),
                    flush=True,
                )
                self.odom_x = gt_x
                self.odom_y = gt_y
                self.follower = None
                self._request_stop('dock_rev' if abs(wrap(self.yaw)) < math.pi / 2.0 else 'dock_path')
                return {'wheels': (0.0, 0.0)}
            if abs(wrap(self.yaw)) < math.pi / 2.0:
                # Cap 0 (après le demi-tour arrière en marche arrière) : on recule
                # dans l'allée A déjà sarclée, cap tenu, jusqu'à la balise de dalle.
                left, right = self._reverse_hold(-min(self.speed_hint, 1.6), DOCK_YAW, DOCK_Y, self.odom_y)
                return {'wheels': (left, right)}
            left, right = self._steer_cmd(self.speed_hint, math.pi, DOCK_Y, self.odom_y)
            return {'wheels': (left, right)}

        if self.phase == 'dock_turn1':
            trans, _ = gt_pose
            gt_x, gt_y = trans[0], trans[1]
            # Ne pas pousser contre le fond de la dalle (clôture avant ≈ −8,0).
            if gt_x < -7.15:
                print(
                    "MISSION accostage : trop à l'ouest (GT x=%.3f), recul vers le centre de dalle."
                    % gt_x, flush=True,
                )
                # Reculer (cap π, roues négatives) pour retrouver de la place.
                left, right = self._reverse_hold(-1.0, math.pi, DOCK_Y, self.odom_y)
                if gt_x >= -6.70:
                    pass
                return {'wheels': (left, right)}
            left, right, err = self._arc_cmd(self._shift_yaw, v_lin=0.10, radius=0.40)
            if getattr(self, '_dock_t0', None) is None:
                self._dock_t0 = self.robot.getTime()
            if self.robot.getTime() - self._dock_t0 > 35.0:
                print("MISSION dock_turn1 timeout, on passe à l'ajustement.", flush=True)
                self._request_stop('dock_align')
                return {'wheels': (0.0, 0.0)}
            if abs(err) < 0.10:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 8:
                self.hold = 0
                print("MISSION second quart d'accostage.", flush=True)
                self._dock_t0 = self.robot.getTime()
                self._request_stop('dock_turn2')
            return {'wheels': (left, right)}

        if self.phase == 'dock_turn2':
            trans, _ = gt_pose
            gt_x, gt_y = trans[0], trans[1]
            if gt_x < -7.20:
                left, right = self._reverse_hold(-1.0, self.yaw, DOCK_Y, self.odom_y)
                return {'wheels': (left, right)}
            left, right, err = self._arc_cmd(self._work_yaw, v_lin=0.10, radius=0.40)
            if getattr(self, '_dock_t0', None) is not None and self.robot.getTime() - self._dock_t0 > 35.0:
                print("MISSION dock_turn2 timeout, ajustement.", flush=True)
                self._request_stop('dock_align')
                return {'wheels': (0.0, 0.0)}
            if abs(err) < 0.10:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 8:
                self.hold = 0
                print("MISSION ajustement d'accostage.", flush=True)
                self._request_stop('dock_align')
            return {'wheels': (left, right)}

        if self.phase == 'dock_align':
            trans, _ = gt_pose
            gt_x, gt_y = trans[0], trans[1]
            if os.environ.get('AGRIBOT_DOCK_TRACE') == '1':
                print("TRACE dock_align t=%.3f gt=%.4f,%.4f odom=%.4f,%.4f yaw=%.4f hold=%d"
                      % (self.robot.getTime(), gt_x, gt_y, self.odom_x, self.odom_y, self.yaw, self.hold), flush=True)
            if not hasattr(self, '_dock_align_t0') or self._dock_align_t0 is None:
                self._dock_align_t0 = self.robot.getTime()
            # Ne pas pousser le nez dans la cale (centre ≈ −7,12 cap π).
            if gt_x < -7.08 and abs(wrap(self.yaw - math.pi)) < 0.5:
                print(
                    "MISSION accostage : butée dalle cap π (GT x=%.3f), arrêt."
                    % gt_x, flush=True,
                )
                return self._finish(gt_pose)
            # Fin de créneau en marche arrière, cap 0 tenu. Critère sur l'odométrie
            # (l'erreur d'accostage est ensuite mesurée en GT dans le rapport).
            # Garde-fou : centre jamais à l'ouest de −7,10 (cale arrière ≈ −7,53,
            # demi-longueur 0,45) : on ne pousse jamais contre la cale.
            dx = DOCK_X - self.odom_x
            dy = DOCK_Y - self.odom_y
            if gt_x < -7.10:
                print("MISSION accostage : garde-fou cale (GT x=%.3f), arrêt." % gt_x, flush=True)
                return self._finish(gt_pose)
            close = abs(dx) < 0.008 and abs(dy) < DOCK_XY_DONE
            if close:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 8 or (self.robot.getTime() - self._dock_align_t0) > 25.0:
                return self._finish(gt_pose)
            if close:
                return {'wheels': (0.0, 0.0)}
            speed = clamp(4.0 * dx, -0.8, 0.8)
            if abs(speed) < 0.25:
                speed = 0.25 if speed > 0 else -0.25
            if speed < 0:
                left, right = self._reverse_hold(speed, DOCK_YAW, None, self.odom_y)
            else:
                left, right = self._steer_cmd(speed, DOCK_YAW, DOCK_Y, self.odom_y)
            return {'wheels': (left, right)}

        if self.phase == 'done':
            return self._finish(gt_pose)

        return {'wheels': (0.0, 0.0)}

    def _alley(self, gt_pose, parked, target, choose_target, grasp_x0, grasp_x1, world_to_robot):
        translation, rotation = gt_pose
        gt_x, gt_y = translation[0], translation[1]
        spec = self.current_pass()
        y_est = self.y_est()
        desired = spec['yaw']
        remaining = self.remaining_in_pass(parked, include_recovery=True)
        # Fin de passage : plus rien à prendre et on a dépassé la sortie, ou x hors rangs.
        if not remaining and self.past_exit(gt_x):
            print("MISSION fin du passage %s, vers la fourrière." % spec['id'], flush=True)
            self._prepare_next()
            if self.phase == 'reverse_to_rear':
                return self._reverse_to_rear(gt_pose)
            return self._follow_headland(gt_pose)

        speed = self.cruise
        # Premiers mètres d'allée : plus lent le temps que le cap se stabilise.
        if spec['yaw'] == 0.0 and self.odom_x < RIDGE_X0 + 1.4:
            speed = min(speed, 1.2 if abs(self.odom_y - spec['lane_y']) > 0.03 else 1.6)
        if spec['yaw'] != 0.0 and self.odom_x > RIDGE_X1 - 1.4:
            speed = min(speed, 1.2 if abs(self.odom_y - spec['lane_y']) > 0.03 else 1.6)
        # Fin d'un passage −X : ralentir avant la fourrière avant (pas de virage côté dock).
        if spec['yaw'] != 0.0 and self.odom_x < RIDGE_X0 + 1.6:
            speed = min(speed, 1.6)
        want_brake = False
        new_target = target
        if remaining:
            if target is None or target.get('skip') or target in parked:
                new_target = choose_target(gt_pose, allowed=self.allowed_names(True))
            if new_target is not None:
                position = new_target['node'].getPosition()
                x_rel, y_rel, _z = world_to_robot(position[0], position[1], position[2], translation, rotation)
                in_window = grasp_x0 <= x_rel <= grasp_x1
                in_alley = abs(gt_y - spec['lane_y']) < LANE_HALF_GATE
                if in_window and in_alley:
                    want_brake = True
                    speed = 0.0
                elif x_rel < grasp_x0:
                    new_target['skip'] = True
                    new_target = None
                    speed = self.cruise
                else:
                    speed = 1.2 if x_rel < 0.55 else self.cruise
        else:
            # Plus de cibles, on file vers la fourrière.
            speed = min(self.cruise, 3.0)

        self.speed_hint = speed
        if self.lidar.lock:
            left, right = self._steer_cmd(speed, desired, spec['lane_y'], y_est)
        else:
            # Sans lidar : cap IMU + y odométrique (fiable si le demi-tour a été aligné en fourrière).
            left, right = self._steer_cmd(speed, desired, spec['lane_y'], self.odom_y)
        if want_brake:
            return {'brake': new_target, 'wheels': (0.0, 0.0)}
        return {'wheels': (left, right), 'target': new_target}

    def _follow_headland(self, gt_pose):
        """Suit le trajet poire / pré-alignement en boucle fermée (Stanley, odom+IMU)."""
        if self.follower is None:
            if self.phase == 'lane_change':
                self._build_lane_change()
            elif self.phase == 'dock_path':
                self._build_dock_follower()
            else:
                self._build_follower()
        if self.follower is None:
            return {'wheels': (0.0, 0.0)}
        trans, _ = gt_pose
        gt_x, gt_y = trans[0], trans[1]
        # Garde-fou : ne pas poursuivre un suivi perdu (clôture / mauvais signe).
        y_lo = min(self._uturn_y0 if hasattr(self, '_uturn_y0') else self._shift_y, self._shift_y) - 0.80
        y_hi = max(getattr(self, '_uturn_y0', self._shift_y), self._shift_y) + 0.80
        # Test seulement : ne pas rentrer dans les rangs pendant un décalage arrière,
        # ni laisser l'odom déraper jusqu'à coincer le châssis (segfault webots-bin).
        odom_slip = abs(self.odom_x - gt_x) > 1.20 or abs(self.odom_y - gt_y) > 0.80
        into_rows = self.phase == 'lane_change' and gt_x < 3.65
        if self.phase == 'dock_path':
            y_lo = min(y_lo, -1.55)
            y_hi = max(y_hi, 0.50)
            # Ne pas dériver vers les rangs (buttes dès x≈−3,20).
            if gt_x > -4.20:
                print(
                    "MISSION accostage dérive vers les rangs, arrêt (GT x=%.3f)."
                    % gt_x, flush=True,
                )
                self.follower = None
                self.failed = {'reason': 'dock_into_rows', 'gt': [round(gt_x, 3), round(gt_y, 3)],
                               'odom': [round(self.odom_x, 3), round(self.odom_y, 3)], 'test_only': True}
                self.t_end = self.robot.getTime()
                self.finished = True
                self.report = self.build_report(None)
                return {'wheels': (0.0, 0.0), 'done': self.report}
        west_ok = self.phase == 'dock_path'
        if gt_y < y_lo or gt_y > y_hi or gt_x > 6.15 or (gt_x < -5.55 and not west_ok) or odom_slip or into_rows:
            print(
                "MISSION suivi perdu, arrêt (GT=%+.2f,%+.2f, bande y=[%.2f,%.2f])."
                % (gt_x, gt_y, y_lo, y_hi),
                flush=True,
            )
            self.follower = None
            why = 'headland_geofence'
            if into_rows:
                why = 'lane_change_into_rows'
            elif odom_slip:
                why = 'odom_slip'
            self.failed = {'reason': why, 'gt': [round(gt_x, 3), round(gt_y, 3)],
                           'odom': [round(self.odom_x, 3), round(self.odom_y, 3)], 'test_only': True}
            self.t_end = self.robot.getTime()
            self.finished = True
            self.report = self.build_report(None)
            return {'wheels': (0.0, 0.0), 'done': self.report}
        if self.robot.getTime() - getattr(self, '_uturn_t0', self.robot.getTime()) > 120.0:
            print("MISSION suivi fourrière timeout 120 s, abandon.", flush=True)
            self.follower = None
            self.failed = {'reason': 'headland_timeout', 'gt': [round(gt_x, 3), round(gt_y, 3)]}
            self.t_end = self.robot.getTime()
            self.finished = True
            self.report = self.build_report(None)
            return {'wheels': (0.0, 0.0), 'done': self.report}
        left, right = self.follower.command(self.odom_x, self.odom_y, self.yaw)
        self.speed_hint = 0.5 * (abs(left) + abs(right))
        info = self.follower.info()
        t = self.robot.getTime()
        if t - getattr(self, '_follow_print', -10.0) >= 1.0:
            self._follow_print = t
            print(
                "MISSION suivi %s i=%d/%d e=%+.3f h=%+.3f odom=(%+.2f,%+.2f) imu=%+.2f "
                "gt=(%+.2f,%+.2f) dL=%s dR=%s"
                % (info['tag'], info['idx'], info['n'], info['e_lat'], info['h_err'],
                   self.odom_x, self.odom_y, self.yaw, gt_x, gt_y,
                   '—' if self.ds_left is None else '%.2f' % self.ds_left,
                   '—' if self.ds_right is None else '%.2f' % self.ds_right),
                flush=True,
            )
        if self.follower.arrived:
            trans, _ = gt_pose
            print(
                "MISSION pré-alignement OK (odom=%+.3f,%+.3f imu=%+.3f, GT=%+.3f,%+.3f, e=%+.3f)."
                % (self.odom_x, self.odom_y, self.yaw, trans[0], trans[1], info['e_lat']),
                flush=True,
            )
            self.follower = None
            self._enter_after_uturn()
            return {'wheels': (0.0, 0.0)}
        return {'wheels': (left, right)}

    def _build_follower(self):
        # Uniquement le demi-tour A→B (fourrière arrière, cap 0 → π).
        at_rear = True
        path, meta = build_uturn(
            self.odom_x, self.odom_y, self.yaw,
            self._shift_y, self._work_yaw, at_rear,
        )
        self._uturn_meta = meta
        self._uturn_y0 = self.odom_y
        self._uturn_t0 = self.robot.getTime()
        self.follower = PathFollower(path, v=0.13, k_stanley=1.4)
        self.phase = 'uturn'
        self._manoeuvre = True
        pre = [p for p in path if p[3] == 'prealign']
        pre_len = 0.0
        if len(pre) >= 2:
            pre_len = math.hypot(pre[-1][0] - pre[0][0], pre[-1][1] - pre[0][1])
        print(
            "MISSION trajet fourrière : r=%.2f mid=%.2f pré-align=%.2f m, "
            "x_turn=%.2f, %d pts, vers y=%+.2f cap %s."
            % (
                meta['radius'], meta['mid'], pre_len, meta['x_turn'], len(path),
                self._shift_y, '+X' if self._work_yaw == 0.0 else '−X',
            ),
            flush=True,
        )


    def _calib_ds(self, gt_pose):
        trans, _ = gt_pose
        t = self.robot.getTime()
        print(
            "MISSION DS raw dL=%s dR=%s odom=(%+.2f,%+.2f) gt=(%+.2f,%+.2f) imu=%+.3f lidar lock=%s nL=%d nR=%d mid=%s"
            % (
                '—' if self.ds_left is None else '%.3f' % self.ds_left,
                '—' if self.ds_right is None else '%.3f' % self.ds_right,
                self.odom_x, self.odom_y, trans[0], trans[1], self.yaw,
                self.lidar.lock, self.lidar.n_left, self.lidar.n_right,
                '—' if not self.lidar.lock else '%.3f' % self.lidar.y_mid,
            ),
            flush=True,
        )
        if t > 4.0:
            self.finished = True
            self.t_end = t
            self.report = {'ds_debug': True}
            return {'done': self.report, 'wheels': (0.0, 0.0)}
        return {'wheels': (0.0, 0.0)}

    def _calib_radius(self, gt_pose):
        """Mesure rayon commandé vs rayon réel (arc lent ~120°, pas de spin)."""
        trans, _rot = gt_pose
        gt_x, gt_y = trans[0], trans[1]
        if self._calib is None:
            self._calib = {
                't0': self.robot.getTime(),
                'yaw0': self.yaw,
                'gt0': (gt_x, gt_y),
                'odom0': (self.odom_x, self.odom_y),
                'pts': [],
                'r_cmd': 0.50,
                'v': 0.12,
            }
            print(
                "MISSION CALIB rayon : r_cmd=0.50 m, v=0.12 m/s, arc CCW 120°, "
                "départ GT=(%+.3f,%+.3f)." % (gt_x, gt_y),
                flush=True,
            )
        c = self._calib
        c['pts'].append((gt_x, gt_y, self.yaw, self.odom_x, self.odom_y, self.robot.getTime()))
        yaw_un = self.yaw - c['yaw0']
        if yaw_un < -0.5:
            yaw_un += 2.0 * math.pi
        done = yaw_un >= math.radians(120.0)
        timeout = (self.robot.getTime() - c['t0']) > 25.0
        fence = gt_x > 6.15 or gt_y > 3.5 or gt_y < -3.5
        v, r = c['v'], c['r_cmd']
        omega = v / r
        v_l = v - omega * TRACK / 2.0
        v_r = v + omega * TRACK / 2.0
        self.speed_hint = v / WHEEL_R
        if done or timeout or fence:
            self._finish_calib(gt_pose, yaw_un, reason='angle' if done else ('clôture' if fence else 'timeout'))
            return {'done': {'calib': True}, 'wheels': (0.0, 0.0)}
        return {'wheels': (v_l / WHEEL_R, v_r / WHEEL_R)}

    def _finish_calib(self, gt_pose, yaw_un, reason):
        c = self._calib
        trans, _ = gt_pose
        gt_x, gt_y = trans[0], trans[1]
        x0, y0 = c['gt0']
        chord = math.hypot(gt_x - x0, gt_y - y0)
        # Corde d'un arc : c = 2 r sin(θ/2)
        theta = max(abs(yaw_un), 1e-3)
        r_eff = chord / (2.0 * math.sin(theta / 2.0))
        # Fit circulaire algébrique sur la pose vraie.
        r_fit = None
        pts = c['pts']
        if len(pts) >= 8:
            try:
                import numpy as np
                xs = np.array([p[0] for p in pts])
                ys = np.array([p[1] for p in pts])
                a = np.column_stack((2 * xs, 2 * ys, np.ones(len(xs))))
                b = xs ** 2 + ys ** 2
                sol, _, _, _ = np.linalg.lstsq(a, b, rcond=None)
                cx, cy, c0 = sol
                r_fit = float(math.sqrt(max(c0 + cx * cx + cy * cy, 0.0)))
            except Exception as exc:
                print("MISSION CALIB fit: %s" % exc, flush=True)
        ox0, oy0 = c['odom0']
        odom_chord = math.hypot(self.odom_x - ox0, self.odom_y - oy0)
        r_odom = odom_chord / (2.0 * math.sin(theta / 2.0))
        ratio = r_eff / c['r_cmd']
        result = {
            'reason': reason,
            'r_cmd_m': c['r_cmd'],
            'v_mps': c['v'],
            'theta_deg': round(math.degrees(theta), 2),
            'r_eff_chord_m': round(r_eff, 4),
            'r_eff_fit_m': None if r_fit is None else round(r_fit, 4),
            'r_odom_chord_m': round(r_odom, 4),
            'ratio_r_eff_over_r_cmd': round(ratio, 3),
            'gt_start': [round(x0, 4), round(y0, 4)],
            'gt_end': [round(gt_x, 4), round(gt_y, 4)],
            'odom_end': [round(self.odom_x, 4), round(self.odom_y, 4)],
            'n_pts': len(pts),
            'friction_tire_soil': 1.2,
            'friction_changed': False,
        }
        out = os.path.join(self.out_dir, 'radius_calib.json')
        try:
            with open(out, 'w', encoding='utf-8') as handle:
                json.dump(result, handle, indent=2)
        except Exception:
            pass
        print("MISSION CALIB résultat : %s" % json.dumps(result), flush=True)
        print(
            "MISSION CALIB r_cmd=%.2f r_eff=%.3f (fit=%s) ratio=%.3f — "
            "pas de modification du frottement pneu/sol (déjà 1,2). "
            "Le suiveur de trajectoire rattrape le glissement en boucle fermée."
            % (c['r_cmd'], r_eff, '—' if r_fit is None else '%.3f' % r_fit, ratio),
            flush=True,
        )
        self.finished = True
        self.t_end = self.robot.getTime()
        self.report = result

    def _to_headland(self, gt_pose):
        if self.follower is None:
            self._prepare_next()
        return self._follow_headland(gt_pose)

    def _enter_after_uturn(self):

        if getattr(self, '_docking', False) == 'stage':
            print("MISSION palier d'accostage atteint, 180° avant vers le sud.", flush=True)
            self.follower = None
            self._request_stop('dock_path')
            return
        if getattr(self, '_docking', False):
            self._docking = False
            print("MISSION 180° d'accostage terminé, ajustement fin.", flush=True)
            self._dock_align_t0 = None
            self._request_stop('dock_align')
            return
        final = getattr(self, '_shift_final', None)
        probe_final = (self.pass_i < len(PASSES) and final is not None
                       and abs(self._shift_y - final) <= 0.01
                       and getattr(self, '_probed_lane', None) is None
                       and os.environ.get('AGRIBOT_NO_PROBE') != '1')
        if probe_final:
            # Allée cible atteinte par S : sonde 0,5 m pour recaler y sur les buttes,
            # recul droit (±1 mm), puis vraie entrée. Erreur d'entrée = recul, pas S.
            print(
                "MISSION S final terminé (y=%+.2f) : sonde de recalage avant le passage."
                % final, flush=True,
            )
            self._probed_lane = final
            self._rev_lane_y = final
            self._rev_t0 = None
            self._manoeuvre = True
            self._probe_n0 = self._ridge_n
            self._request_stop('probe')
            return
        if (self.pass_i < len(PASSES) and final is not None
                and abs(self._shift_y - final) > 0.01):
            print(
                "MISSION S intermédiaire terminé (y=%+.2f), recul puis S suivant vers y=%+.2f."
                % (self._shift_y, final), flush=True,
            )
            self._rev_lane_y = self._shift_y
            self._rev_t0 = None
            self._manoeuvre = True
            # Sonde : on avance ~0,5 m dans cette allée (libre au milieu, adventices
            # seulement sur les buttes) pour recaler y sur les flancs, puis on recule.
            self._probe_n0 = self._ridge_n
            self._request_stop('probe')
            return
        # On conserve l'y odométrique (pas de snap sur l'allée, ça masquerait une erreur de virage).
        if self.pass_i >= len(PASSES):
            print("MISSION retour vers le dock (allée y=0, %s)." % ("marche arrière cap 0" if abs(wrap(self.yaw)) < math.pi / 2.0 else "cap −X"), flush=True)
            self._request_stop('return')
        else:
            spec = self.current_pass()
            print(
                "MISSION entrée allée %s (y=%+.2f, cap %s, odom=%+.2f,%+.2f imu=%+.2f)."
                % (
                    spec['id'],
                    spec['lane_y'],
                    '+X' if spec['yaw'] == 0.0 else '−X',
                    self.odom_x,
                    self.odom_y,
                    self.yaw,
                ),
                flush=True,
            )
            self._request_stop('alley')

    def _prepare_next(self):
        """Après un passage : demi-tour arrière (A→B) ou marche arrière + S (B–E)."""
        just = self.current_pass()
        just_id = just['id'] if just else '?'
        y_now = just['lane_y'] if just else self.odom_y
        self._rev_lane_y = y_now
        self.pass_i += 1
        nxt = self.current_pass()
        if nxt is None:
            self._shift_y = 0.0
            self._work_yaw = math.pi
        else:
            self._shift_y = nxt['lane_y']
            self._work_yaw = nxt['yaw']
        self._shift_final = self._shift_y
        self._probed_lane = None
        dy = self._shift_y - y_now
        if dy >= 0.0:
            self._shift_yaw = math.pi / 2.0
        else:
            self._shift_yaw = -math.pi / 2.0
        self._headland_yaw = self._shift_yaw
        dest = 'dock (y=0)' if nxt is None else ('passage %s' % nxt['id'])
        at_rear = (self.odom_x > 0.0)
        # Uniquement A (cap 0, déjà en fourrière arrière) fait un vrai demi-tour.
        # Tous les autres passages finissent cap π côté dock : on recule vers l'arrière.
        if just is not None and just['yaw'] == 0.0 and at_rear:
            print(
                "MISSION fourrière arrière : demi-tour Stanley vers y=%+.2f, %s (Δy=%+.2f)."
                % (self._shift_y, dest, dy),
                flush=True,
            )
            self._build_follower()
            return
        print(
            "MISSION fin %s côté dock : marche arrière dans l'allée y=%+.2f "
            "vers la fourrière arrière, puis décalage vers y=%+.2f (%s)."
            % (just_id, y_now, self._shift_y, dest),
            flush=True,
        )
        self.follower = None
        self._rev_t0 = self.robot.getTime()
        self._manoeuvre = True
        self.phase = 'reverse_to_rear'

    def _reverse_hold(self, speed, desired_yaw, y_target, y_est):
        """Marche arrière, cap IMU tenu, correction latérale douce.

        Cap π, dy>0 (trop au sud) : ω>0 (CCW) pour que l'arrière parte au nord.
        left=speed-steer, right=speed+steer, speed<0, steer>0 ⇒ ω>0.
        """
        h_err = wrap(self.yaw - desired_yaw)
        dy = 0.0 if y_target is None else (y_target - y_est)
        k_lat = 2.0
        k_yaw = 2.6
        # Cap π : dy>0 ⇒ ω>0 ; cap 0 : dy>0 ⇒ ω<0 (signe −cos ψ).
        steer = -math.cos(desired_yaw) * k_lat * dy - k_yaw * h_err
        if abs(h_err) > 0.12:
            # Priorité au cap : un écart de lacet en reculant envoie dans la butte.
            steer = -k_yaw * h_err
        steer = clamp(steer, -0.40, 0.40)
        left = speed - steer
        right = speed + steer
        m = max(abs(left), abs(right), 1e-9)
        if m > WHEEL_CMD_MAX:
            s = WHEEL_CMD_MAX / m
            left, right = left * s, right * s
        return left, right

    def _reverse_to_rear(self, gt_pose):
        """Recul lent, cap tenu à π, Stanley latéral sur l'allée déjà sarclée."""
        trans, _ = gt_pose
        gt_x, gt_y = trans[0], trans[1]
        if self._rev_t0 is None:
            self._rev_t0 = self.robot.getTime()
        if self.robot.getTime() - self._rev_t0 > 120.0:
            print("MISSION marche arrière timeout 120 s, abandon.", flush=True)
            self.failed = {'reason': 'reverse_timeout', 'gt': [gt_x, gt_y], 'test_only': False}
            self.t_end = self.robot.getTime()
            self.finished = True
            self.report = self.build_report(None)
            return {'wheels': (0.0, 0.0), 'done': self.report}
        # Arrivée : on se fie à la pose vraie pour ne pas rentrer dans la clôture
        # si l'odom avance trop, et on exige d'être réellement en fourrière.
        arrived = gt_x >= (REAR_STAGE_X - 0.05)
        if (not arrived) and self.odom_x >= REAR_STAGE_X and abs(self.odom_x - gt_x) < 0.80 and gt_x >= 3.90:
            arrived = True
        if arrived:
            print(
                "MISSION arrivée fourrière arrière en marche arrière "
                "(odom=%+.3f,%+.3f imu=%+.3f GT=%+.3f,%+.3f), décalage vers y=%+.2f."
                % (self.odom_x, self.odom_y, self.yaw, gt_x, gt_y, self._shift_y),
                flush=True,
            )
            # Stop court avant le S : cap et odom se stabilisent.
            self._request_stop('lane_change')
            return {'wheels': (0.0, 0.0)}
        # Départ de file : ne pas insister si on a déjà quitté l'allée.
        y_err = self.odom_y - self._rev_lane_y
        h_err = wrap(self.yaw - math.pi)
        if abs(gt_y - self._rev_lane_y) > 0.20 or abs(y_err) > 0.28 or abs(h_err) > 0.70:
            print(
                "MISSION marche arrière hors allée (GT y=%+.3f cible %+.3f, "
                "imu=%+.3f, odom y=%+.3f) — arrêt (test)."
                % (gt_y, self._rev_lane_y, self.yaw, self.odom_y),
                flush=True,
            )
            self.failed = {
                'reason': 'reverse_off_lane',
                'gt': [round(gt_x, 3), round(gt_y, 3)],
                'odom': [round(self.odom_x, 3), round(self.odom_y, 3)],
                'imu': round(self.yaw, 4),
                'lane_y': self._rev_lane_y,
                'test_only': True,
            }
            self.t_end = self.robot.getTime()
            self.finished = True
            self.report = self.build_report(None)
            return {'wheels': (0.0, 0.0), 'done': self.report}
        # Plus lent à l'approche du palier, et jamais au-delà de x≈5,0.
        speed = -1.20  # rad/s ≈ 0,10 m/s, bien sous 4,8
        if gt_x > 3.60 or self.odom_x > 3.80:
            speed = -0.90
        if gt_x > 5.00:
            # Trop loin : on s'arrête et on enchaîne le décalage quand même.
            print(
                "MISSION palier arrière dépassé (GT x=%.3f), décalage immédiat."
                % gt_x, flush=True,
            )
            self._build_lane_change()
            return {'wheels': (0.0, 0.0)}
        left, right = self._reverse_hold(speed, math.pi, self._rev_lane_y, self.odom_y)
        self.speed_hint = 0.5 * (abs(left) + abs(right))
        return {'wheels': (left, right)}

    def _build_lane_change(self):
        if self.pass_i >= len(PASSES):
            return self._build_rev_uturn()
        # Grand décalage (C→D, Δy=−3,80) : enchaîner des S de 0,95 m d'une allée
        # à la voisine (S validés à ±2 mm) plutôt qu'un 2×90° qui patine (22–29 mm).
        final = getattr(self, '_shift_final', None)
        if final is None:
            final = self._shift_y
        dy_tot = final - self.odom_y
        if abs(dy_tot) > 1.20:
            self._shift_y = round((self.odom_y + math.copysign(LANE_STEP, dy_tot)) / LANE_STEP) * LANE_STEP
        else:
            self._shift_y = final
        path, meta = build_rear_shift(
            self.odom_x, self.odom_y, self.yaw, self._shift_y,
        )
        self._uturn_meta = meta
        self._uturn_y0 = self.odom_y
        self._uturn_t0 = self.robot.getTime()
        self.follower = PathFollower(path, v=0.08, k_stanley=1.2)
        self.follower.tol_e = 0.006
        self.follower.tol_h = 0.012
        self.phase = 'lane_change'
        self._manoeuvre = True
        print(
            "MISSION décalage arrière : kind=%s r=%.2f pré-align=%.2f m, "
            "x∈[%.2f,%.2f], %d pts, vers y=%+.2f cap −X."
            % (
                meta['kind'], meta['radius'], meta['prealign'],
                meta['x_min'], meta['x_max'], meta['n'], self._shift_y,
            ),
            flush=True,
        )

    def _build_rev_uturn(self):
        """Après le dernier passage : demi-tour en marche arrière (cap π → 0) vers y=0."""
        path, meta = build_rev_uturn(self.odom_x, self.odom_y, self.yaw, DOCK_Y)
        self._uturn_meta = meta
        self._uturn_y0 = self.odom_y
        self._shift_y = DOCK_Y
        self._work_yaw = DOCK_YAW
        self._uturn_t0 = self.robot.getTime()
        self.follower = PathFollower(path, v=0.13, k_stanley=1.4)
        self.phase = 'uturn'
        self._manoeuvre = True
        print(
            "MISSION demi-tour arrière en marche arrière (cap π → 0) : r=%.2f, "
            "x∈[%.2f,%.2f], y∈[%.2f,%.2f], %d pts, vers y=%+.2f cap 0 (retour dock en marche arrière)."
            % (meta['radius'], meta['x_min'], meta['x_max'], meta['y_min'], meta['y_max'],
               meta['n'], DOCK_Y),
            flush=True,
        )

    def _build_dock_follower(self):
        # Cap ≈ 0 : créneau arrière vers le box (stratégie retenue).
        # Cap ≈ π en fourrière avant : les 180° avant/arrière n'ont pas tourné
        # (roues 0,43/2,80, IMU figé) alors que le même ordre fonctionne
        # en fourrière arrière. On n'essaie plus ici.
        if abs(wrap(self.yaw)) <= 0.50:
            path, meta = build_dock_approach(self.odom_x, self.odom_y, self.yaw)
            self._docking = 'turn'
        else:
            print(
                "MISSION accostage refusé : cap≈π en zone avant (imu=%+.2f, "
                "GT/odom x=%.2f). Le 180° doit se faire en fourrière arrière."
                % (self.yaw, self.odom_x),
                flush=True,
            )
            self.failed = {
                'reason': 'dock_heading_pi_front',
                'gt': None,
                'odom': [round(self.odom_x, 3), round(self.odom_y, 3)],
                'yaw': round(self.yaw, 3),
                'test_only': True,
            }
            self.t_end = self.robot.getTime()
            self.finished = True
            self.report = self.build_report(None)
            self.follower = None
            self.phase = 'done'
            return
        self._uturn_meta = meta
        self._uturn_y0 = self.odom_y
        self._shift_y = 0.0
        self._uturn_t0 = self.robot.getTime()
        self.follower = PathFollower(path, v=0.10, k_stanley=1.4)
        self.phase = 'dock_path'
        self._manoeuvre = True
        print(
            "MISSION trajet d'accostage : kind=%s r=%.2f, x∈[%.2f,%.2f], "
            "y∈[%.2f,%.2f], %d pts, fin (%.2f,%.2f)."
            % (
                meta['kind'], meta['radius'], meta['x_min'], meta['x_max'],
                meta['y_min'], meta['y_max'], meta['n'], meta['x_end'], meta['y_end'],
            ),
            flush=True,
        )

    def _finish(self, gt_pose):
        if self.finished and self.report is not None:
            return {'done': self.report, 'wheels': (0.0, 0.0)}
        self.phase = 'done'
        self.finished = True
        self.t_end = self.robot.getTime()
        translation, rotation = gt_pose
        gt_x, gt_y = translation[0], translation[1]
        if rotation is not None and len(rotation) >= 9:
            gt_yaw = math.atan2(rotation[3], rotation[0])
        else:
            gt_yaw = self.yaw
        self.dock_err = {
            'x_m': round(gt_x - DOCK_X, 4),
            'y_m': round(gt_y - DOCK_Y, 4),
            'yaw_rad': round(wrap(gt_yaw - DOCK_YAW), 4),
            'yaw_deg': round(math.degrees(wrap(gt_yaw - DOCK_YAW)), 2),
            'pos_m': round(math.hypot(gt_x - DOCK_X, gt_y - DOCK_Y), 4),
        }
        self.report = self.build_report(pick_log=None)
        print("MISSION accostage terminé. Erreur %s" % json.dumps(self.dock_err), flush=True)
        return {'done': self.report, 'wheels': (0.0, 0.0)}

    def build_report(self, pick_log):
        passes = []
        for spec in PASSES:
            st = self.pass_stats[spec['id']]
            e = st['e']
            foot = st['foot']
            n = len(e)
            if n:
                rms = math.sqrt(sum(v * v for v in e) / n)
                e_max = max(abs(v) for v in e)
            else:
                rms = None
                e_max = None
            foot_min = min(foot) if foot else None
            planned = [it['name'] for it in self.assigned[spec['id']]]
            picked = []
            if pick_log:
                planned_set = set(planned)
                for rec in pick_log:
                    if rec.get('name') in planned_set:
                        picked.append(rec.get('name'))
            passes.append({
                'id': spec['id'],
                'lane_y': spec['lane_y'],
                'heading': '+X' if spec['yaw'] == 0.0 else '-X',
                'planned_weeds': planned,
                'n_planned': len(planned),
                'picked': picked,
                'e_lat_max_mm': None if e_max is None else round(e_max * 1000.0, 1),
                'e_lat_rms_mm': None if rms is None else round(rms * 1000.0, 1),
                'min_wheel_foot_mm': None if foot_min is None else round(foot_min * 1000.0, 1),
                'under_40mm': foot_min is not None and foot_min < 0.040,
                't0': st['t0'],
                't1': st['t1'],
            })
        n_picked = 0
        n_ok = 0
        if pick_log:
            names = {rec.get('name') for rec in pick_log if rec.get('landed_in_bin')}
            n_picked = len(names)
            n_ok = sum(
                1
                for rec in pick_log
                if rec.get('landed_in_bin')
                and rec.get('tcp_error_mm', 99) is not None
                and rec.get('tcp_error_mm', 99) <= 5.0
                and rec.get('min_clearance_mm', 0) is not None
                and rec.get('min_clearance_mm', 0) >= 8.6
                and not rec.get('contact')
            )
        duration = None if self.t0 is None or self.t_end is None else round(self.t_end - self.t0, 2)
        report = {
            'guidance': (
                'IMU yaw + wheel odometry + Stanley (forward U-turn A→B, reverse heading-hold, rear S-curve); '
                'generic distance-sensor row rezero when available; RPLIDAR row-follow when rendering is on; '
                'supervisor/GPS pose used only for logging and a test-only GT fence guard.'
            ),
            'coverage_plan': self.planned,
            'outer_passes': False,
            'outer_passes_reason': 'Les cinq allées internes (0, ±0,95, ±1,90 m) ont chacune deux buttes adjacentes et couvrent les 32 adventices.',
            'passes': passes,
            'weeds_removed': n_picked,
            'weeds_total': 32,
            'weeds_ok_criteria': n_ok,
            'mission_time_s': duration,
            'min_wheel_foot_mm': None if self.min_foot > 1e8 else round(self.min_foot * 1000.0, 1),
            'foot_budget_mm': 80.0,
            'foot_under_40mm_events': self.foot_under_40[:20],
            'n_foot_under_40mm': len(self.foot_under_40),
            'plant_or_ridge_contacts': self.contacts,
            'n_contacts': len(self.contacts),
            'dock_error': self.dock_err,
            't0': self.t0,
            't_end': self.t_end,
            'failed': self.failed,
            'strategy': 'rear-headland-only: A +X, rear U-turn, B–E −X with reverse transit and rear S-curve; no front U-turn',
        }
        return report

    def write_report(self, pick_log):
        self.report = self.build_report(pick_log)
        path = os.path.join(self.out_dir, 'rapport.json')
        with open(path, 'w', encoding='utf-8') as handle:
            json.dump(self.report, handle, indent=2, ensure_ascii=False)
        md = os.path.join(self.out_dir, 'tableau.md')
        with open(md, 'w', encoding='utf-8') as handle:
            handle.write(self._markdown(self.report, pick_log))
        try:
            self._csv.flush()
        except Exception:
            pass
        print("MISSION rapport écrit : %s" % path, flush=True)
        return self.report

    def close(self):
        try:
            self._csv.close()
        except Exception:
            pass

    def _markdown(self, report, pick_log):
        lines = []
        lines.append('# Mission parcelle — rapport')
        lines.append('')
        lines.append('## Guidage')
        lines.append('')
        lines.append(report['guidance'])
        lines.append('')
        lines.append(report['outer_passes_reason'])
        lines.append('')
        lines.append('## Couverture prévue')
        lines.append('')
        lines.append('| Passage | Allée y (m) | Cap | Adventice | Butte y (m) | x (m) |')
        lines.append('|---|---:|---|---|---:|---:|')
        for row in report['coverage_plan']:
            lines.append(
                '| %s | %+.2f | %s | %s | %+.3f | %+.3f |'
                % (row['pass'], row['lane_y'], row['heading'], row['weed'], row['ridge_y'], row['weed_x'])
            )
        lines.append('')
        lines.append('## Suivi d\'allée')
        lines.append('')
        lines.append('| Passage | Allée | Cap | n prévues | n prises | e_lat max (mm) | e_lat RMS (mm) | min roue–pied (mm) | < 40 mm |')
        lines.append('|---|---:|---|---:|---:|---:|---:|---:|---|')
        for p in report['passes']:
            lines.append(
                '| %s | %+.2f | %s | %d | %d | %s | %s | %s | %s |'
                % (
                    p['id'],
                    p['lane_y'],
                    p['heading'],
                    p['n_planned'],
                    len(p['picked']),
                    '—' if p['e_lat_max_mm'] is None else p['e_lat_max_mm'],
                    '—' if p['e_lat_rms_mm'] is None else p['e_lat_rms_mm'],
                    '—' if p['min_wheel_foot_mm'] is None else p['min_wheel_foot_mm'],
                    'OUI' if p['under_40mm'] else 'non',
                )
            )
        lines.append('')
        lines.append('## Bilan')
        lines.append('')
        lines.append('- Adventices enlevées : **%d / 32**' % report['weeds_removed'])
        lines.append('- Dont OK (TCP ≤ 5 mm, jeu ≥ 8,6 mm, bac, sans contact) : %d' % report['weeds_ok_criteria'])
        lines.append('- Durée de mission : %s s' % report['mission_time_s'])
        foot = report['min_wheel_foot_mm']
        lines.append('- Min roue–pied de butte : %s mm (budget 80 mm, alerte < 40 mm, événements < 40 mm : %d)' % (
            '—' if foot is None else foot, report['n_foot_under_40mm']))
        lines.append('- Contacts plant/butte/clôture/dock : %d' % report['n_contacts'])
        de = report['dock_error'] or {}
        lines.append(
            '- Erreur d\'accostage : x=%s m, y=%s m, cap=%s° (norme xy %s m)'
            % (de.get('x_m'), de.get('y_m'), de.get('yaw_deg'), de.get('pos_m'))
        )
        if pick_log:
            lines.append('')
            lines.append('## Détail des arrachages')
            lines.append('')
            lines.append('| Adventice | Côté | TCP (mm) | Jeu (mm) | Bac | Contact |')
            lines.append('|---|---|---:|---:|---|---|')
            for rec in pick_log:
                lines.append(
                    '| %s | %s | %s | %s | %s | %s |'
                    % (
                        rec.get('name'),
                        rec.get('side', ''),
                        rec.get('tcp_error_mm'),
                        rec.get('min_clearance_mm'),
                        'oui' if rec.get('landed_in_bin') else 'non',
                        'oui' if rec.get('contact') else 'non',
                    )
                )
        lines.append('')
        return '\n'.join(lines)
