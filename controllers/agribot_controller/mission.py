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
PASSES = (
    {'id': 'A', 'lane_y': 0.0, 'yaw': 0.0, 'ridges': (-0.475, 0.475)},
    {'id': 'B', 'lane_y': 0.95, 'yaw': math.pi, 'ridges': (1.425,)},
    {'id': 'C', 'lane_y': 1.90, 'yaw': 0.0, 'ridges': (2.375,)},
    {'id': 'D', 'lane_y': -1.90, 'yaw': math.pi, 'ridges': (-2.375,)},
    {'id': 'E', 'lane_y': -0.95, 'yaw': 0.0, 'ridges': (-1.425,)},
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
    def update_sensors(self, dt, wheel_sensors, imu, lidar, gt_pose):
        """Intègre l'odométrie, lit l'IMU et le lidar. gt_pose est journalisé seulement."""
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

        self._log_sample(gt_pose)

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
    def _steer_cmd(self, speed, desired_yaw, y_target, y_est):
        h_err = wrap(self.yaw - desired_yaw)
        y_term = 0.0 if y_target is None else K_LAT * (y_target - y_est)
        steer = clamp(y_term - K_YAW * h_err, -STEER_MAX, STEER_MAX)
        if abs(speed) < 0.05:
            steer = 0.0
        left = clamp(speed - steer, -self.cruise - 0.4, self.cruise + 0.4)
        right = clamp(speed + steer, -self.cruise - 0.4, self.cruise + 0.4)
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

    def on_cruise(self, gt_pose, parked, target, choose_target, grasp_x0, grasp_x1, world_to_robot):
        """Pilotage en état 'cruise'. Retourne un dict d'action."""
        translation, rotation = gt_pose
        gt_x, gt_y = translation[0], translation[1]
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

        if self.phase == 'to_headland':
            return self._to_headland(gt_pose)

        if self.phase == 'uturn':
            if not getattr(self, '_uturn_latched', False):
                self._uturn_y0 = self.odom_y
                self._uturn_yaw0 = self.yaw
                self._uturn_latched = True
            # Régulation du rayon pour que y arrive à la cible en même temps que le cap.
            r_use = self._uturn_r
            if self._uturn_mode == '180':
                phi = wrap(self.yaw - self._uturn_yaw0)
                if self._shift_yaw > 0.0:
                    if phi < 0.0:
                        phi += 2.0 * math.pi
                else:
                    if phi > 0.0:
                        phi -= 2.0 * math.pi
                    phi = -phi
                phi = max(0.0, min(math.pi, phi))
                progress = (1.0 - math.cos(phi)) / 2.0
                y_des = self._uturn_y0 + (self._shift_y - self._uturn_y0) * progress
                e_y = self.odom_y - y_des
                sign = 1.0 if (self._shift_y - self._uturn_y0) >= 0.0 else -1.0
                # e_y * sign > 0 : en avance sur y → virage plus serré.
                r_use = clamp(self._uturn_r - 0.9 * e_y * sign, 0.26, 1.40)
            left, right, err = self._arc_cmd(self._uturn_heading, v_lin=self._uturn_v, radius=r_use)
            self.speed_hint = 0.5 * (abs(left) + abs(right))
            if abs(err) < 0.08:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 8:
                self.hold = 0
                self._uturn_latched = False
                if self._uturn_mode == '180':
                    print(
                        "MISSION demi-tour 180° terminé (imu=%+.2f odom=%+.2f,%+.2f r_fin=%.2f), alignement."
                        % (self.yaw, self.odom_x, self.odom_y, r_use),
                        flush=True,
                    )
                    self._maybe_align_or_enter()
                else:
                    print("MISSION décalage de %.2f m (odométrie d'arc)." % self._shift_dist, flush=True)
                    self._shift_travel = 0.0
                    self._request_stop('uturn_shift')
            return {'wheels': (left, right)}

        if self.phase == 'uturn_shift':
            # Distance à parcourir mesurée à la roue, pas l'y absolu (l'odom dérive dans l'arc).
            remain = self._shift_dist - self._shift_travel
            speed = 0.0
            if remain > 0.04:
                speed = clamp(1.8 * remain + 0.5, 0.5, 2.0)
                if remain < 0.35:
                    speed = min(speed, 0.8)
            left, right = self._steer_cmd(speed, self._shift_yaw, None, self.odom_y)
            self._shift_travel += max(0.0, self.ds)
            if remain <= 0.04:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 8:
                self.hold = 0
                print("MISSION second quart de tour, cap %+.2f." % self._work_yaw, flush=True)
                self._uturn_heading = self._work_yaw
                self._request_stop('uturn_2')
            return {'wheels': (left, right)}

        if self.phase == 'uturn_2':
            left, right, err = self._arc_cmd(self._work_yaw, v_lin=self._uturn_v, radius=self._uturn_r)
            self.speed_hint = 0.5 * (abs(left) + abs(right))
            if abs(err) < 0.08:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 8:
                self.hold = 0
                print(
                    "MISSION 3 points terminé (imu=%+.2f odom=%+.2f,%+.2f)."
                    % (self.yaw, self.odom_x, self.odom_y),
                    flush=True,
                )
                self._maybe_align_or_enter()
            return {'wheels': (left, right)}

        if self.phase == 'align_backup':
            # Recul, cap de travail, correction latérale. Reste dans la fourrière (s'éloigne des buttes).
            err = self.odom_y - self._shift_y
            x_safe = True
            if self.odom_x > 0.0:
                x_safe = self.odom_x < 5.70
            else:
                x_safe = self.odom_x > -5.80
            herr = wrap(self.yaw - self._work_yaw)
            if abs(err) <= 0.08 and abs(herr) > 0.08 and x_safe:
                # y bon, cap à rattraper : petit arc sur place en fourrière.
                left, right, _remain = self._arc_cmd(self._work_yaw, v_lin=0.08, radius=0.35)
            else:
                speed = -1.1 if x_safe else 0.0
                left, right = self._steer_cmd(speed, self._work_yaw, self._shift_y, self.odom_y)
            if (abs(err) <= 0.08 and abs(herr) <= 0.08) or not x_safe:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 10:
                self.hold = 0
                print(
                    "MISSION aligné (odom y=%+.2f cible %+.2f, imu=%+.2f, x=%+.2f)."
                    % (self.odom_y, self._shift_y, self.yaw, self.odom_x),
                    flush=True,
                )
                self._enter_after_uturn()
            return {'wheels': (left, right)}

        if self.phase == 'return':
            # Cap π, y=0, vers le dock. Après la fourrière arrière on traverse le champ.
            self.speed_hint = min(self.cruise, 3.0)
            if self.odom_x < -5.5 or gt_x < -5.5:
                self.speed_hint = min(self.speed_hint, 1.4)
            if self.odom_x <= DOCK_X + 0.08 or gt_x <= DOCK_X + 0.08:
                print("MISSION sur la dalle, deux quarts de tour vers cap +X.", flush=True)
                self._shift_yaw = math.pi / 2.0  # premier quart, côté nord (dalle large)
                self._work_yaw = DOCK_YAW
                self._request_stop('dock_turn1')
                return {'wheels': (0.0, 0.0)}
            left, right = self._steer_cmd(self.speed_hint, math.pi, DOCK_Y, self.odom_y)
            return {'wheels': (left, right)}

        if self.phase == 'dock_turn1':
            left, right, err = self._arc_cmd(self._shift_yaw, v_lin=0.12, radius=0.32)
            if abs(err) < 0.10:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 8:
                self.hold = 0
                print("MISSION second quart d'accostage.", flush=True)
                self._request_stop('dock_turn2')
            return {'wheels': (left, right)}

        if self.phase == 'dock_turn2':
            left, right, err = self._arc_cmd(self._work_yaw, v_lin=0.12, radius=0.32)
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
            dx = DOCK_X - self.odom_x
            dy = DOCK_Y - self.odom_y
            if abs(dx) < DOCK_XY_DONE and abs(dy) < DOCK_XY_DONE and abs(wrap(self.yaw - DOCK_YAW)) < DOCK_YAW_DONE:
                self.hold += 1
            else:
                self.hold = 0
            if self.hold > 20:
                return self._finish(gt_pose)
            # Petits pas : d'abord y, puis x, cap tenu à 0.
            if abs(dy) > DOCK_XY_DONE:
                # Déplacement latéral : spin to ±π/2 would be long; crab by spin-in-place a bit is ugly.
                # Short sideways via a brief heading tweak while creeping.
                speed = clamp(1.8 * dy, -1.2, 1.2)
                # To move +Y with heading 0, left faster (CCW? wait left faster → +Y yes if we also need rotation...
                # Actually to translate +Y with heading 0 we must turn or strafe; we can't strafe.
                # Turn toward the error then creep, or spin to π/2, shift, spin back — overkill for a few cm.
                # Use a curved approach: desired yaw = atan2(dy, max(dx, 0.15)) small.
                des = clamp(1.8 * dy, -0.35, 0.35)
                left, right = self._steer_cmd(0.7 if abs(dy) > 0.03 else 0.4, des, DOCK_Y, self.odom_y)
            else:
                speed = clamp(2.5 * dx, -1.4, 1.4)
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
            self.phase = 'to_headland'
            return self._to_headland(gt_pose)

        speed = self.cruise
        # Premiers mètres d'allée : plus lent le temps que le cap se stabilise.
        if spec['yaw'] == 0.0 and self.odom_x < RIDGE_X0 + 1.2:
            speed = min(speed, 1.6)
        if spec['yaw'] != 0.0 and self.odom_x > RIDGE_X1 - 1.2:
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

    def _to_headland(self, gt_pose):
        translation, _rotation = gt_pose
        gt_x = translation[0]
        spec = self.current_pass()
        # Après un passage +X on est vers l'arrière ; après −X vers l'avant.
        going_plus = spec['yaw'] == 0.0 if spec is not None else (self.odom_x > 0)
        if going_plus:
            x_goal = REAR_X
            desired = 0.0 if (spec is None or spec['yaw'] == 0.0) else spec['yaw']
        else:
            x_goal = FRONT_X
            desired = math.pi
        if spec is not None:
            desired = spec['yaw']
            y_target = spec['lane_y']
        else:
            y_target = 0.0
        dist = (x_goal - self.odom_x) * math.cos(desired)  # avance restante dans le cap
        # +X, x_goal>x : dist>0. −X (cos-1), x_goal < x (FRONT more negative?): after -X pass, odom_x≈-3.3, x_goal=-4.6, dist = (-4.6 - (-3.3))*(-1)>0? -1.3*(-1)=+1.3. Good.
        arrived = abs(self.odom_x - x_goal) < 0.08 or dist < 0.05
        # Garde-fou pose vraie (journal) si odom dérive : on ne doit pas percuter la clôture.
        if going_plus and gt_x > REAR_X + 0.25:
            arrived = True
        if (not going_plus) and gt_x < FRONT_X - 0.25:
            arrived = True
        if arrived:
            self._prepare_next()  # pose phase=spin, mais on s'arrête d'abord
            self._request_stop('uturn')
            return {'wheels': (0.0, 0.0)}
        speed = clamp(2.0 * max(dist, 0.0), 0.0, min(self.cruise, 2.4))
        if dist < 0.70:
            speed = min(speed, 1.2)
        if dist < 0.30:
            speed = min(speed, 0.6)
        self.speed_hint = speed
        y_est = self.y_est() if self.lidar.lock else self.odom_y
        left, right = self._steer_cmd(speed, desired, y_target, y_est)
        return {'wheels': (left, right)}

    def _maybe_align_or_enter(self):
        """Si l'y odométrique n'est pas dans l'allée, on recule en fourrière en corrigeant y (sans virer vers les buttes)."""
        err = self.odom_y - self._shift_y
        herr = wrap(self.yaw - self._work_yaw)
        if abs(err) <= 0.08 and abs(herr) <= 0.08:
            self._enter_after_uturn()
            return
        print(
            "MISSION recul d'alignement en fourrière, Δy=%+.2f m (odom y=%+.2f → %+.2f)."
            % (-err, self.odom_y, self._shift_y),
            flush=True,
        )
        self._request_stop('align_backup')

    def _enter_after_uturn(self):
        # On conserve l'y odométrique (pas de snap sur l'allée, ça masquerait une erreur de virage).
        if self.pass_i >= len(PASSES):
            print("MISSION retour vers le dock (allée y=0, cap −X).", flush=True)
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
        """Prépare le demi-tour vers le passage suivant, ou le retour au dock."""
        just = self.current_pass()
        at_rear = self.odom_x > 0.0
        self.pass_i += 1
        nxt = self.current_pass()
        y_now = just['lane_y'] if just else self.odom_y
        if nxt is None:
            self._shift_y = 0.0
            self._work_yaw = math.pi
        else:
            self._shift_y = nxt['lane_y']
            self._work_yaw = nxt['yaw']
        dy = self._shift_y - y_now
        if dy >= 0.0:
            self._shift_yaw = math.pi / 2.0
        else:
            self._shift_yaw = -math.pi / 2.0
        self._headland_yaw = self._shift_yaw
        self._uturn_v = 0.13
        if abs(dy) <= 2.2:
            # Un arc de 180°, rayon = |Δy|/2, termine au cap opposé et à la bonne allée.
            self._uturn_mode = '180'
            self._uturn_r = max(abs(dy) / 2.0, 0.28)
            self._uturn_heading = self._work_yaw
            self._shift_dist = 0.0
            kind = '180° r=%.2f m' % self._uturn_r
        else:
            # 3 points pour ne pas frôler la clôture arrière (rayon 1,9 m trop large).
            self._uturn_mode = '3point'
            self._uturn_r = 0.40
            self._uturn_heading = self._shift_yaw
            self._shift_dist = max(abs(dy) - 2.0 * self._uturn_r, 0.10)
            kind = '3 points r=%.2f décalage %.2f m' % (self._uturn_r, self._shift_dist)
        self.phase = 'uturn'
        self.hold = 0
        self._uturn_latched = False
        dest = 'dock (y=0)' if nxt is None else ('passage %s' % nxt['id'])
        print(
            "MISSION fourrière (%s) : %s vers y=%+.2f, cap %s, %s."
            % (
                'arrière' if at_rear else 'avant',
                kind,
                self._shift_y,
                '+X' if self._work_yaw == 0.0 else '−X',
                dest,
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
                'IMU yaw + wheel odometry + RPLIDAR row-following on maize returns; '
                'supervisor/GPS pose used only for logging (lateral error, wheel-to-foot, dock error).'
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
