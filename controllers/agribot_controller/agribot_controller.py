"""Contrôleur Agribot v9b : téléopération clavier ou manette (gamepad.py) et désherbage autonome.

La mission parcelle complète (AGRIBOT_MISSION=1) est dans mission.py ; le mode
manette / clavier et l'auto allée unique (AGRIBOT_AUTO ou touche P) restent inchangés.

Géométrie alignée sur protos/Agribot.proto v9b. Le désherbage auto saisit la tige
à 15 mm au-dessus de la butte, tire à la verticale, rétracte au-dessus du maïs,
puis lâche l'adventice au-dessus du bac (pas de téléportation park()).
"""
import json
import math
import os

from controller import Keyboard, Supervisor

import arm_ik
from gamepad import GamepadControl, GamepadReader, ReplayJoystick
import mission as mission_mod

# 4.8 rad/s * rayon 0.0825 m ≈ 0.4 m/s
MAX_WHEEL = 4.8
TURN = 3.6
WHEEL_ACCEL = 12.0
JOINT_SPEED = 2.0
CRUISE = float(os.environ.get('AGRIBOT_CRUISE', '1.5'))
# Arrêt 190 mm : à 170 mm le jeu L2/bac à la saisie n'atteint pas 8,6 mm.
GRASP_X = arm_ik.GRASP_X
GRASP_X0 = arm_ik.GRASP_X0
GRASP_X1 = arm_ik.GRASP_X1
GRASP_HEIGHT = arm_ik.GRASP_HEIGHT
GRASP_Z = GRASP_HEIGHT  # conservé pour project_weed / caméra
SHOULDER_X = 0.170
# v9b : épaule sur l'axe de lacet.
SHOULDER_Y = 0.0
SHOULDER_Z = 0.200
# Allée centrale y = 0 (rangs adjacents à ±0,475 m, pas 0,95 m).
LANE_Y = 0.0
ROW_END_X = 6.5

# Longueurs XZ des translations Agribot.proto : S2→S3, S3→S4, S4→S5 (inchangées en v9b).
L1 = math.hypot(0.063393, 0.135946)
L2 = math.hypot(0.226577, 0.105655)
L3 = math.hypot(0.013073, 0.149429)
# Bec fixe au-delà de l'axe S5, le long du même segment (60 mm).
TIP = 0.060
# Décalage Y du bec par rapport à l'origine S2 (translations S4 puis S5).
# v9b : pince tournée de 90°, doigts à 58 mm de l'axe du bras.
WRIST_Y = -0.031
TIP_Y = WRIST_Y - 0.027
A1_0 = math.atan2(0.135946, 0.063393)
A2_0 = math.atan2(0.105655, -0.226577)
A3_0 = math.atan2(-0.149429, 0.013073)
# Butées S2, S3, S4 du proto v9b (neutre ±135°, HYPOTHÈSE non confirmée).
LIMITS = ((-2.7925, 1.9199), (-0.7854, 3.9270), (-4.4506, 0.2618))

GRIP_OPEN = arm_ik.GRIP_OPEN
GRIP_CLOSED = arm_ik.GRIP_CLOSED

# Articulations réelles du bras (pose 0 = conception). Touche + puis touche -.
ARM = (
    ('S1_lacet', 'Q', 'E'),
    ('S2_epaule', 'R', 'F'),
    ('S3_coude', 'T', 'G'),
    ('S4_poignet', 'Y', 'H'),
    ('S5_pince', 'U', 'J'),
)
ORDER = [name for name, _up, _down in ARM]


def clamp(value, low, high):
    return max(low, min(high, value))


def approach(current, target, max_step):
    if current < target:
        return min(current + max_step, target)
    return max(current - max_step, target)


def wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    return angle


def pressed_keys(keyboard):
    keys = set()
    key = keyboard.getKey()
    while key != -1:
        keys.add(key & Keyboard.KEY)
        key = keyboard.getKey()
    return keys


def chain(q2, q3, q4):
    """Points (u, z) du coude, du poignet et de la pointe du bec."""
    a1 = A1_0 - q2
    a2 = A2_0 - (q2 + q3)
    # S4 est en -Y : q4 positif se rabat avec l'épaule, le bec vers le bas.
    a3 = A3_0 - q2 - q3 + q4
    points = []
    along = 0.0
    height = 0.0
    for length, angle in ((L1, a1), (L2, a2), (L3 + TIP, a3)):
        along += length * math.cos(angle)
        height += length * math.sin(angle)
        points.append((along, SHOULDER_Z + height))
    return points


def solve_arm(along, z_abs):
    """Pointe du bec sur (along, z_abs). None si la touffe est hors portée."""
    height_rel = z_abs - SHOULDER_Z
    length = L3 + TIP
    best = None
    for degree in range(-150, -20):
        a3_aim = math.radians(degree)
        wrist_u = along - length * math.cos(a3_aim)
        wrist_z = height_rel - length * math.sin(a3_aim)
        distance = math.hypot(wrist_u, wrist_z)
        if distance > L1 + L2 - 1e-4 or distance < abs(L1 - L2) + 1e-4:
            continue
        cos_beta = (L1 * L1 + distance * distance - L2 * L2) / (2.0 * L1 * distance)
        cos_beta = max(-1.0, min(1.0, cos_beta))
        beta = math.acos(cos_beta)
        gamma = math.atan2(wrist_z, wrist_u)
        for sign in (1.0, -1.0):
            a1 = gamma + sign * beta
            elbow_u = L1 * math.cos(a1)
            elbow_z = L1 * math.sin(a1)
            a2 = math.atan2(wrist_z - elbow_z, wrist_u - elbow_u)
            q2 = clamp(wrap(A1_0 - a1), LIMITS[0][0], LIMITS[0][1])
            q3 = clamp(wrap(A2_0 - a2 - q2), LIMITS[1][0], LIMITS[1][1])
            q4 = clamp(wrap(a3_aim - A3_0 + q2 + q3), LIMITS[2][0], LIMITS[2][1])
            a1 = A1_0 - q2
            a2 = A2_0 - (q2 + q3)
            a3 = A3_0 - q2 - q3 + q4
            # Bec sous l'horizontale et vers la touffe, pas vers le haut ni l'arrière.
            if a3 > -0.25 or a3 < -1.75 or q2 < 0.0 or q4 < 0.0:
                continue
            height = 0.0
            lowest = 1e9
            for seg, ang in ((L1, a1), (L2, a2), (L3, a3), (TIP, a3)):
                height += seg * math.sin(ang)
                lowest = min(lowest, SHOULDER_Z + height)
            if lowest < 0.03:
                continue
            tip_u = L1 * math.cos(a1) + L2 * math.cos(a2) + length * math.cos(a3)
            tip_z = SHOULDER_Z + L1 * math.sin(a1) + L2 * math.sin(a2) + length * math.sin(a3)
            miss = math.hypot(tip_u - along, tip_z - z_abs)
            if miss > 0.05:
                continue
            cost = (miss, abs(a3 + 1.05), abs(q2) + abs(q3) + abs(q4))
            angles = (q2, q3, q4)
            if best is None or cost < best[0]:
                best = (cost, angles)
    # Butée S4 positive : le poignet accompagne l'épaule jusqu'au rang.
    q4_stop = LIMITS[2][1]
    q2 = LIMITS[0][0]
    while q2 <= LIMITS[0][1] + 1e-9:
        q3 = LIMITS[1][0]
        while q3 <= LIMITS[1][1] + 1e-9:
            if q2 >= 0.0 and q4_stop >= 0.0:
                a1 = A1_0 - q2
                a2 = A2_0 - (q2 + q3)
                a3 = A3_0 - q2 - q3 + q4_stop
                if -1.75 <= a3 <= -0.25:
                    height = 0.0
                    lowest = 1e9
                    for seg, ang in ((L1, a1), (L2, a2), (L3, a3), (TIP, a3)):
                        height += seg * math.sin(ang)
                        lowest = min(lowest, SHOULDER_Z + height)
                    if lowest >= 0.03:
                        tip_u = L1 * math.cos(a1) + L2 * math.cos(a2) + length * math.cos(a3)
                        tip_z = SHOULDER_Z + height
                        miss = math.hypot(tip_u - along, tip_z - z_abs)
                        if miss <= 0.05:
                            cost = (miss, abs(a3 + 1.05), abs(q2) + abs(q3) + abs(q4_stop))
                            angles = (q2, q3, q4_stop)
                            if best is None or cost < best[0]:
                                best = (cost, angles)
            q3 += 0.04
        q2 += 0.04
    if best is None:
        return None
    return best[1]


def robot_pose(robot):
    node = robot.getSelf()
    translation = node.getPosition()
    rotation = node.getOrientation()
    return translation, rotation


def world_to_robot(wx, wy, wz, translation, rotation):
    dx = wx - translation[0]
    dy = wy - translation[1]
    dz = wz - translation[2]
    lx = rotation[0] * dx + rotation[3] * dy + rotation[6] * dz
    ly = rotation[1] * dx + rotation[4] * dy + rotation[7] * dz
    lz = rotation[2] * dx + rotation[5] * dy + rotation[8] * dz
    return lx, ly, lz


def robot_to_world(lx, ly, lz, translation, rotation):
    wx = translation[0] + rotation[0] * lx + rotation[1] * ly + rotation[2] * lz
    wy = translation[1] + rotation[3] * lx + rotation[4] * ly + rotation[5] * lz
    wz = translation[2] + rotation[6] * lx + rotation[7] * ly + rotation[8] * lz
    return wx, wy, wz


def heading_of(rotation):
    return math.atan2(rotation[3], rotation[0])


def shoulder_yaw(x_rel, y_rel):
    return arm_ik.shoulder_yaw(x_rel, y_rel)


def reach_along(x_rel, y_rel, yaw):
    sx = SHOULDER_X - SHOULDER_Y * math.sin(yaw)
    sy = SHOULDER_Y * math.cos(yaw)
    dx = x_rel - sx
    dy = y_rel - sy
    return dx * math.cos(yaw) + dy * math.sin(yaw)


def gripper_local(yaw, q2, q3, q4):
    tip = chain(q2, q3, q4)[-1]
    sx = SHOULDER_X - SHOULDER_Y * math.sin(yaw)
    sy = SHOULDER_Y * math.cos(yaw)
    return (
        sx + tip[0] * math.cos(yaw) - TIP_Y * math.sin(yaw),
        sy + tip[0] * math.sin(yaw) + TIP_Y * math.cos(yaw),
        tip[1],
    )


# Enveloppe v9b : châssis + plateau x -0.462..0.4325, y ±0.220, dessous z=0.105,
# haut de la cabine fermée z=0.400 (haut des roues z=0.165).
CHASSIS_LO = (-0.462, -0.220, 0.105)
CHASSIS_HI = (0.4325, 0.220, 0.400)
# Bac P14 570x440x240 à plat : x -0.46..0.11, fond z≈0.13, rebord z=0.367.
BIN_LO = (-0.460, -0.220, 0.127)
BIN_HI = (0.110, 0.220, 0.367)
# Creux du bac (parois 3 mm), ouvert vers le haut. Le bec replié y reste ; les parois sont interdites.
BIN_OPEN_LO = (-0.455, -0.215, 0.133)
BIN_OPEN_HI = (0.105, 0.215, 0.500)
WHEEL_XY = ((0.30, 0.24), (0.30, -0.24), (-0.30, 0.24), (-0.30, -0.24))
WHEEL_R = 0.0825
WHEEL_HALF_W = 0.010
WHEEL_Z = 0.0825
# Cabine fermée + capot (x 0.290..0.426, y ±0.150) et LiDAR jusqu'à z=0.500.
MAST_X = 0.290
MAST_Y = 0.150
MAST_Z = 0.500
# Coude levé avant tout lacet : le bec passe au-dessus du châssis (z>0.40).
CLEAR_Q3 = arm_ik.CLEAR_Q3
PATH_SAMPLES = 5
LINK_GAP = 0.02


def _lerp(a, b, t):
    return tuple(a[i] + (b[i] - a[i]) * t for i in range(len(a)))


def arm_points(yaw, q2, q3, q4):
    """Épaule, coude, poignet, bec dans le repère du robot."""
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
    """Dalle et mât avant de la boîte châssis. Le vide autour de l'épaule n'est pas un mur."""
    x, y, z = point
    if not (CHASSIS_LO[0] <= x <= CHASSIS_HI[0] and abs(y) <= CHASSIS_HI[1]):
        return False
    if CHASSIS_LO[2] <= z <= WHEEL_Z + WHEEL_R:
        return True
    if x >= MAST_X and abs(y) <= MAST_Y and WHEEL_Z + WHEEL_R <= z <= MAST_Z:
        return True
    return False


def _links_cross(points):
    shoulder, elbow, wrist, beak = points
    for i in range(6):
        t = i / 5.0
        p = _lerp(shoulder, elbow, t)
        for j in range(6):
            s = j / 5.0
            if math.dist(p, _lerp(wrist, beak, s)) < LINK_GAP:
                return True
    return False


def pose_hits(yaw, q2, q3, q4):
    """Un segment (épaule, coude, poignet, bec) dans le châssis, une roue ou le bac."""
    points = arm_points(yaw, q2, q3, q4)
    shoulder = points[0]
    if _links_cross(points):
        return True
    for index in range(3):
        for step in range(PATH_SAMPLES):
            t = step / (PATH_SAMPLES - 1)
            point = _lerp(points[index], points[index + 1], t)
            if math.dist(point, shoulder) < 0.06:
                continue
            if _in_wheel(point) or _in_bin_wall(point) or _in_chassis_solid(point):
                return True
    return False


def _yaw_too_low(yaw, q2, q3, q4):
    points = arm_points(yaw, q2, q3, q4)
    return points[1][2] < 0.30 or points[3][2] <= CHASSIS_HI[2]


def move_hits(start, end):
    """Échantillons le long du mouvement d'articulations. Jamais de lacet bras bas."""
    yaw_moves = abs(start[0] - end[0]) > 0.12
    for step in range(PATH_SAMPLES):
        pose = _lerp(start, end, step / (PATH_SAMPLES - 1))
        if pose_hits(*pose):
            return True
        if yaw_moves and _yaw_too_low(*pose):
            return True
    return False


def gesture_hits(current, yaw, solved):
    """Levée du coude, lacet en haut, descente, retour au bac, repli."""
    raised_here = (current[0], 0.0, CLEAR_Q3, 0.0)
    raised_side = (yaw, 0.0, CLEAR_Q3, 0.0)
    grasp = (yaw, solved[0], solved[1], solved[2])
    raised_bin = (0.0, 0.0, CLEAR_Q3, 0.0)
    home = (0.0, 0.0, 0.0, 0.0)
    # La prise elle-même doit laisser le bec hors de la boîte. Sinon la touffe
    # n'est atteignable qu'en traversant le robot.
    if _in_aabb(arm_points(*grasp)[3], CHASSIS_LO, CHASSIS_HI):
        return True
    waypoints = (current, raised_here, raised_side, grasp, raised_side, raised_bin, home)
    for pose in waypoints[1:]:
        if pose_hits(*pose):
            return True
    for start, end in zip(waypoints, waypoints[1:]):
        if move_hits(start, end):
            return True
    return False


def is_weed(node):
    if node.getTypeName() == 'WeedClump':
        return True
    field = node.getField('name')
    if field is None:
        return False
    name = field.getSFString()
    # « weed_disposal_bin » n'est pas une adventice.
    return name.startswith('weed') and 'disposal' not in name


def collect_weeds(robot):
    weeds = []
    children = robot.getRoot().getField('children')
    for index in range(children.getCount()):
        node = children.getMFNode(index)
        if is_weed(node):
            weeds.append({'node': node, 'seen': False, 'skip': False})
    return weeds


def pixel_green(camera, image, px, py):
    width = camera.getWidth()
    height = camera.getHeight()
    if px < 0 or py < 0 or px >= width or py >= height:
        return False
    red = camera.imageGetRed(image, width, px, py)
    green = camera.imageGetGreen(image, width, px, py)
    blue = camera.imageGetBlue(image, width, px, py)
    return green > 40 and green > red and green > blue


def camera_sees_side(camera, image, on_left):
    """Vert dans le bas de l'image, du côté du rang (la caméra regarde +X)."""
    if image is None:
        return False
    width = camera.getWidth()
    height = camera.getHeight()
    # +Z est le haut de l'image, la droite de l'image est −Y.
    if on_left:
        x0, x1 = 4, width // 2
    else:
        x0, x1 = width // 2, width - 4
    step_x = max(8, (x1 - x0) // 5)
    step_y = max(8, height // 10)
    hits = 0
    for px in range(x0, x1, step_x):
        for py in range(int(height * 0.45), height - 2, step_y):
            if pixel_green(camera, image, px, py):
                hits += 1
                if hits >= 3:
                    return True
    return False


# Caméra avant du proto v9b.
CAMERA_X = 0.419
CAMERA_Z = 0.420


def project_weed(camera, x_rel, y_rel, z_rel):
    dx = x_rel - CAMERA_X
    dy = y_rel
    dz = z_rel - CAMERA_Z
    if dx < 0.15:
        return None
    half_h = camera.getFov() * 0.5
    half_v = math.atan(math.tan(half_h) * camera.getHeight() / camera.getWidth())
    px = camera.getWidth() * 0.5 * (1.0 + math.atan2(-dy, dx) / half_h)
    py = camera.getHeight() * 0.5 * (1.0 - math.atan2(dz, dx) / half_v)
    return int(px), int(py)


def camera_sees_weed(camera, image, x_rel, y_rel):
    if image is None:
        return False
    if camera_sees_side(camera, image, y_rel > 0.0):
        return True
    projected = project_weed(camera, x_rel, y_rel, GRASP_Z)
    if projected is None:
        return False
    px, py = projected
    for dx in (-20, -8, 0, 8, 20):
        for dy in (-12, 0, 12, 24):
            if pixel_green(camera, image, px + dx, py + dy):
                return True
    return False


def place_node(node, local, pose):
    wx, wy, wz = robot_to_world(local[0], local[1], local[2], pose[0], pose[1])
    node.getField('translation').setSFVec3f([wx, wy, wz])


def bin_local(slot):
    # Tas dans le bac P14, sous la pince repliée (rebord z = 0,367, fond z ≈ 0,13).
    column = slot % 3
    row = (slot // 3) % 3
    return (-0.02 + column * 0.04, -0.04 + row * 0.04, 0.17)


def field_layout(robot):
    """Allée suivie et fin de rang, lues dans customData (« lane_y=0.0 row_end_x=3.0 »)."""
    lane_y, row_end_x = LANE_Y, ROW_END_X
    for item in robot.getCustomData().split():
        key, _sep, value = item.partition('=')
        try:
            if key == 'lane_y':
                lane_y = float(value)
            elif key == 'row_end_x':
                row_end_x = float(value)
        except ValueError:
            print(f"customData ignoré : {item}", flush=True)
    return lane_y, row_end_x



def _mat_mul(A, B):
    # A, B : 9 values row-major
    C = [0.0] * 9
    for i in range(3):
        for j in range(3):
            C[3 * i + j] = A[3 * i] * B[j] + A[3 * i + 1] * B[3 + j] + A[3 * i + 2] * B[6 + j]
    return C


def _mat_T(A):
    return [A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]]


def _mat_to_axis_angle(R):
    trace = R[0] + R[4] + R[8]
    cos_a = max(-1.0, min(1.0, (trace - 1.0) * 0.5))
    angle = math.acos(cos_a)
    if angle < 1e-8:
        return [0.0, 0.0, 1.0, 0.0]
    s = 2.0 * math.sin(angle)
    ax = (R[7] - R[5]) / s
    ay = (R[2] - R[6]) / s
    az = (R[3] - R[1]) / s
    n = math.sqrt(ax * ax + ay * ay + az * az)
    if n < 1e-9:
        return [0.0, 0.0, 1.0, angle]
    return [ax / n, ay / n, az / n, angle]


def weed_in_bin(node, pose):
    """True si l'adventice est dans l'ouverture ET sous le rebord (z robot < 355 mm)."""
    position = node.getPosition()
    lx, ly, lz = world_to_robot(position[0], position[1], position[2], pose[0], pose[1])
    return -0.455 <= lx <= 0.105 and -0.215 <= ly <= 0.215 and 0.125 <= lz <= 0.175


def enable_weed_physics(node):
    field = node.getField('physics')
    if field is None:
        return False
    try:
        if field.getSFNode() is None:
            field.importSFNodeFromString('Physics { density -1 mass 0.08 damping Damping { linear 0.8 angular 0.8 } }')
        node.resetPhysics()
        return True
    except Exception as exc:
        print("Physique adventice : %s" % exc, flush=True)
        return False


def run_robot():
    robot = Supervisor()
    lane_y, row_end_x = field_layout(robot)
    time_step = int(robot.getBasicTimeStep())
    dt = time_step / 1000.0

    left_motors = []
    right_motors = []
    for name, side in (
        ('fl_motor', left_motors),
        ('fr_motor', right_motors),
        ('rl_motor', left_motors),
        ('rr_motor', right_motors),
    ):
        motor = robot.getDevice(name)
        if motor is None:
            print("Moteur de roue introuvable : %s" % name, flush=True)
            continue
        motor.setPosition(float('inf'))
        motor.setVelocity(0.0)
        side.append(motor)

    joints = {}
    joint_list = []
    for name, up, down in ARM:
        motor = robot.getDevice(name)
        if motor is None:
            print("Moteur de bras introuvable : %s" % name, flush=True)
            continue
        motor.setPosition(0.0)
        motor.setVelocity(JOINT_SPEED)
        joint = {
            'name': name,
            'motor': motor,
            'target': 0.0,
            'goal': 0.0,
            'min': motor.getMinPosition(),
            'max': motor.getMaxPosition(),
            'up': (ord(up), ord(up.lower())),
            'down': (ord(down), ord(down.lower())),
        }
        joints[name] = joint
        joint_list.append(joint)

    camera = robot.getDevice('front_camera')
    if camera is None:
        print("front_camera introuvable.", flush=True)
    elif os.environ.get('AGRIBOT_FAST') != '1':
        camera.enable(64)

    mission_mode = os.environ.get('AGRIBOT_MISSION') == '1'
    lidar = robot.getDevice('rplidar')
    # En mission le lidar reste allumé même en AGRIBOT_FAST (suivi de rang).
    if lidar is not None and (os.environ.get('AGRIBOT_FAST') != '1' or mission_mode) and os.environ.get('AGRIBOT_NO_LIDAR') != '1':
        lidar.enable(128)

    imu = robot.getDevice('imu')
    if imu is not None:
        imu.enable(time_step)
    elif mission_mode:
        print("IMU introuvable (InertialUnit « imu »).", flush=True)

    wheel_sensors = {}
    for enc_name in ('fl_sensor', 'fr_sensor', 'rl_sensor', 'rr_sensor'):
        enc = robot.getDevice(enc_name)
        if enc is None:
            if mission_mode:
                print("Codeur de roue introuvable : %s" % enc_name, flush=True)
            continue
        enc.enable(time_step)
        wheel_sensors[enc_name] = enc

    row_ds = {}
    for ds_name in ('row_ds_left', 'row_ds_right', 'row_ds_fl', 'row_ds_fr', 'ridge_ds_left', 'ridge_ds_right'):
        if ds_name.startswith('row_ds') and os.environ.get('AGRIBOT_ROW_DS_OLD') != '1':
            continue  # anciens capteurs (visée avant, inutiles) : non activés
        ds = robot.getDevice(ds_name)
        if ds is None:
            if mission_mode:
                print("Capteur de distance introuvable : %s" % ds_name, flush=True)
            continue
        ds.enable(time_step)
        row_ds[ds_name] = ds

    keyboard = robot.getKeyboard()
    keyboard.enable(time_step)

    # Manette (voir gamepad_config.py). AGRIBOT_GAMEPAD_REPLAY=scenario.json rejoue des entrées (tests).
    replay_path = os.environ.get('AGRIBOT_GAMEPAD_REPLAY')
    if replay_path:
        joystick = ReplayJoystick(replay_path, robot.getTime)
    else:
        joystick = robot.getJoystick()
        joystick.enable(time_step)
    pad_debug = True if os.environ.get('AGRIBOT_GAMEPAD_DEBUG') == '1' else None
    pad_limits = {}
    for joint in joint_list:
        if joint['min'] != 0.0 or joint['max'] != 0.0:
            pad_limits[joint['name']] = (joint['min'], joint['max'])
    pad = GamepadControl(pad_limits)
    pad_reader = None
    pad_checked = False
    sensors = {}
    for joint in joint_list:
        sensor = robot.getDevice(joint['name'] + '_sensor')
        if sensor is not None:
            sensor.enable(time_step)
            sensors[joint['name']] = sensor
    next_report = 0.0

    print(
        "Touches : haut/W avant, bas/S arrière, gauche/A gauche, droite/D droite, "
        "espace arrêt, Q/E S1 lacet, R/F S2 épaule, T/G S3 coude, Y/H S4 poignet, "
        "U/J S5 pince, P désherbage auto.",
        flush=True,
    )

    weeds = collect_weeds(robot)
    if not weeds:
        print("Aucune adventice trouvée.", flush=True)

    left_speed = 0.0
    right_speed = 0.0
    max_step = WHEEL_ACCEL * dt
    joint_step = JOINT_SPEED * dt
    auto = os.environ.get('AGRIBOT_AUTO') == '1'
    if mission_mode:
        auto = True
    p_was = False
    state = 'stow'
    target = None
    carried = None
    grasp = None
    parked = []  # adventices déjà traitées (plus de téléportation park())
    hold = 0
    announced_end = False
    plan = None
    step_index = 0
    attach = None  # {rel, rel_R} dans le repère de GRIP_TIP
    drop_wait = 0
    pick_log = []
    current_record = None
    log_path = os.environ.get('AGRIBOT_LOG')
    capture_dir = os.environ.get('AGRIBOT_CAPTURE_DIR')
    capture_i = 0
    stills_done = set()
    first_grasp_shot = False
    first_release_shot = False
    tip_solid = None
    view_node = robot.getFromDef('VIEW')
    if view_node is None:
        children = robot.getRoot().getField('children')
        for index in range(children.getCount()):
            node = children.getMFNode(index)
            if node.getTypeName() == 'Viewpoint':
                view_node = node
                break
    if auto and not mission_mode:
        print("Désherbage auto activé (AGRIBOT_AUTO=1).", flush=True)
    if capture_dir:
        os.makedirs(capture_dir, exist_ok=True)
        os.makedirs(os.path.join(capture_dir, 'frames'), exist_ok=True)
    mission = None
    if mission_mode:
        out_dir = os.environ.get('AGRIBOT_MISSION_DIR', capture_dir or '/workspace/agribot/sim/captures_mission')
        os.makedirs(out_dir, exist_ok=True)
        mission = mission_mod.Mission(robot, weeds, out_dir, cruise=CRUISE, dt=dt)
        mission.print_plan()
        print("Mission parcelle activée (AGRIBOT_MISSION=1). Guidage lidar+IMU+odom, GPS en journal seulement.", flush=True)
        debug = os.environ.get('AGRIBOT_MISSION_DEBUG', '')
        if debug == 'uturn':
            # Saut au bout de l'allée A pour itérer les demi-tours sans 13 arrachages.
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([3.50, 0.0, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, 0.0])
            node.resetPhysics()
            for weed in weeds:
                name = weed['node'].getField('name').getSFString()
                if any(it['name'] == name for it in mission.assigned.get('A', [])):
                    weed['skip'] = True
                    if weed not in parked:
                        parked.append(weed)
            mission.odom_x = 3.50
            mission.odom_y = 0.0
            mission.yaw = 0.0
            mission.phase = 'alley'
            mission.pass_i = 0
            print("MISSION DEBUG uturn : départ x=3.50, passage A déjà « traité ».", flush=True)
        elif debug == 'uturn2':
            # Fin de A avec les 2 dernières adventices (x≈2,25) puis demi-tour A→B : reproduit le blocage de la mission complète.
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([1.60, 0.0, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, 0.0])
            node.resetPhysics()
            for weed in weeds:
                name = weed['node'].getField('name').getSFString()
                if name not in ('weed_19_commelina', 'weed_25_gomphrena'):
                    weed['skip'] = True
                    if weed not in parked:
                        parked.append(weed)
            mission.odom_x = 1.60
            mission.odom_y = 0.0
            mission.yaw = 0.0
            mission.phase = 'alley'
            mission.pass_i = 0
            print("MISSION DEBUG uturn2 : x=1.60, 2 dernières adventices de A puis demi-tour.", flush=True)
        elif debug == 'lcB':
            # Fin de B (dernière adventice x=0,75) puis marche arrière + S B→C : reproduit le glissement de la mission complète.
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([1.30, 0.95, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, math.pi])
            node.resetPhysics()
            for weed in weeds:
                name = weed['node'].getField('name').getSFString()
                if name != os.environ.get('LCB_WEED', 'weed_26_acalypha'):
                    weed['skip'] = True
                    if weed not in parked:
                        parked.append(weed)
            mission.odom_x = 1.30
            mission.odom_y = 0.95
            mission.yaw = math.pi
            mission.pass_i = 1
            mission._probed_lane = 0.95
            mission.phase = 'alley'
            print("MISSION DEBUG lcB : x=1.30 y=0.95 cap π, dernière adventice de B puis S vers C.", flush=True)
        elif debug == 'rear':
            # Enchaînement des manœuvres sans arrachage (toutes les adventices déjà « traitées »).
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([3.50, 0.0, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, 0.0])
            node.resetPhysics()
            for weed in weeds:
                weed['skip'] = True
                if weed not in parked:
                    parked.append(weed)
            mission.odom_x = 3.50
            mission.odom_y = 0.0
            mission.yaw = 0.0
            mission.phase = 'alley'
            mission.pass_i = 0
            print("MISSION DEBUG rear : départ x=3.50, tous les passages déjà « vides » — test des manœuvres seulement.", flush=True)
        elif debug == 'ridge':
            # Recale butte : départ décalé de +30 mm dans l'allée A (odom croit y=0), marche arrière cap 0.
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([1.50, 0.03, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, 0.0])
            node.resetPhysics()
            for weed in weeds:
                weed['skip'] = True
                if weed not in parked:
                    parked.append(weed)
            mission.odom_x = 1.50
            mission.odom_y = 0.0
            mission.yaw = 0.0
            mission.pass_i = len(mission_mod.PASSES)
            mission.phase = 'return'
            print("MISSION DEBUG ridge : GT y=+0,030, odom y=0, retour en marche arrière.", flush=True)
        elif debug == 'ridgeD':
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([3.60, -1.88, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, math.pi])
            node.resetPhysics()
            for weed in weeds:
                weed['skip'] = True
                if weed not in parked:
                    parked.append(weed)
            mission.odom_x = 3.60
            mission.odom_y = -1.90
            mission.yaw = math.pi
            mission.pass_i = 3
            mission._rev_lane_y = -1.90
            mission._probe_n0 = 0
            mission.phase = os.environ.get('AGRIBOT_RIDGED_PHASE', 'probe')
            print("MISSION DEBUG ridgeD : GT y=-1,880, odom -1,900, sonde cap π.", flush=True)
        elif debug == 'final':
            # Fin du passage E, déjà revenu en fourrière arrière en marche arrière (cap π).
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([4.20, -0.95, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, math.pi])
            node.resetPhysics()
            for weed in weeds:
                weed['skip'] = True
                if weed not in parked:
                    parked.append(weed)
            mission.odom_x = 4.20
            mission.odom_y = -0.95
            mission.yaw = math.pi
            mission.pass_i = len(mission_mod.PASSES)
            mission._shift_y = 0.0
            mission._request_stop('lane_change')
            print("MISSION DEBUG final : (4,20, −0,95) cap π, demi-tour arrière en marche arrière puis retour dock.", flush=True)
        elif debug == 'dock':
            # Test court du créneau : déjà cap 0 (le 180° se fera en fourrière arrière).
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([-5.20, 0.0, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, 0.0])
            node.resetPhysics()
            mission.odom_x = -5.20
            mission.odom_y = 0.0
            mission.yaw = 0.0
            mission.pass_i = len(mission_mod.PASSES)
            mission.phase = 'dock_rev'
            print("MISSION DEBUG dock : départ x=-5.20 y=0 cap 0, créneau arrière vers le box.", flush=True)
        elif debug == 'radius':
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([4.20, 0.0, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, 0.0])
            node.resetPhysics()
            mission.odom_x = 4.20
            mission.odom_y = 0.0
            mission.yaw = 0.0
            mission.phase = 'calib_radius'
            print("MISSION DEBUG radius : départ x=4.20, calibration d'arc.", flush=True)
        elif debug == 'ds':
            node = robot.getSelf()
            node.getField('translation').setSFVec3f([0.0, 0.0, 0.114])
            node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, 0.0])
            node.resetPhysics()
            mission.odom_x = 0.0
            mission.odom_y = 0.0
            mission.yaw = 0.0
            mission.phase = 'calib_ds'
            print("MISSION DEBUG ds : au milieu de l'allée A, cap +X.", flush=True)
    try:
        robot.getSelf().enableContactPointsTracking(time_step, True)
    except Exception as exc:
        print("contacts : %s" % exc, flush=True)

    def set_goal(s1, s2, s3, s4, s5):
        values = {
            'S1_lacet': s1,
            'S2_epaule': s2,
            'S3_coude': s3,
            'S4_poignet': s4,
            'S5_pince': s5,
        }
        for name, value in values.items():
            joint = joints.get(name)
            if joint is None:
                continue
            joint['goal'] = clamp(value, joint['min'], joint['max'])

    def arrived(tol=None):
        if tol is None:
            tol = 0.008 if state in ('approach', 'descend', 'grip', 'release_pose') else 0.04
        for joint in joint_list:
            if abs(joint['target'] - joint['goal']) > tol:
                return False
            sensor = sensors.get(joint['name'])
            if sensor is not None and abs(sensor.getValue() - joint['goal']) > tol:
                return False
        return True

    def get_tip():
        nonlocal tip_solid
        if tip_solid is None:
            tip_solid = robot.getSelf().getFromProtoDef('GRIP_TIP')
        return tip_solid

    def current_q():
        return (
            joints['S1_lacet']['target'],
            joints['S2_epaule']['target'],
            joints['S3_coude']['target'],
            joints['S4_poignet']['target'],
        )

    def update_live_metrics(pose):
        if current_record is None or state in ('cruise', 'stow', 'brake', 'drop', 'open'):
            return
        try:
            live = arm_ik.bin_estimate_clearance(current_q()) * 1000.0
            prev = current_record.get('live_clearance_mm')
            if prev is None or live < prev:
                current_record['live_clearance_mm'] = round(live, 1)
            planned = current_record.get('min_clearance_mm')
            if planned is not None:
                current_record['min_clearance_mm'] = round(min(planned, current_record['live_clearance_mm']), 1)
        except Exception:
            pass
        try:
            points = robot.getSelf().getContactPoints(True)
        except Exception:
            return
        translation, rotation = pose
        for point in points:
            wx, wy, wz = point.point
            if wz < 0.06:
                continue
            node = robot.getFromId(point.node_id)
            label = ''
            if node is not None:
                defn = node.getDef() or ''
                typ = node.getTypeName() or ''
                name_field = node.getField('name')
                name = name_field.getSFString() if name_field is not None else ''
                label = (defn + ' ' + typ + ' ' + name).strip()
            upper = label.upper()
            armish = any(
                token in upper
                for token in ('S2_', 'S3_', 'S4_', 'S5_', 'GRIP', 'TIP', 'P07', 'P08', 'P09', 'P10', 'P11', 'P12', 'PINCE', 'BEC', 'L2_')
            )
            lx, ly, lz = world_to_robot(wx, wy, wz, translation, rotation)
            in_bin = -0.50 <= lx <= 0.15 and -0.25 <= ly <= 0.25 and 0.12 <= lz <= 0.42
            on_bin_floor = in_bin and lz <= 0.20
            if on_bin_floor:
                continue
            near_maize = abs(ly) > 0.28 and wz > 0.12
            # Le repos dans le bac ou le contact adventice/plancher n'est pas un heurt de trajectoire.
            if armish or (in_bin and state in ('approach', 'descend', 'grip', 'lift', 'retract')) or near_maize:
                current_record['contact'] = True
                current_record['contact_info'] = {
                    'label': label,
                    'world_mm': [round(v * 1000.0, 1) for v in (wx, wy, wz)],
                    'robot_mm': [round(v * 1000.0, 1) for v in (lx, ly, lz)],
                    'state': state,
                }
                return

    def track_carried(pose):
        if carried is None or attach is None:
            return
        tip = get_tip()
        if tip is None:
            return
        tpos = tip.getPosition()
        tR = tip.getOrientation()
        wx, wy, wz = robot_to_world(attach['rel'][0], attach['rel'][1], attach['rel'][2], tpos, tR)
        carried['node'].getField('translation').setSFVec3f([wx, wy, wz])
        world_R = _mat_mul(tR, attach['rel_R'])
        carried['node'].getField('rotation').setSFRotation(_mat_to_axis_angle(world_R))

    def attach_to_tip():
        nonlocal attach
        tip = get_tip()
        if tip is None or carried is None:
            attach = None
            return
        tpos = tip.getPosition()
        tR = tip.getOrientation()
        wpos = carried['node'].getPosition()
        rel = world_to_robot(wpos[0], wpos[1], wpos[2], tpos, tR)
        wR = carried['node'].getOrientation()
        rel_R = _mat_mul(_mat_T(tR), wR)
        attach = {'rel': rel, 'rel_R': rel_R}

    def place_in_bin_opening(node, pose):
        # Lâche dans l'ouverture, 70 mm au-dessus du plancher (pas le tas park()).
        # Une chute libre de 18 cm depuis le bec transperce le plancher de 5 mm (tige Ø 3-5 mm).
        n = len(parked)
        lx = -0.180 + (n % 3 - 1) * 0.07
        ly = ((n // 3) % 3 - 1) * 0.07
        lz = 0.185
        wx, wy, wz = robot_to_world(lx, ly, lz, pose[0], pose[1])
        node.getField('translation').setSFVec3f([wx, wy, wz])
        node.getField('rotation').setSFRotation([0.0, 0.0, 1.0, 0.0])
        return [lx, ly, lz]

    def detach_and_drop(pose):
        nonlocal attach
        if carried is None:
            attach = None
            return False
        attach = None
        place_in_bin_opening(carried['node'], pose)
        return enable_weed_physics(carried['node'])

    def park(weed, pose):
        # Conservé pour un arrêt d'urgence : on lâche sur place, sans téléporter dans le bac.
        enable_weed_physics(weed['node'])
        if weed not in parked:
            parked.append(weed)

    def write_log(record):
        pick_log.append(record)
        line = json.dumps(record, ensure_ascii=False)
        print("RESULTAT " + line, flush=True)
        if log_path:
            with open(log_path, 'a', encoding='utf-8') as handle:
                handle.write(line + "\n")

    def tip_error_mm(stem_world):
        tip = get_tip()
        if tip is None:
            return None
        p = tip.getPosition()
        target = (stem_world[0], stem_world[1], stem_world[2] + GRASP_HEIGHT)
        err = math.sqrt((p[0] - target[0]) ** 2 + (p[1] - target[1]) ** 2 + (p[2] - target[2]) ** 2)
        return {
            'tcp': [round(v * 1000.0, 2) for v in p],
            'target': [round(v * 1000.0, 2) for v in target],
            'error_mm': round(err * 1000.0, 2),
            'dX': round((p[0] - target[0]) * 1000.0, 2),
            'dY': round((p[1] - target[1]) * 1000.0, 2),
            'dZ': round((p[2] - target[2]) * 1000.0, 2),
        }

    def set_view(px, py, pz, tx, ty, tz):
        # Même convention que captures_simulation/capture_sim.py (déjà validée sur cette parcelle).
        if view_node is None:
            return
        eye = [px, py, pz]
        tgt = [tx, ty, tz]
        x = [tgt[i] - eye[i] for i in range(3)]
        n = math.sqrt(sum(c * c for c in x)) or 1.0
        x = [c / n for c in x]
        y = [-x[1], x[0], 0.0]
        n = math.hypot(y[0], y[1])
        if n < 1e-8:
            y = [0.0, 1.0, 0.0]
        else:
            y = [c / n for c in y]
        z = [
            x[1] * y[2] - x[2] * y[1],
            x[2] * y[0] - x[0] * y[2],
            x[0] * y[1] - x[1] * y[0],
        ]
        m = [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]]
        a = math.acos(max(-1.0, min(1.0, (m[0][0] + m[1][1] + m[2][2] - 1) / 2)))
        s = 2 * math.sin(a) if abs(math.sin(a)) > 1e-8 else 1.0
        ax = [(m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s]
        view_node.getField('position').setSFVec3f(eye)
        view_node.getField('orientation').setSFRotation(ax + [a])

    pending_top = [None]

    def update_capture(pose, force_still=None):
        nonlocal capture_i, first_grasp_shot, first_release_shot
        if not capture_dir:
            return
        if pending_top[0] is not None:
            # La vue zénithale a été posée au pas précédent : elle est rendue maintenant.
            try:
                robot.exportImage(pending_top[0], 80)
            except Exception as exc:
                print("exportImage : %s" % exc, flush=True)
            pending_top[0] = None
        translation = pose[0]
        cap_mode = os.environ.get('AGRIBOT_CAPTURE_MODE', '')
        mode = 'follow'
        look = (translation[0] + 0.7, translation[1] + 0.05, 0.22)
        cam = (translation[0] - 2.5, translation[1] - 2.2, 1.85)
        heading = heading_of(pose[1])
        if cap_mode == 'mission' and mission is not None:
            # Caméra suiveuse derrière le robot, selon le cap.
            ch, sh = math.cos(heading), math.sin(heading)
            cam = (translation[0] - 2.6 * ch, translation[1] - 2.6 * sh, 1.70)
            look = (translation[0] + 0.8 * ch, translation[1] + 0.8 * sh, 0.20)
        if cap_mode == 'mission' and 'still_depart.png' not in stills_done and translation[0] > -6.4:
            mode = 'depart'
            cam = (-5.2, -3.4, 2.4)
            look = (-6.2, 0.0, 0.2)
            force_still = force_still or 'still_depart.png'
        if 'still_vue_generale.png' not in stills_done:
            mode = 'overview'
            cam = (-14.5, -12.5, 11.5)
            look = (-0.9, 0.0, 0.0)
            force_still = force_still or 'still_vue_generale.png'
        elif state == 'cruise' and 'still_allee_basse.png' not in stills_done and translation[0] > -4.0:
            mode = 'alley_low'
            # Vue basse depuis l'arrière-côté : robot dans l'allée de 70 cm, buttes de part et d'autre.
            cam = (translation[0] - 1.5, translation[1] - 0.55, 0.48)
            look = (translation[0] + 0.7, translation[1] + 0.05, 0.10)
            force_still = force_still or 'still_allee_basse.png'
        if state in ('descend', 'grip') and not first_grasp_shot:
            mode = 'grasp'
        if state in ('release_pose', 'open', 'drop'):
            mode = 'release'
        tip = get_tip()
        tip_p = tip.getPosition() if tip is not None else look
        if mode == 'grasp':
            cam = (tip_p[0] - 0.28, tip_p[1] - 0.38, tip_p[2] + 0.28)
            look = (tip_p[0] + 0.02, tip_p[1] + 0.04, tip_p[2] - 0.02)
        elif mode == 'release':
            # Au-dessus de l'ouverture du bac.
            bx, by, bz = robot_to_world(-0.18, -0.05, 0.42, pose[0], pose[1])
            cam = (bx - 0.55, by - 0.55, bz + 0.35)
            look = (bx, by, bz)
        set_view(cam[0], cam[1], cam[2], look[0], look[1], look[2])
        # Suivi : 1 image / 64 pas (~2 s de sim). Gros plan du 1er cycle : 1 / 4 pas.
        # Mission : 1 couple suivi+zenithal / 48 pas (~1,5 s) pour une vidéo accélérée < 60 s.
        closeup = mode in ('grasp', 'release') and not (
            (mode == 'grasp' and first_grasp_shot) or (mode == 'release' and first_release_shot)
        )
        period = 48 if cap_mode == 'mission' else (4 if closeup else 64)
        if capture_i % period == 0:
            if cap_mode == 'mission':
                idx = capture_i // period
                follow = os.path.join(capture_dir, 'frames', 'follow_%05d.png' % idx)
                top = os.path.join(capture_dir, 'frames', 'top_%05d.png' % idx)
                try:
                    robot.exportImage(follow, 80)
                    set_view(0.0, 0.0, 16.5, 0.0, 0.0, 0.0)
                    pending_top[0] = top
                except Exception as exc:
                    print("exportImage : %s" % exc, flush=True)
            else:
                frame = os.path.join(capture_dir, 'frames', 'f_%05d.png' % (capture_i // 2))
                try:
                    robot.exportImage(frame, 80)
                except Exception as exc:
                    print("exportImage : %s" % exc, flush=True)
        if force_still and force_still not in stills_done:
            path = os.path.join(capture_dir, force_still)
            try:
                robot.exportImage(path, 90)
                stills_done.add(force_still)
                print("Still %s" % path, flush=True)
            except Exception as exc:
                print("still : %s" % exc, flush=True)
        if mode == 'grasp' and not first_grasp_shot and state == 'grip' and hold > 4:
            first_grasp_shot = True
        if mode == 'release' and not first_release_shot and state == 'open':
            first_release_shot = True
        capture_i += 1

    def choose_target(pose, image, allowed=None):
        translation, rotation = pose
        best = None
        best_x = 1e9
        left_green = camera_sees_side(camera, image, True)
        right_green = camera_sees_side(camera, image, False)
        for weed in weeds:
            if weed['skip'] or weed in parked or weed is carried:
                continue
            name = weed['node'].getField('name').getSFString()
            if allowed is not None and name not in allowed:
                continue
            position = weed['node'].getPosition()
            x_rel, y_rel, _z_rel = world_to_robot(
                position[0], position[1], position[2], translation, rotation
            )
            if x_rel < -0.05 or x_rel > 3.0 or abs(y_rel) < 0.25 or abs(y_rel) > 0.90:
                continue
            on_left = y_rel > 0.0
            if not weed['seen'] and (left_green if on_left else right_green):
                weed['seen'] = True
            if not weed['seen'] and camera_sees_weed(camera, image, x_rel, y_rel):
                weed['seen'] = True
            # Brins trop fins : près du robot, la position de la touffe sur le rang suffit.
            if not weed['seen'] and x_rel < 1.6:
                weed['seen'] = True
            # Mission étape 2 : positions connues autorisées (la vision vient à l'étape 3).
            if mission is not None and not weed['seen']:
                weed['seen'] = True
            if not weed['seen']:
                continue
            if x_rel < best_x:
                best_x = x_rel
                best = weed
        return best

    while robot.step(time_step) != -1:
        keys = pressed_keys(keyboard)
        if not pad_checked:
            pad_checked = True
            try:
                if joystick.isConnected():
                    pad_reader = GamepadReader(joystick, debug=pad_debug)
                print(GamepadReader(joystick, debug=pad_debug).describe() if pad_reader is None else pad_reader.describe(), flush=True)
            except Exception as exc:  # la manette ne doit jamais bloquer le clavier
                pad_reader = None
                print(f"Manette ignorée ({exc}) : clavier seul.", flush=True)
            if pad_reader is not None:
                print("Manette : L1 roues/bras, R1 maintenu = homme mort, Rond = arrêt d'urgence "
                      "(réarmer : PS ou Share), Triangle = pose repos (bras) / attente (roues).", flush=True)
        pad_out = None
        if pad_reader is not None:
            pad_axes, pad_buttons, _raw_b, _raw_a = pad_reader.read()
            pad_out = pad.step(dt, pad_axes, pad_buttons, {j['name']: j['target'] for j in joint_list})
            for event in pad_out.events:
                print("[manette] " + event, flush=True)
            if pad_out.stop_auto and auto:
                auto = False
                print("Désherbage auto arrêté (manette).", flush=True)
                if carried is not None:
                    park(carried, robot_pose(robot))
                    carried = None
            if pad_out.estop_now:
                left_speed = right_speed = 0.0
        p_down = (ord('P') in keys) or (ord('p') in keys)
        if p_down and not p_was and pad.estop and not auto:
            print("Arrêt d'urgence actif : réarmer (PS ou Share) avant le mode auto.", flush=True)
        elif p_down and not p_was:
            auto = not auto
            if auto:
                state = 'stow'
                target = None
                grasp = None
                hold = 0
                announced_end = False
                set_goal(0.0, 0.0, 0.0, 0.0, 0.0)
                print("Désherbage auto activé.", flush=True)
            else:
                print("Désherbage auto arrêté.", flush=True)
                if carried is not None:
                    park(carried, robot_pose(robot))
                    carried = None
        p_was = p_down

        pose = robot_pose(robot)
        image = None
        if camera is not None and os.environ.get('AGRIBOT_FAST') != '1':
            try:
                image = camera.getImage()
            except Exception:
                image = None
        if mission is not None:
            mission.update_sensors(dt, wheel_sensors, imu, (None if os.environ.get('AGRIBOT_NO_LIDAR') == '1' else lidar), pose, row_ds=row_ds)
            mission.watch_contacts(robot, pose, state)
            # Stills mission : virage en fourrière, accostage.
            if capture_dir:
                if mission.phase in ('uturn', 'lane_change', 'reverse_to_rear') and 'still_virage.png' not in stills_done:
                    update_capture(pose, force_still='still_virage.png')
                if mission.phase in ('dock_align', 'dock_spin', 'done') and 'still_dock.png' not in stills_done:
                    update_capture(pose, force_still='still_dock.png')

        forward = 0.0
        turn = 0.0
        if not auto:
            stopped = (not keys) or (32 in keys) or (pad_out is not None and pad_out.block_drive)
            if not stopped:
                if Keyboard.UP in keys or ord('W') in keys or ord('w') in keys:
                    forward += 1.0
                if Keyboard.DOWN in keys or ord('S') in keys or ord('s') in keys:
                    forward -= 1.0
                if Keyboard.LEFT in keys or ord('A') in keys or ord('a') in keys:
                    turn += 1.0
                if Keyboard.RIGHT in keys or ord('D') in keys or ord('d') in keys:
                    turn -= 1.0
            left_target = clamp(forward * MAX_WHEEL - turn * TURN, -MAX_WHEEL, MAX_WHEEL)
            right_target = clamp(forward * MAX_WHEEL + turn * TURN, -MAX_WHEEL, MAX_WHEEL)
            if pad_out is not None and pad_out.drive is not None:
                left_target = pad_out.drive[0] * MAX_WHEEL
                right_target = pad_out.drive[1] * MAX_WHEEL
            if keys and not (pad_out is not None and pad_out.block_arm):
                for joint in joint_list:
                    if joint['up'][0] in keys or joint['up'][1] in keys:
                        joint['target'] += joint_step
                    if joint['down'][0] in keys or joint['down'][1] in keys:
                        joint['target'] -= joint_step
                    joint['target'] = clamp(joint['target'], joint['min'], joint['max'])
                    joint['goal'] = joint['target']
            if pad_out is not None:
                for name, value in pad_out.joint_targets.items():
                    if name in joints:
                        joints[name]['target'] = value
                        joints[name]['goal'] = value
        else:
            track_carried(pose)
            translation, rotation = pose
            update_live_metrics(pose)
            if state == 'lift' and hold == 5:
                update_capture(pose, force_still='still_tirage.png')
            elif state == 'cruise' and translation[0] > -3.5 and translation[0] < 3.0 and 'still_allee.png' not in stills_done:
                update_capture(pose, force_still='still_allee.png')
            else:
                update_capture(pose)
            if announced_end and state == 'cruise':
                hold += 1
                if hold > 40:
                    if capture_dir:
                        update_capture(pose, force_still='still_fin.png')
                        try:
                            robot.movieStopRecording()
                        except Exception:
                            pass
                    print("Fin de simulation.", flush=True)
                    robot.simulationQuit(0)
                    continue
            time_limit = 3600.0 if mission is not None else 900.0
            if robot.getTime() > time_limit:
                print("Timeout %.0f s, arrêt." % time_limit, flush=True)
                if mission is not None:
                    mission.t_end = robot.getTime()
                    mission.write_report(pick_log)
                    mission.close()
                if log_path and pick_log:
                    summary = os.path.splitext(log_path)[0] + '_summary.json'
                    with open(summary, 'w', encoding='utf-8') as handle:
                        json.dump(pick_log, handle, indent=2, ensure_ascii=False)
                try:
                    robot.movieStopRecording()
                except Exception:
                    pass
                robot.simulationQuit(1)
                continue
            heading = heading_of(rotation)
            lane = lane_y
            speed = 0.0
            steer = 0.0
            mission_wheels = None

            if state == 'cruise' and mission is not None:
                def _choose(pose_, allowed):
                    return choose_target(pose_, image, allowed=allowed)
                action = mission.on_cruise(
                    pose, parked, target, _choose, GRASP_X0, GRASP_X1, world_to_robot
                )
                if action.get('target') is not None:
                    target = action['target']
                if action.get('brake') is not None:
                    target = action['brake']
                    speed = 0.0
                    state = 'brake'
                    hold = 0
                    mission_wheels = (0.0, 0.0)
                elif action.get('done') is not None:
                    mission.write_report(pick_log)
                    mission.close()
                    if capture_dir:
                        update_capture(pose, force_still='still_dock.png')
                    print("BILAN_MISSION %d/32 adventices enlevées, durée %s s, dock %s." % (
                        mission.report.get('weeds_removed', 0) if mission.report else 0,
                        mission.report.get('mission_time_s') if mission.report else '?',
                        mission.report.get('dock_error') if mission.report else {},
                    ), flush=True)
                    try:
                        robot.movieStopRecording()
                    except Exception:
                        pass
                    robot.simulationQuit(0)
                    continue
                else:
                    mission_wheels = action.get('wheels', (0.0, 0.0))
                    speed = mission.speed_hint
            elif state == 'cruise':
                if translation[0] > row_end_x:
                    if not announced_end:
                        print("Fin du rang.", flush=True)
                        announced_end = True
                        if pick_log:
                            ok = sum(1 for r in pick_log if r.get('landed_in_bin') and r.get('tcp_error_mm', 99) <= 5.0 and r.get('min_clearance_mm', 0) >= 8.6 and not r.get('contact'))
                            print("BILAN %d/%d succès (erreur≤5 mm, jeu≥8,6 mm, dans le bac, sans contact)." % (ok, len(pick_log)), flush=True)
                        if log_path:
                            summary = os.path.splitext(log_path)[0] + '_summary.json'
                            with open(summary, 'w', encoding='utf-8') as handle:
                                json.dump(pick_log, handle, indent=2, ensure_ascii=False)
                else:
                    if target is None or target['skip'] or target in parked:
                        target = choose_target(pose, image)
                    if target is not None:
                        position = target['node'].getPosition()
                        x_rel, y_rel, _z_rel = world_to_robot(
                            position[0], position[1], position[2], translation, rotation
                        )
                        in_window = GRASP_X0 <= x_rel <= GRASP_X1
                        in_alley = abs(translation[1] - lane_y) < 0.1
                        if in_window and in_alley:
                            speed = 0.0
                            state = 'brake'
                            hold = 0
                        elif x_rel < GRASP_X0:
                            target['skip'] = True
                            target = None
                            speed = CRUISE
                        else:
                            speed = 1.2 if x_rel < 0.55 else CRUISE
                    else:
                        speed = CRUISE
            elif state == 'brake':
                speed = 0.0
                hold += 1
                if target is None:
                    state = 'cruise'
                elif (abs(left_speed) < 0.2 and abs(right_speed) < 0.2) or hold > 25:
                    position = target['node'].getPosition()
                    x_rel, y_rel, z_rel = world_to_robot(
                        position[0], position[1], position[2], translation, rotation
                    )
                    current_q = (
                        joints['S1_lacet']['target'],
                        joints['S2_epaule']['target'],
                        joints['S3_coude']['target'],
                        joints['S4_poignet']['target'],
                    )
                    plan = arm_ik.plan_pick(x_rel, y_rel, z_rel, current_q)
                    if plan is None:
                        target['skip'] = True
                        name = target['node'].getField('name').getSFString()
                        write_log({
                            'name': name,
                            'skipped': True,
                            'reason': 'aucun chemin W0-W5 à jeu ≥ 8,6 mm',
                            'x_rel_mm': round(x_rel * 1000.0, 1),
                            'y_rel_mm': round(y_rel * 1000.0, 1),
                            'tcp_error_mm': None,
                            'min_clearance_mm': None,
                            'contact': False,
                            'landed_in_bin': False,
                        })
                        target = None
                        state = 'cruise'
                        print("Adventice ignorée (pas de trajectoire assez dégagée).", flush=True)
                    else:
                        side_name = "gauche" if y_rel > 0.0 else "droite"
                        print(
                            "Arrachage %s %s, along %.3f m, jeu min %.1f mm, miss %.2f mm."
                            % (
                                side_name,
                                target['node'].getField('name').getSFString(),
                                plan['along'],
                                plan['clear'] * 1000.0,
                                plan['miss'] * 1000.0,
                            ),
                            flush=True,
                        )
                        current_record = {
                            'name': target['node'].getField('name').getSFString(),
                            'side': side_name,
                            'x_rel_mm': round(x_rel * 1000.0, 1),
                            'y_rel_mm': round(y_rel * 1000.0, 1),
                            'min_clearance_mm': round(plan['clear'] * 1000.0, 1),
                            'plan_miss_mm': round(plan['miss'] * 1000.0, 2),
                            'tcp_error_mm': None,
                            'contact': False,
                            'landed_in_bin': False,
                            'attach': 'tcp_frame',
                        }
                        step_index = 0
                        name, q, s5 = plan['steps'][0]
                        set_goal(q[0], q[1], q[2], q[3], s5)
                        state = name
                        hold = 0
            elif state == 'drop':
                speed = 0.0
                drop_wait += 1
                pose_now = pose
                landed = (
                    carried is not None
                    and drop_wait > 30
                    and weed_in_bin(carried['node'], pose_now)
                )
                # Relance une pose dans l'ouverture si la tige a transpercé le plancher.
                if not landed and drop_wait == 50 and carried is not None:
                    place_in_bin_opening(carried['node'], pose_now)
                    enable_weed_physics(carried['node'])
                if landed or drop_wait > 90:
                    if current_record is not None:
                        current_record['landed_in_bin'] = bool(landed)
                        current_record['drop_wait_steps'] = drop_wait
                        if carried is not None:
                            wp = carried['node'].getPosition()
                            current_record['final_mm'] = [round(v * 1000.0, 1) for v in wp]
                        write_log(current_record)
                    if carried is not None and carried not in parked:
                        parked.append(carried)
                    if carried is not None and os.environ.get('AGRIBOT_DROP_REMOVE', '1') == '1':
                        try:
                            carried['node'].getField('physics').removeSF()
                        except Exception as exc:
                            print("removeSF %s" % exc, flush=True)
                        carried['node'].getField('translation').setSFVec3f([30.0 + len(parked), 30.0, 0.5])
                    carried = None
                    attach = None
                    target = None
                    plan = None
                    current_record = None
                    drop_wait = 0
                    set_goal(0.0, 0.0, 0.0, 0.0, 0.0)
                    state = 'stow'
                    hold = 0
            elif plan is not None and state in {step[0] for step in plan['steps']}:
                speed = 0.0
                if arrived():
                    hold += 1
                else:
                    hold = 0
                settle = 20 if state in ('descend', 'grip', 'release_pose', 'open') else 8
                if hold > settle:
                    hold = 0
                    if state == 'descend' and current_record is not None and target is not None:
                        err = tip_error_mm(target['node'].getPosition())
                        if err:
                            current_record.update(err)
                            current_record['tcp_error_mm'] = err['error_mm']
                            print(
                                "TCP vs tige : erreur %.2f mm (dX=%+.1f dY=%+.1f dZ=%+.1f)."
                                % (err['error_mm'], err['dX'], err['dY'], err['dZ']),
                                flush=True,
                            )
                        update_capture(pose, force_still='still_saisie.png')
                    if state == 'grip':
                        carried = target
                        attach_to_tip()
                        if mission is not None and target is not None:
                            try:
                                wname = target['node'].getField('name').getSFString()
                            except Exception:
                                wname = None
                            if wname:
                                mission.snap_from_pick(wname, grasp_x=GRASP_X)
                    if state == 'open':
                        detach_and_drop(pose)
                        drop_wait = 0
                        state = 'drop'
                        update_capture(pose, force_still='still_relachement.png')
                    else:
                        # Prochain jalon du plan.
                        names = [s[0] for s in plan['steps']]
                        try:
                            idx = names.index(state, step_index)
                        except ValueError:
                            idx = step_index
                        if idx + 1 < len(plan['steps']):
                            step_index = idx + 1
                            name, q, s5 = plan['steps'][step_index]
                            set_goal(q[0], q[1], q[2], q[3], s5)
                            state = name
                        else:
                            set_goal(0.0, 0.0, 0.0, 0.0, 0.0)
                            state = 'stow'
            elif state == 'stow':
                speed = 0.0
                if arrived() or hold > 40:
                    hold = 0
                    state = 'cruise'
                else:
                    hold += 1

            if mission_wheels is not None:
                left_target = clamp(mission_wheels[0], -MAX_WHEEL, MAX_WHEEL)
                right_target = clamp(mission_wheels[1], -MAX_WHEEL, MAX_WHEEL)
                if mission is not None and getattr(mission, 'hard_stop', False):
                    left_speed = 0.0
                    right_speed = 0.0
                    left_target = 0.0
                    right_target = 0.0
                elif abs(left_target - right_target) > 0.25:
                    # Virage : appliquer le différentiel tout de suite (pas de rampe).
                    left_speed = left_target
                    right_speed = right_target
            else:
                y_error = lane - translation[1]
                steer = clamp(3.2 * y_error - 2.0 * heading, -1.2, 1.2)
                if state != 'cruise' or speed == 0.0:
                    steer = 0.0
                left_target = clamp(speed - steer, -MAX_WHEEL, MAX_WHEEL)
                right_target = clamp(speed + steer, -MAX_WHEEL, MAX_WHEEL)
            for joint in joint_list:
                joint['target'] = approach(joint['target'], joint['goal'], joint_step)

        left_speed = approach(left_speed, left_target, max_step)
        if auto and robot.getTime() >= next_report:
            next_report += 2.0
            pos = robot_pose(robot)[0]
            name = current_record['name'] if current_record else (target['node'].getField('name').getSFString() if target else '-')
            extra = ""
            if mission is not None:
                extra = " phase=%s pass=%s lidar=%s" % (
                    mission.phase,
                    mission.current_pass()['id'] if mission.current_pass() else '-',
                    'LOCK' if mission.lidar.lock else '-',
                )
            print(
                "AUTO t=%.1f state=%s x=%+.2f y=%+.2f cible=%s hold=%d picks=%d roues=%+.2f,%+.2f%s"
                % (robot.getTime(), state, pos[0], pos[1], name, hold, len(pick_log), left_target, right_target, extra),
                flush=True,
            )
        elif replay_path and robot.getTime() >= next_report:
            next_report += 0.5
            measured = " ".join(f"{n}={sensors[n].getValue():+.3f}" for n in sensors)
            wanted = " ".join(f"{j['name']}={j['target']:+.3f}" for j in joint_list)
            pos = robot_pose(robot)[0]
            print(f"MANETTE_ETAT t={robot.getTime():.2f} mode={pad.mode} au={int(pad.estop)} auto={int(auto)} "
                  f"roues={left_target:+.2f},{right_target:+.2f} x={pos[0]:+.3f} y={pos[1]:+.3f} "
                  f"cibles[{wanted}] mesures[{measured}]", flush=True)
        right_speed = approach(right_speed, right_target, max_step)
        for motor in left_motors:
            motor.setVelocity(left_speed)
        for motor in right_motors:
            motor.setVelocity(right_speed)
        for joint in joint_list:
            joint['motor'].setPosition(joint['target'])


if __name__ == '__main__':
    run_robot()
