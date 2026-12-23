import math


def deg_to_rad(deg):
    return math.radians(deg)


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(q):
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm <= 0.0:
        return float('nan')
    x = q.x / norm
    y = q.y / norm
    z = q.z / norm
    w = q.w / norm
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def heading_imu_to_enu_yaw(imu_msg):
    return quaternion_to_yaw(imu_msg.orientation)


def interpolate_path_by_s(path_points, target_s):
    if not path_points:
        return None
    if target_s <= path_points[0].s:
        return path_point_to_pose(path_points[0], 0)
    for index, (a, b) in enumerate(zip(path_points, path_points[1:])):
        if target_s <= b.s:
            span = max(b.s - a.s, 1e-9)
            ratio = (target_s - a.s) / span
            ax, ay, ayaw = path_point_xy_yaw(a)
            bx, by, byaw = path_point_xy_yaw(b)
            yaw_delta = normalize_angle(byaw - ayaw)
            return {
                'x': ax + (bx - ax) * ratio,
                'y': ay + (by - ay) * ratio,
                'yaw': normalize_angle(ayaw + yaw_delta * ratio),
                's': target_s,
                'index': index + 1,
                'speed_limit': b.speed_limit,
            }
    return path_point_to_pose(path_points[-1], len(path_points) - 1)


def path_point_xy_yaw(path_point):
    pose = path_point.pose
    return pose.position.x, pose.position.y, quaternion_to_yaw(pose.orientation)


def path_point_to_pose(path_point, index):
    x, y, yaw = path_point_xy_yaw(path_point)
    return {
        'x': x,
        'y': y,
        'yaw': yaw,
        's': path_point.s,
        'index': index,
        'speed_limit': path_point.speed_limit,
    }


def project_point_to_segment(px, py, ax, ay, bx, by):
    dx = bx - ax
    dy = by - ay
    denom = dx * dx + dy * dy
    ratio = 0.0 if denom <= 0.0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / denom))
    x = ax + ratio * dx
    y = ay + ratio * dy
    return x, y, ratio, math.hypot(px - x, py - y)


def project_pose_to_path_window(vehicle_xy, path_points, current_s, params):
    if len(path_points) < 2:
        return None
    backward = float(params.get('search_backward_distance', 0.5))
    forward = float(params.get('search_forward_distance', 5.0))
    min_s = current_s - backward
    max_s = current_s + forward
    best = None
    for index, (a, b) in enumerate(zip(path_points, path_points[1:])):
        if b.s < min_s or a.s > max_s:
            continue
        ax, ay, _ = path_point_xy_yaw(a)
        bx, by, _ = path_point_xy_yaw(b)
        px, py, ratio, distance = project_point_to_segment(vehicle_xy[0], vehicle_xy[1], ax, ay, bx, by)
        projected_s = a.s + max(0.0, min(1.0, ratio)) * max(b.s - a.s, 0.0)
        path_yaw = math.atan2(by - ay, bx - ax)
        candidate = {
            'x': px,
            'y': py,
            's': projected_s,
            'index': index,
            'distance': distance,
            'yaw': path_yaw,
        }
        if best is None or distance < best['distance']:
            best = candidate
    if best is not None:
        return best
    full_window = {'search_backward_distance': float('inf'), 'search_forward_distance': float('inf')}
    if math.isinf(backward) and math.isinf(forward):
        return None
    return project_pose_to_path_window(vehicle_xy, path_points, current_s, full_window)


def update_current_s(old_s, projected_s, max_s_jump, allow_reverse):
    candidate = projected_s if allow_reverse else max(old_s, projected_s)
    return min(candidate, old_s + max_s_jump)


def compute_cross_track_error(vehicle_xy, projection_xy, path_yaw):
    dx = vehicle_xy[0] - projection_xy[0]
    dy = vehicle_xy[1] - projection_xy[1]
    signed = -math.sin(path_yaw) * dx + math.cos(path_yaw) * dy
    return signed, abs(signed)


def compute_pure_pursuit_cmd(vehicle_pose, target_pose, lookahead, linear_speed):
    dx = target_pose['x'] - vehicle_pose['x']
    dy = target_pose['y'] - vehicle_pose['y']
    yaw = vehicle_pose['yaw']
    x_body = math.cos(yaw) * dx + math.sin(yaw) * dy
    y_body = -math.sin(yaw) * dx + math.cos(yaw) * dy
    lookahead = max(float(lookahead), 1e-6)
    curvature = 2.0 * y_body / (lookahead * lookahead)
    return linear_speed, linear_speed * curvature


def point_distance(a, b):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y'])
