import math


def pose_to_xy(pose):
    source = pose.pose if hasattr(pose, 'pose') else pose
    return (float(source.position.x), float(source.position.y))


def is_finite_xy(point):
    return math.isfinite(point[0]) and math.isfinite(point[1])


def distance_xy(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def remove_duplicate_points(points, min_distance):
    result = []
    for point in points:
        if not result or distance_xy(result[-1], point) >= min_distance:
            result.append(point)
    return result


def compute_polyline_length(points):
    return sum(distance_xy(a, b) for a, b in zip(points, points[1:]))


def validate_path(points, params):
    for point in points:
        if not is_finite_xy(point):
            return False, 'contains NaN or Inf'
    if len(points) < int(params.get('min_points', 2)):
        return False, 'path has fewer than 2 valid points'
    total = compute_polyline_length(points)
    if total < float(params.get('min_total_length', 1.0)):
        return False, 'total length too short'
    min_segment = float(params.get('min_segment_length', 0.0))
    max_segment = float(params.get('max_segment_length', 200.0))
    for a, b in zip(points, points[1:]):
        segment_length = distance_xy(a, b)
        if segment_length < min_segment:
            return False, 'segment too short'
        if segment_length > max_segment:
            return False, 'segment too long'
    return True, ''


def resample_polyline(points, resolution, keep_original_waypoints=True):
    if len(points) < 2:
        return points
    resolution = max(float(resolution), 0.01)
    samples = [points[0]]
    target = resolution
    segment_start_s = 0.0
    epsilon = 1e-9
    for a, b in zip(points, points[1:]):
        segment_len = distance_xy(a, b)
        if segment_len <= 0.0:
            continue
        segment_end_s = segment_start_s + segment_len
        while target < segment_end_s - epsilon:
            ratio = (target - segment_start_s) / segment_len
            samples.append((a[0] + (b[0] - a[0]) * ratio, a[1] + (b[1] - a[1]) * ratio))
            target += resolution
        if keep_original_waypoints and distance_xy(samples[-1], b) > 1e-6:
            samples.append(b)
        while target <= segment_end_s + epsilon:
            target += resolution
        segment_start_s = segment_end_s
    if distance_xy(samples[-1], points[-1]) > 1e-6:
        samples.append(points[-1])
    return samples


def compute_yaws(points):
    yaws = []
    for index, point in enumerate(points):
        if index < len(points) - 1:
            nxt = points[index + 1]
            yaws.append(math.atan2(nxt[1] - point[1], nxt[0] - point[0]))
        elif yaws:
            yaws.append(yaws[-1])
        else:
            yaws.append(0.0)
    return yaws


def compute_accumulated_s(points):
    values = [0.0]
    for a, b in zip(points, points[1:]):
        values.append(values[-1] + distance_xy(a, b))
    return values


def smooth_corners(points, params):
    if len(points) < 3:
        return points
    method = str(params.get('method', 'fillet'))
    if method != 'fillet':
        return points

    radius = max(0.0, float(params.get('radius', 1.2)))
    min_turn = math.radians(float(params.get('min_turn_angle_deg', 20.0)))
    max_turn = math.radians(float(params.get('max_turn_angle_deg', 140.0)))
    min_segment = float(params.get('min_segment_length', 2.0))
    arc_resolution = max(0.05, float(params.get('arc_resolution', 0.2)))
    max_cut_ratio = max(0.05, min(0.49, float(params.get('max_cut_ratio', 0.4))))
    if radius <= 0.0:
        return points

    result = [points[0]]
    for index in range(1, len(points) - 1):
        prev_pt = points[index - 1]
        curr = points[index]
        next_pt = points[index + 1]
        in_vec = (curr[0] - prev_pt[0], curr[1] - prev_pt[1])
        out_vec = (next_pt[0] - curr[0], next_pt[1] - curr[1])
        in_len = math.hypot(in_vec[0], in_vec[1])
        out_len = math.hypot(out_vec[0], out_vec[1])
        if in_len < min_segment or out_len < min_segment:
            result.append(curr)
            continue

        in_unit = (in_vec[0] / in_len, in_vec[1] / in_len)
        out_unit = (out_vec[0] / out_len, out_vec[1] / out_len)
        dot = max(-1.0, min(1.0, in_unit[0] * out_unit[0] + in_unit[1] * out_unit[1]))
        turn = math.acos(dot)
        if turn < min_turn or turn > max_turn:
            result.append(curr)
            continue

        cut = radius * math.tan(turn * 0.5)
        cut = min(cut, in_len * max_cut_ratio, out_len * max_cut_ratio)
        if cut <= 1e-6:
            result.append(curr)
            continue

        entry = (curr[0] - in_unit[0] * cut, curr[1] - in_unit[1] * cut)
        exit_pt = (curr[0] + out_unit[0] * cut, curr[1] + out_unit[1] * cut)
        if distance_xy(result[-1], entry) > 1e-6:
            result.append(entry)

        cross = in_unit[0] * out_unit[1] - in_unit[1] * out_unit[0]
        normal_sign = 1.0 if cross > 0.0 else -1.0
        normal = (-in_unit[1] * normal_sign, in_unit[0] * normal_sign)
        effective_radius = cut / max(math.tan(turn * 0.5), 1e-6)
        center = (entry[0] + normal[0] * effective_radius, entry[1] + normal[1] * effective_radius)
        start_angle = math.atan2(entry[1] - center[1], entry[0] - center[0])
        end_angle = math.atan2(exit_pt[1] - center[1], exit_pt[0] - center[0])
        delta = math.atan2(math.sin(end_angle - start_angle), math.cos(end_angle - start_angle))
        if normal_sign > 0.0 and delta < 0.0:
            delta += 2.0 * math.pi
        elif normal_sign < 0.0 and delta > 0.0:
            delta -= 2.0 * math.pi

        steps = max(2, int(abs(delta) * effective_radius / arc_resolution))
        for step in range(1, steps):
            angle = start_angle + delta * step / steps
            point = (center[0] + math.cos(angle) * effective_radius, center[1] + math.sin(angle) * effective_radius)
            if distance_xy(result[-1], point) > 1e-6:
                result.append(point)
        if distance_xy(result[-1], exit_pt) > 1e-6:
            result.append(exit_pt)

    if distance_xy(result[-1], points[-1]) > 1e-6:
        result.append(points[-1])
    return result


def compute_speed_limits(points, yaws, params):
    default_speed = float(params.get('default_speed', 0.5))
    min_speed = float(params.get('min_speed', 0.1))
    max_speed = float(params.get('max_speed', 0.8))
    max_lateral_accel = max(0.05, float(params.get('max_lateral_accel', 0.45)))
    corner_enabled = bool(params.get('corner_slowdown_enabled', True))
    default_speed = max(min_speed, min(max_speed, default_speed))
    limits = [default_speed for _ in points]
    corner_flags = [False for _ in points]
    if not corner_enabled or len(points) < 3:
        return limits, corner_flags

    for index in range(1, len(points) - 1):
        prev_yaw = yaws[index - 1]
        next_yaw = yaws[index]
        yaw_delta = abs(math.atan2(math.sin(next_yaw - prev_yaw), math.cos(next_yaw - prev_yaw)))
        if yaw_delta < math.radians(8.0):
            continue
        prev_len = distance_xy(points[index - 1], points[index])
        next_len = distance_xy(points[index], points[index + 1])
        arc_len = max(0.1, 0.5 * (prev_len + next_len))
        curvature = yaw_delta / arc_len
        speed = math.sqrt(max_lateral_accel / max(curvature, 1e-6))
        speed = max(min_speed, min(default_speed, speed))
        for neighbor in range(max(0, index - 3), min(len(points), index + 4)):
            limits[neighbor] = min(limits[neighbor], speed)
            corner_flags[neighbor] = True
    return limits, corner_flags
