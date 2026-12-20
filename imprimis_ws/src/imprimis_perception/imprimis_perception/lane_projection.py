
import math
import numpy as np
import rclpy
import tf2_ros
from cv_bridge import CvBridge
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from imprimis_perception import surface_tools as st



def scaled_intrinsics(k, info_width, info_height, mask_width, mask_height):
    """fx, fy, cx, cy of the camera for a mask that was resized from the CameraInfo resolution."""
    sx = mask_width / float(info_width)
    sy = mask_height / float(info_height)
    return k[0][0] * sx, k[1][1] * sy, k[0][2] * sx, k[1][2] * sy


def build_ground_lookup(intr, width, height, r_base_cam, t_base_cam, ground_z,
                        min_range=0.5, max_range=4.0, cell=0.01):
    
    fx, fy, cx, cy = intr
    gx = np.arange(t_base_cam[0] - max_range, t_base_cam[0] + max_range, cell)
    gy = np.arange(t_base_cam[1] - max_range, t_base_cam[1] + max_range, cell)
    X, Y = np.meshgrid(gx, gy)
    X, Y = X.ravel(), Y.ravel()
    reach = np.hypot(X - t_base_cam[0], Y - t_base_cam[1])
    near = (reach >= min_range) & (reach <= max_range)
    X, Y = X[near], Y[near]

    ground = np.stack([X, Y, np.full_like(X, ground_z)], axis=-1)
    p_cam = (ground - t_base_cam) @ r_base_cam        # r.T @ (p - t), row by row
    ahead = p_cam[:, 2] > 0.05
    p_cam, X, Y = p_cam[ahead], X[ahead], Y[ahead]
    u = np.round(fx * p_cam[:, 0] / p_cam[:, 2] + cx).astype(int)
    v = np.round(fy * p_cam[:, 1] / p_cam[:, 2] + cy).astype(int)
    inside = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return u[inside], v[inside], np.stack([X[inside], Y[inside]], axis=-1)


def mask_to_ground_xy(mask, u, v, xy):
    hits = mask[v, u] > 0
    return xy[hits]


def grid_bounds(xy, cell=0.05):
    x0 = math.floor(xy[:, 0].min() / cell) * cell
    x1 = math.ceil(xy[:, 0].max() / cell) * cell + cell
    half = math.ceil(np.abs(xy[:, 1]).max() / cell) * cell + cell
    return (x0, x1), half


def camera_height_and_pitch(r_base_cam, t_base_cam, ground_z):
    forward = r_base_cam[:, 2]
    return t_base_cam[2] - ground_z, math.degrees(math.asin(max(-1.0, min(1.0, -forward[2]))))


def rotation_and_translation(transform):
    # p_parent = r @ p_child + t
    t = transform.transform.translation
    q = transform.transform.rotation
    r = st.quat_to_matrix(q.x, q.y, q.z, q.w)
    return r, np.array([t.x, t.y, t.z])



def fit_ground_plane(points, iterations=150, distance_threshold=0.05, min_inlier_fraction=0.3):
    #basically draw a plane from three randomly selected points, and check how many points have less than the distance_threshold from that plane and use that to find the best plane
    n = len(points)
    if n < 50:
        return None
    rng = np.random.default_rng()
    sample = points[rng.choice(n, min(n, 2000),replace=False)]
    best_count, best_normal, best_d = 0, None, None
    for _ in range(iterations):
        p0, p1, p2 = sample[rng.choice(len(sample),3, replace=False)]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-6:
            continue
        normal = normal / norm
        d = -normal @ p0
        count = int((np.abs(sample @ normal + d) < distance_threshold).sum())
        if count > best_count:
            best_count, best_normal, best_d = count, normal, d

    if best_normal is None or best_count < min_inlier_fraction * len(sample):
        return None

    # refine with a least-squares fit over the inliers
    inliers = points[np.abs(points @ best_normal + best_d) < distance_threshold]
    centroid = inliers.mean(axis=0)
    _, _, vh = np.linalg.svd(inliers - centroid, full_matrices=False)
    normal = vh[-1]
    if normal[2] < 0:
        normal = -normal
    return normal, -normal @ centroid


def obstacle_cells(points_lidar, r_base_lidar, t_base_lidar, ground_z, obstacle_height=0.12, max_height=1.0,
                   plane_distance=0.05, cell=0.1):
    if len(points_lidar) == 0:
        return np.zeros((0, 3))
    points = points_lidar @ r_base_lidar.T + t_base_lidar
    plane = fit_ground_plane(points_lidar, distance_threshold=plane_distance)
    if plane is None or (r_base_lidar @ plane[0])[2] < 0.95:     # none found, or it is a wall: tilted over 18 deg
        height = points[:, 2] - ground_z
    else:
        height = points_lidar @ plane[0] + plane[1]
    keep = (height > obstacle_height) & (height <= max_height)
    if not keep.any():
        return np.zeros((0, 3))
    xy, height = points[keep, :2], height[keep]
    keys = np.floor(xy / cell).astype(int)
    order = np.argsort(-height)
    _, first = np.unique(keys[order], axis=0, return_index=True)
    idx = order[first]
    return np.column_stack([xy[idx], height[idx]])


def reject_near_obstacles(xy, obstacle_xy, radius=0.2):
    if len(xy) == 0 or len(obstacle_xy) == 0:
        return xy
    d2 = ((xy[:, None, :] - obstacle_xy[None, :, :]) ** 2).sum(axis=2)
    return xy[d2.min(axis=1) >= radius ** 2]


def reject_hidden(xy, camera_xy, camera_height, obstacles, cell=0.1):
    if len(xy) == 0 or len(obstacles) == 0:
        return xy
    d = xy - camera_xy
    r = np.hypot(d[:, 0], d[:, 1])
    bearing = np.arctan2(d[:, 1], d[:, 0])
    o = obstacles[:, :2] - camera_xy
    r_o = np.hypot(o[:, 0], o[:, 1])
    bearing_o = np.arctan2(o[:, 1], o[:, 0])
    h = np.minimum(obstacles[:, 2], 0.98 * camera_height)
    shadow_end = r_o * camera_height / (camera_height - h)
    half_width = np.arctan2(0.75 * cell, r_o)
    turn = np.abs((bearing[:, None] - bearing_o[None, :] + np.pi) % (2 * np.pi) - np.pi)
    hidden = (turn <= half_width) & (r[:, None] > r_o) & (r[:, None] <= shadow_end)
    return xy[~hidden.any(axis=1)]


def straight_runs(xy, min_length=0.6, tolerance=0.07, max_gap=0.15, min_fill=0.5, max_lines=12, iterations=150,
                  seed=0, attach=0.08):
    """Only the points on lines that have a straight run at least min_length long. Lane tape is metres of
    line; paver joints and scattered bright bricks make short zig-zag chains that fail this. Greedy RANSAC:
    take the line with the most points within tolerance, split its points into runs at gaps over max_gap, keep
    the runs that are long enough and at least min_fill full (points per 5 cm), and repeat on what is left.
    Then every point chained to a kept run through points at most attach apart is kept too, so the parts of a
    curved line that bend away from its straightest stretch are not lost."""
    xy = np.asarray(xy, float).reshape(-1, 2)
    if len(xy) < 6 or min_length <= 0:
        return xy if min_length <= 0 else xy[:0]
    rng = np.random.default_rng(seed)
    pool = np.ones(len(xy), bool)
    keep = np.zeros(len(xy), bool)
    for _ in range(max_lines):
        idx = np.nonzero(pool)[0]
        if len(idx) < 6:
            break
        p = xy[idx]
        pick = rng.integers(0, len(p), (iterations, 2))
        d = p[pick[:, 1]] - p[pick[:, 0]]
        length = np.linalg.norm(d, axis=1)
        ok = length > 0.2
        if not ok.any():
            break
        d, a = d[ok] / length[ok, None], p[pick[ok, 0]]
        normal = np.stack([-d[:, 1], d[:, 0]], axis=-1)
        inlier = np.abs(np.einsum('kij,kj->ki', p[None] - a[:, None], normal)) < tolerance
        best = inlier.sum(axis=1).argmax()
        if inlier[best].sum() < 6:
            break
        on_line = idx[inlier[best]]
        s = (xy[on_line] - a[best]) @ d[best]
        order = np.argsort(s)
        on_line, s = on_line[order], s[order]
        breaks = np.nonzero(np.diff(s) > max_gap)[0] + 1
        for run, sr in zip(np.split(on_line, breaks), np.split(s, breaks)):
            span = sr[-1] - sr[0]
            if span >= min_length and len(run) >= min_fill * span / 0.05:
                keep[run] = True
        pool[on_line] = False
    if attach > 0 and keep.any():
        near = ((xy[:, None, :] - xy[None, :, :]) ** 2).sum(axis=2) <= attach * attach
        while True:
            grown = keep | near[keep].any(axis=0)
            if (grown == keep).all():
                break
            keep = grown
    return xy[keep]


def view_wedge(xy, camera_xy, forward, half_fov, min_range, max_range):
    """Which ground points (base frame) lie inside the part of the camera's view that is cleared every frame."""
    d = np.asarray(xy, float).reshape(-1, 2) - camera_xy
    r = np.hypot(d[:, 0], d[:, 1])
    turn = np.abs((np.arctan2(d[:, 1], d[:, 0]) - forward + np.pi) % (2 * np.pi) - np.pi)
    return (r > min_range) & (r < max_range) & (turn < half_fov)


def clearing_arc(camera_xy, forward, half_fov, reach, obstacles_xy, cell=0.025, min_reach=1.45, margin=0.2,
                 obstacle_cell=0.1):
    """Ends of the clearing rays (base frame) fanned across the camera's view, close enough together that every
    cost map cell of size cell is crossed. A ray that passes within half an obstacle cell plus 0.1 m of a LiDAR
    obstacle stops margin short of it, so lanes hidden behind the obstacle are kept. Rays that would stop before
    min_reach, where the cost map starts clearing, are left out."""
    count = int(math.ceil(2 * half_fov * reach / (0.7 * cell))) + 1
    angles = np.linspace(-half_fov, half_fov, count)
    length = np.full(count, float(reach))
    if len(obstacles_xy):
        o = obstacles_xy - camera_xy
        r_o = np.hypot(o[:, 0], o[:, 1])
        bearing = np.arctan2(o[:, 1], o[:, 0]) - forward
        half = np.arctan2(obstacle_cell / 2 + 0.1, r_o)
        turn = np.abs((angles[:, None] - bearing[None, :] + np.pi) % (2 * np.pi) - np.pi)
        length = np.minimum(length, np.where(turn <= half[None, :], r_o[None, :] - margin, np.inf).min(axis=1))
    keep = length > min_reach
    angles, length = angles[keep], length[keep]
    return camera_xy + length[:, None] * np.stack([np.cos(forward + angles), np.sin(forward + angles)], axis=-1)


class Camera:
    def __init__(self, name):
        self.name = name
        self.info = None            # CameraInfo, the first one received
        self.mount = None           # (r, t) of the optical frame in the base frame
        self.frame_id = None
        self.lookup = None          # (u, v, xy, mask shape)
        self.reach = None           # m from the camera to the nearest and farthest ground in the lookup
        self.stamp = None           # seconds, of the newest mask
        self.lanes = np.zeros((0, 2))
        self.holes = np.zeros((0, 2))


class LaneProjection(Node):
    def __init__(self):
        super().__init__('lane_projection')

        self.declare_parameter('camera_names', ['d435i'])
        # {name} is replaced by each camera name
        self.declare_parameter('mask_topic_pattern', '/perception/{name}/lane_mask/compressed')
        self.declare_parameter('camera_info_topic_pattern', '/cameras/{name}/color/camera_info')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('ground_frame', 'base_footprint')  # the ground plane is z of this frame
        self.declare_parameter('output_height', 0.0)              # m above the ground the points are published at, see the docstring
        self.declare_parameter('min_range', 0.5)                  # m along the ground from the camera
        self.declare_parameter('max_range', 4.0)                  # beyond about 4 m one pixel covers too much ground
        self.declare_parameter('max_line_width', 0.45)            # wider white areas are not lane tape
        self.declare_parameter('max_camera_age', 0.5)             # s; another camera's points older than this are left out
        self.declare_parameter('detect_potholes', True)
        self.declare_parameter('lidar_topic', 'velodyne_points')
        self.declare_parameter('lidar_frame_id', 'velodyne')
        self.declare_parameter('ground_plane_distance', 0.05)   # RANSAC inlier threshold, meters
        self.declare_parameter('obstacle_height', 0.12)         # above the plane counts as an obstacle
        self.declare_parameter('obstacle_max_height', 1.0)      # higher returns (a ceiling) do not stand on the ground
        self.declare_parameter('obstacle_reject_radius', 0.2)   # veto lane points this close to one
        self.declare_parameter('ground_plane_range', 6.0)       # only fit the plane to points within this far, meters
        self.declare_parameter('lidar_min_range', 0.5)          # drop closer returns -- the sim LiDAR reports
                                                                  # degenerate (0,0,0) self-hits inside this radius
        self.declare_parameter('straight_min_length', 0.6)      # m; keep only straight runs this long, 0 = off
        self.declare_parameter('straight_tolerance', 0.07)      # m off the fitted line that still counts as on it
        self.declare_parameter('straight_attach', 0.08)         # m; also keep points chained to a run (curves), 0 = off
        # perception/lane_clear: ends of rays across each camera's view, for a clearing-only lane_layer source
        # (Lane2027 lane_clear), so lane cells the camera can see but no longer detects are wiped every frame
        self.declare_parameter('clear_view', True)
        self.declare_parameter('clear_min_range', 1.4)          # m from the camera; the lane_clear raytrace_min_range
        self.declare_parameter('clear_max_range', 3.5)          # m; detection is weakest further out
        self.declare_parameter('clear_cell', 0.025)             # m, the finest cost map using lane_clear
        self.declare_parameter('clear_persistence', 0.3)        # s; the lane_clear observation_persistence
        # lanes of the last memory_time seconds that are inside the cleared view, on perception/lane_memory, so a
        # frame that misses some tape does not wipe it; 0 = off
        self.declare_parameter('memory_time', 1.0)
        self.declare_parameter('odom_frame', 'odom')

        names = list(self.get_parameter('camera_names').value)
        mask_pattern = self.get_parameter('mask_topic_pattern').value
        info_pattern = self.get_parameter('camera_info_topic_pattern').value
        self.base_frame = self.get_parameter('base_frame').value
        self.ground_frame = self.get_parameter('ground_frame').value
        self.output_height = self.get_parameter('output_height').value
        self.min_range = self.get_parameter('min_range').value
        self.max_range = self.get_parameter('max_range').value
        self.max_line_width = self.get_parameter('max_line_width').value
        self.max_camera_age = self.get_parameter('max_camera_age').value
        self.detect_potholes = self.get_parameter('detect_potholes').value
        lidar_topic = self.get_parameter('lidar_topic').value
        self.lidar_frame_id = self.get_parameter('lidar_frame_id').value
        self.ground_plane_distance = self.get_parameter('ground_plane_distance').value
        self.obstacle_height = self.get_parameter('obstacle_height').value
        self.obstacle_max_height = self.get_parameter('obstacle_max_height').value
        self.obstacle_reject_radius = self.get_parameter('obstacle_reject_radius').value
        self.ground_plane_range = self.get_parameter('ground_plane_range').value
        self.lidar_min_range = self.get_parameter('lidar_min_range').value
        self.straight_min_length = self.get_parameter('straight_min_length').value
        self.straight_tolerance = self.get_parameter('straight_tolerance').value
        self.straight_attach = self.get_parameter('straight_attach').value
        self.clear_view = self.get_parameter('clear_view').value
        self.clear_min_range = self.get_parameter('clear_min_range').value
        self.clear_max_range = self.get_parameter('clear_max_range').value
        self.clear_cell = self.get_parameter('clear_cell').value
        self.clear_persistence = self.get_parameter('clear_persistence').value
        self.poses = []             # (stamp, x, y, yaw) in odom over the last clear_persistence
        self.memory_time = self.get_parameter('memory_time').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.memory = []            # (stamp, lane points in the odom frame) of recent frames

        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.static_tf = {}
        self.ground_z = None
        self.obstacles = np.zeros((0, 3))

        self.add_on_set_parameters_callback(self.parameter_callback)

        self.cameras = []
        for name in names:
            camera = Camera(name)
            self.cameras.append(camera)
            mask_topic = mask_pattern.format(name=name)
            info_topic = info_pattern.format(name=name)
            self.create_subscription(CameraInfo, info_topic, lambda m, c=camera: self.camera_info_cb(c, m), 1)
            self.create_subscription(CompressedImage, mask_topic, lambda m, c=camera: self.mask_cb(c, m), 1)
            self.get_logger().info(f'Camera {name}: waiting on {mask_topic} and {info_topic}')
        self.create_subscription(PointCloud2, lidar_topic, self.lidar_cb, 1)

        self.lane_pointcloud = self.create_publisher(PointCloud2, 'perception/lane_points', 1)
        self.pothole_pointcloud = self.create_publisher(PointCloud2, 'perception/pothole_points', 1)
        self.lane_clear_pointcloud = self.create_publisher(PointCloud2, 'perception/lane_clear', 1)
        # remembered lanes go out on their own topic, so lane_points stays this frame's detections only
        self.lane_memory_pointcloud = self.create_publisher(PointCloud2, 'perception/lane_memory', 1)

    def lookup_static(self, child):
        """(r, t) of a frame fixed to the robot, in the base frame, or None until TF has it. Cached."""
        if child in self.static_tf:
            return self.static_tf[child]
        try:
            transform = self.tf_buffer.lookup_transform(self.base_frame, child, Time())
        except tf2_ros.TransformException as ex:
            self.get_logger().info(f'Waiting on TF {self.base_frame} -> {child}: {ex}', throttle_duration_sec=5.0)
            return None
        self.static_tf[child] = rotation_and_translation(transform)
        return self.static_tf[child]

    def parameter_callback(self, params):
        for param in params:
            if param.name == 'detect_potholes':
                self.detect_potholes = param.value
        return SetParametersResult(successful=True)

    def camera_info_cb(self, camera, msg: CameraInfo):
        if camera.info is None:
            camera.info = msg

    def lidar_cb(self, msg: PointCloud2):
        mount = self.lookup_static(self.lidar_frame_id)
        if mount is None or not self.know_ground():
            return
        points = point_cloud2.read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=True)
        if len(points) == 0:
            return
        points = points[np.isfinite(points).all(axis=1)]
        r = np.linalg.norm(points, axis=1)
        points = points[(r > self.lidar_min_range) & (r < self.ground_plane_range)]
        self.obstacles = obstacle_cells(points, mount[0], mount[1], self.ground_z, self.obstacle_height,
                                        self.obstacle_max_height, self.ground_plane_distance)

    def know_ground(self):
        if self.ground_z is None:
            ground = self.lookup_static(self.ground_frame)
            if ground is None:
                return False
            self.ground_z = float(ground[1][2])
        return True

    def ready(self, camera, msg, mask):
        if camera.info is None:
            self.get_logger().info(f'Camera {camera.name}: waiting on CameraInfo', throttle_duration_sec=5.0)
            return False
        if not self.know_ground():
            return False
        if camera.mount is None or camera.frame_id != msg.header.frame_id:
            mount = self.lookup_static(msg.header.frame_id)
            if mount is None:
                return False
            camera.mount, camera.frame_id, camera.lookup = mount, msg.header.frame_id, None
            height, pitch = camera_height_and_pitch(mount[0], mount[1], self.ground_z)
            self.get_logger().info(f'Camera {camera.name}: {camera.frame_id} is {height:.3f} m above the ground, '
                                   f'looking {pitch:.1f} deg down')
        if camera.lookup is None or camera.lookup[3] != mask.shape:
            intr = scaled_intrinsics(np.array(camera.info.k).reshape(3, 3), camera.info.width, camera.info.height,
                                     mask.shape[1], mask.shape[0])
            u, v, xy = build_ground_lookup(intr, mask.shape[1], mask.shape[0], camera.mount[0], camera.mount[1],
                                           self.ground_z, self.min_range, self.max_range)
            camera.lookup = (u, v, xy, mask.shape)
            r = np.hypot(xy[:, 0] - camera.mount[1][0], xy[:, 1] - camera.mount[1][1])
            camera.reach = (float(np.percentile(r, 0.5)), float(r.max())) if len(r) else (0.0, 0.0)
            if self.clear_view and camera.reach[0] > self.clear_min_range + 0.1:
                self.get_logger().warn(f'Camera {camera.name} sees no ground closer than {camera.reach[0]:.2f} m, '
                                       f'but lane_clear clears from {self.clear_min_range:.2f} m')
        return True

    def lidar_veto(self, camera, xy):
        obstacles = self.obstacles
        xy = reject_near_obstacles(xy, obstacles[:, :2], self.obstacle_reject_radius)
        t = camera.mount[1]
        return reject_hidden(xy, t[:2], t[2] - self.ground_z, obstacles)

    def mask_cb(self, camera, msg: CompressedImage):
        mask = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='passthrough')
        if mask.ndim == 3:
            mask = mask[:, :, 0]
        if not self.ready(camera, msg, mask):
            return

        u, v, xy, _ = camera.lookup
        white = mask_to_ground_xy(mask, u, v, xy)
        camera.lanes = np.zeros((0, 2))
        camera.holes = np.zeros((0, 2))
        if len(white):
            x_range, half_width = grid_bounds(xy)
            lanes = st.thin_structures(white, cell=0.05, x_range=x_range, half_width=half_width,
                                       max_width=self.max_line_width)
            lanes = straight_runs(lanes, self.straight_min_length, self.straight_tolerance, attach=self.straight_attach)
            camera.lanes = self.lidar_veto(camera, lanes)
            if self.detect_potholes:
                discs = st.find_white_discs(white, cell=0.05, x_range=x_range, half_width=half_width)
                centers = np.array([[hx, hy] for hx, hy, _, _ in discs]).reshape(-1, 2)
                camera.holes = self.lidar_veto(camera, centers)
        camera.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

        # every camera with a recent enough mask contributes to one cloud
        fresh = [c for c in self.cameras
                 if c.stamp is not None and abs(camera.stamp - c.stamp) <= self.max_camera_age]
        lanes = np.concatenate([c.lanes for c in fresh])
        self.publish_point_cloud(self.lane_pointcloud, lanes, msg.header.stamp)
        if self.memory_time > 0:
            self.publish_point_cloud(self.lane_memory_pointcloud, self.remember(camera, msg.header.stamp),
                                     msg.header.stamp)
        if self.detect_potholes:
            self.publish_point_cloud(self.pothole_pointcloud, np.concatenate([c.holes for c in fresh]),
                                     msg.header.stamp)
        if self.clear_view and camera.info.k[0] > 0:
            forward, half_fov = self.view(camera)
            arc = clearing_arc(camera.mount[1][:2], forward, half_fov, min(self.clear_max_range, camera.reach[1]),
                               self.obstacles[:, :2], self.clear_cell, self.clear_min_range + 0.05,
                               self.obstacle_reject_radius)
            # in the camera's own frame, so the cost map starts each ray at the camera that sent it; lane_clear keeps
            # each cloud for a moment (observation_persistence), so every camera's view is cleared
            self.publish_point_cloud(self.lane_clear_pointcloud, arc, msg.header.stamp, camera)

    def view(self, camera):
        """Direction the camera looks along the ground (base frame) and the half width of its view, slightly
        narrowed so the cleared wedge stays inside the image."""
        r = camera.mount[0]
        fx = camera.info.k[0]
        return math.atan2(r[1, 2], r[0, 2]), 0.97 * math.atan(camera.info.width / 2.0 / fx)

    def base_in_odom(self, stamp):
        try:
            try:
                tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time.from_msg(stamp))
            except tf2_ros.ExtrapolationException:
                # odometry is often a few tens of ms behind the image; its newest pose is close enough
                tf = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame, Time())
        except tf2_ros.TransformException as ex:
            self.get_logger().info(f'Lane memory waiting on TF {self.odom_frame} -> {self.base_frame}: {ex}',
                                   throttle_duration_sec=5.0)
            return None
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x, tf.transform.translation.y, yaw

    def remember(self, camera, stamp):
        """Store this camera's lanes in the odom frame, and return the remembered lanes of the last memory_time
        seconds that are inside any camera's cleared view and not hidden by or on a LiDAR obstacle seen from that
        camera, in the base frame."""
        pose = self.base_in_odom(stamp)
        if pose is None:
            return np.zeros((0, 2))
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        now = stamp.sec + stamp.nanosec / 1e9
        # another camera's frame may be a little newer than this one, so keep newer entries, unless time jumped back
        self.memory = [(t, p) for t, p in self.memory if abs(now - t) <= self.memory_time]
        old = np.concatenate([p for _, p in self.memory] or [np.zeros((0, 2))])
        old = np.unique(np.round(old / 0.03), axis=0) * 0.03 - (x, y)     # the same tape is in many frames
        old = np.stack([c * old[:, 0] + s * old[:, 1], -s * old[:, 0] + c * old[:, 1]], axis=-1)
        lanes = camera.lanes
        self.memory.append((now, np.stack([x + c * lanes[:, 0] - s * lanes[:, 1],
                                           y + s * lanes[:, 0] + c * lanes[:, 1]], axis=-1)))
        # lane_clear clouds are kept clear_persistence, so the clearing also covers where the view was a moment
        # ago; widen the refreshed wedge by how far the robot has turned and moved since
        self.poses = [p for p in self.poses if abs(now - p[0]) <= self.clear_persistence] + [(now, x, y, yaw)]
        turned = max(abs((yaw - p[3] + math.pi) % (2 * math.pi) - math.pi) for p in self.poses)
        moved = max(math.hypot(x - p[1], y - p[2]) for p in self.poses)
        kept = [np.zeros((0, 2))]
        for cam in self.cameras:
            if cam.reach is None or cam.info.k[0] <= 0:
                continue
            forward, half_fov = self.view(cam)
            inside = view_wedge(old, cam.mount[1][:2], forward, half_fov + turned,
                                max(0.0, self.clear_min_range - moved),
                                min(self.clear_max_range, cam.reach[1]) + moved)
            kept.append(self.lidar_veto(cam, old[inside]))
            old = old[~inside]
        return np.concatenate(kept)

    def publish_point_cloud(self, publisher, xy, stamp, camera=None):
        points = np.zeros((len(xy), 3), np.float32)
        points[:, :2] = xy
        points[:, 2] = self.ground_z + self.output_height   # ground_z is known: no mask is used before it is
        header = Header()
        header.frame_id = self.base_frame
        if camera is not None:
            r, t = camera.mount
            points = ((points - t) @ r).astype(np.float32)
            header.frame_id = camera.frame_id
        header.stamp = stamp
        publisher.publish(point_cloud2.create_cloud_xyz32(header, points))


def main(args=None):
    rclpy.init(args=args)
    node = LaneProjection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
