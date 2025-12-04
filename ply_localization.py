#!/usr/bin/env python3
import socket
import struct
import threading
import time
import numpy as np
import open3d as o3d
import copy
<<<<<<< HEAD
=======
from scipy.spatial import cKDTree
>>>>>>> 037320af46886fac244ab501dea8caad2361a764

# =========================
# Config
# =========================
UDP_PORT = 6767
MAX_POINTS = 150_000
<<<<<<< HEAD
PLY_FILE = "Scan2.ply"

# INITIAL MANUAL GUESS DEFAULTS
# Adjust these if you know the map is roughly 10x too big/small
INITIAL_SCALE = 1.0  
MOVE_STEP = 0.5      # Meters per keypress
ROT_STEP = 5.0       # Degrees per keypress

# =========================
# LiDAR UDP receiver (Unchanged)
=======
UPDATE_RATE = 1.0 / 30.0
PLY_FILE = "Scan2.ply"

MIN_LIDAR_FOR_ALIGNMENT = 8000
SAMPLE_LIDAR = 3000
ICP_THRESHOLD_COARSE = 1.0
ICP_THRESHOLD_FINE = 0.15

# CRITICAL: Map scale correction
# If None, will auto-detect. If you know the scale, set it manually (e.g., 5.0, 10.0)
MAP_SCALE_FACTOR = 1.75  # Set to a number to override auto-detection
# Common values: 10.0 if map is in cm, 100.0 if in mm, 0.1 if map is 10x too big

# NEW: Point cloud management
CLEAR_BUFFER_EVERY = 2.0  # seconds - prevents motion distortion
MAX_POINT_AGE = 3.0       # seconds - remove old points

# NEW: Debug visualization
SAVE_DEBUG_CLOUDS = True  # Save failed alignment attempts
DEBUG_DIR = "debug_clouds"

# =========================
# Helper math functions
# =========================
def umeyama(src: np.ndarray, dst: np.ndarray, with_scaling=True):
    """Umeyama algorithm for similarity transform (scale + R + t)"""
    assert src.shape == dst.shape
    n, m = src.shape
    mean_src = src.mean(axis=0)
    mean_dst = dst.mean(axis=0)
    src_centered = src - mean_src
    dst_centered = dst - mean_dst
    cov = (dst_centered.T @ src_centered) / n
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(m)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[-1, -1] = -1
    R = U @ S @ Vt
    if with_scaling:
        var_src = (src_centered ** 2).sum() / n
        scale = np.trace(np.diag(D) @ S) / var_src
    else:
        scale = 1.0
    t = mean_dst - scale * (R @ mean_src)
    T = np.eye(m + 1)
    T[:m, :m] = scale * R
    T[:m, m] = t
    return T, scale, R, t


# =========================
# LiDAR UDP receiver
>>>>>>> 037320af46886fac244ab501dea8caad2361a764
# =========================
class LiDARReceiver:
    def __init__(self):
        self.points = np.zeros((MAX_POINTS, 3), dtype=np.float32)
<<<<<<< HEAD
        self.count = 0
        self.lock = threading.Lock()
        self.running = True
=======
        self.timestamps = np.zeros(MAX_POINTS, dtype=np.float64)
        self.count = 0
        self.lock = threading.Lock()
        self.running = True
        self.start_time = time.time()
        self.last_clear = time.time()
>>>>>>> 037320af46886fac244ab501dea8caad2361a764
        self.thread = threading.Thread(target=self.udp_loop, daemon=True)
        self.thread.start()

    def udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("", UDP_PORT))
        sock.settimeout(1.0)
        print(f"[LiDAR] Listening on port {UDP_PORT}...")

        while self.running:
            try:
                data, _ = sock.recvfrom(131072)
                if len(data) < 12: continue
                num_points = (len(data) - 12) // 12
<<<<<<< HEAD
                raw = struct.unpack_from(f"<{num_points*3}i", data, offset=12)
                pts = np.array(raw, dtype=np.float32).reshape(-1, 3) * 0.001

                # Unitree G1 Transformation
                # Ensure this matches your specific mounting
                transformed = np.empty_like(pts)
                transformed[:, 0] =  pts[:, 0]   # X Forward
                transformed[:, 1] = -pts[:, 2]   # Y Left
                transformed[:, 2] =  pts[:, 1]   # Z Up

                with self.lock:
=======
                if num_points == 0: continue

                raw = struct.unpack_from(f"<{num_points*3}i", data, offset=12)
                pts = np.array(raw, dtype=np.float32).reshape(-1, 3) * 0.001

                # Unitree LiDAR → Open3D convention
                transformed = np.empty_like(pts)
                transformed[:, 0] =  pts[:, 0]   # X forward
                transformed[:, 1] = -pts[:, 2]   # Y left = -Z
                transformed[:, 2] =  pts[:, 1]   # Z up

                with self.lock:
                    # Periodically clear buffer to prevent motion distortion
                    now = time.time()
                    if now - self.last_clear > CLEAR_BUFFER_EVERY:
                        self.points.fill(0)
                        self.timestamps.fill(0)
                        self.count = 0
                        self.last_clear = now
                        print(f"[LiDAR] Buffer cleared (every {CLEAR_BUFFER_EVERY}s)")
                    
                    current_time = time.time()
>>>>>>> 037320af46886fac244ab501dea8caad2361a764
                    n = len(transformed)
                    end = self.count + n
                    if end <= MAX_POINTS:
                        self.points[self.count:end] = transformed
<<<<<<< HEAD
                    else:
                        split = MAX_POINTS - self.count
                        self.points[self.count:] = transformed[:split]
                        self.points[:n - split] = transformed[split:]
=======
                        self.timestamps[self.count:end] = current_time
                    else:
                        split = MAX_POINTS - self.count
                        self.points[self.count:] = transformed[:split]
                        self.timestamps[self.count:] = current_time
                        self.points[:n - split] = transformed[split:]
                        self.timestamps[:n - split] = current_time
>>>>>>> 037320af46886fac244ab501dea8caad2361a764
                    self.count = (self.count + n) % MAX_POINTS

            except socket.timeout:
                continue
            except Exception as e:
<<<<<<< HEAD
                print(e)

    def get_points(self):
        with self.lock:
            pts = self.points[:MAX_POINTS].copy()
            # Filter zeros and distant points
            mask = ~np.all(pts == 0, axis=1)
            pts = pts[mask]
            dist = np.linalg.norm(pts, axis=1)
            return pts[(dist > 0.1) & (dist < 15.0)] # Keep valid range
    
=======
                print("[LiDAR] Error:", e)

    def get_points(self):
        with self.lock:
            if self.count == 0:
                return np.zeros((0, 3), dtype=np.float32)
            
            pts = self.points.copy()
            ts = self.timestamps.copy()
            current_time = time.time()
            
            # Remove old points (handles motion distortion)
            age_mask = (current_time - ts) < MAX_POINT_AGE
            # Filter out zeros
            zero_mask = ~np.all(np.isclose(pts, 0.0), axis=1)
            mask = age_mask & zero_mask
            pts = pts[mask]
            
            if len(pts) == 0:
                return np.zeros((0, 3), dtype=np.float32)
            
            # CRITICAL: Filter outliers - remove points >10m from origin
            dist = np.linalg.norm(pts, axis=1)
            pts = pts[dist < 10.0]
            
            # Remove statistical outliers
            if len(pts) > 100:
                dist = dist[dist < 10.0]
                mean_dist = dist.mean()
                std_dist = dist.std()
                valid_dist = np.linalg.norm(pts, axis=1)
                pts = pts[valid_dist < (mean_dist + 3*std_dist)]
            
            return pts

>>>>>>> 037320af46886fac244ab501dea8caad2361a764
    def stop(self):
        self.running = False
        self.thread.join()

# =========================
# Interactive Viewer
# =========================
class InteractiveViewer:
    def __init__(self):
        print("[System] Loading Map...")
        self.map_raw = o3d.io.read_point_cloud(PLY_FILE)
        
        # Center the map to make rotation controls easier
        self.map_center = self.map_raw.get_center()
        self.map_raw.translate(-self.map_center)
        
        # Apply Initial Scale
        self.current_scale = INITIAL_SCALE
        self.map_raw.scale(self.current_scale, center=(0,0,0))
        
        # Visual Styles
        self.map_raw.paint_uniform_color([0.5, 0.5, 0.5]) # Gray Map
        
        self.lidar_pcd = o3d.geometry.PointCloud()
        self.receiver = LiDARReceiver()

<<<<<<< HEAD
        self.vis = o3d.visualization.VisualizerWithKeyCallback()
        self.vis.create_window("G1 Localization - MANUAL ALIGN TOOL", 1280, 900)

        # Register Callbacks
        self.vis.register_key_callback(ord("W"), self.move_x_pos)
        self.vis.register_key_callback(ord("S"), self.move_x_neg)
        self.vis.register_key_callback(ord("A"), self.move_y_pos)
        self.vis.register_key_callback(ord("D"), self.move_y_neg)
        self.vis.register_key_callback(ord("Q"), self.rot_yaw_pos)
        self.vis.register_key_callback(ord("E"), self.rot_yaw_neg)
        self.vis.register_key_callback(ord("Z"), self.scale_up)
        self.vis.register_key_callback(ord("X"), self.scale_down)
        self.vis.register_key_callback(32, self.trigger_icp) # Spacebar

        self.map_transformed = copy.deepcopy(self.map_raw)
        
        self.vis.add_geometry(self.map_transformed)
        self.vis.add_geometry(self.lidar_pcd)
        
        # Add Coordinate Frame (Robot is at 0,0,0)
        axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0, origin=[0, 0, 0])
        self.vis.add_geometry(axis)

        print("\n" + "="*50)
        print(" CONTROLS:")
        print(" [W/S] Move Map X  |  [A/D] Move Map Y")
        print(" [Q/E] Rotate Map  |  [Z/X] Scale Map")
        print(" [SPACE] Run ICP Alignment (Snap to fit)")
        print("="*50 + "\n")

    # --- Transformation Helpers ---
    def apply_trans(self, trans):
        self.map_transformed.transform(trans)
        self.vis.update_geometry(self.map_transformed)

    def move_x_pos(self, vis): self.apply_trans(self._trans_matrix([MOVE_STEP, 0, 0]))
    def move_x_neg(self, vis): self.apply_trans(self._trans_matrix([-MOVE_STEP, 0, 0]))
    def move_y_pos(self, vis): self.apply_trans(self._trans_matrix([0, MOVE_STEP, 0]))
    def move_y_neg(self, vis): self.apply_trans(self._trans_matrix([0, -MOVE_STEP, 0]))

    def rot_yaw_pos(self, vis): 
        R = self.map_transformed.get_rotation_matrix_from_xyz((0, 0, np.radians(ROT_STEP)))
        self.map_transformed.rotate(R, center=(0,0,0))
        self.vis.update_geometry(self.map_transformed)

    def rot_yaw_neg(self, vis): 
        R = self.map_transformed.get_rotation_matrix_from_xyz((0, 0, np.radians(-ROT_STEP)))
        self.map_transformed.rotate(R, center=(0,0,0))
        self.vis.update_geometry(self.map_transformed)

    def scale_up(self, vis):
        self.current_scale *= 1.1
        self.map_transformed.scale(1.1, center=(0,0,0))
        self.vis.update_geometry(self.map_transformed)
        print(f"Current Scale Estimate: {self.current_scale:.2f}")

    def scale_down(self, vis):
        self.current_scale *= 0.9
        self.map_transformed.scale(0.9, center=(0,0,0))
        self.vis.update_geometry(self.map_transformed)
        print(f"Current Scale Estimate: {self.current_scale:.2f}")

    def _trans_matrix(self, xyz):
        T = np.eye(4)
        T[:3, 3] = xyz
        return T

    # --- ICP Trigger ---
    def trigger_icp(self, vis):
        print("[ICP] Refining alignment...")
        
        # Prepare clouds
        source = self.map_transformed.voxel_down_sample(0.05)
        target = self.lidar_pcd.voxel_down_sample(0.05)
        
        source.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))
        target.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))

        # Point-to-Plane is much better for Map-to-LiDAR
        result = o3d.pipelines.registration.registration_icp(
            source, target, 0.5, np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50)
        )
        
        print(f"[ICP] Fitness: {result.fitness:.4f} RMSE: {result.inlier_rmse:.4f}")
        self.map_transformed.transform(result.transformation)
        self.vis.update_geometry(self.map_transformed)

    def run(self):
        while True:
            # Update LiDAR
            pts = self.receiver.get_points()
            if len(pts) > 100:
                self.lidar_pcd.points = o3d.utility.Vector3dVector(pts)
                self.lidar_pcd.paint_uniform_color([1, 0, 0]) # Red LiDAR
                self.vis.update_geometry(self.lidar_pcd)

            self.vis.poll_events()
            self.vis.update_renderer()
            time.sleep(0.01)

if __name__ == "__main__":
    app = InteractiveViewer()
    try:
        app.run()
    except KeyboardInterrupt:
        app.receiver.stop()
=======
# =========================
# Viewer with IMPROVED alignment
# =========================
class Viewer:
    def __init__(self, ply_file=PLY_FILE):
        print(f"[Map] Loading {ply_file}...")
        raw_map_pcd = o3d.io.read_point_cloud(ply_file)

        self.map_original = raw_map_pcd
        self.map_original.paint_uniform_color([0.6, 0.6, 0.6])

        # ===============================================================
        # ORIENTATION FIXES - Adjust these if map appears upside down
        # ===============================================================
        # Try this sequence instead:
        # 1. +90° around Y (yaw)
        self.map_original.rotate(
            o3d.geometry.get_rotation_matrix_from_axis_angle([0, np.pi / 2, 0]),
            center=(0, 0, 0)
        )
        
        # 2. Flip: -180° around X (instead of +180°) to try other orientation
        self.map_original.rotate(
            o3d.geometry.get_rotation_matrix_from_axis_angle([-np.pi, 0, 0]),
            center=(0, 0, 0)
        )
        
        # 3. Roll correction - try negative if it's still upside down
        self.map_original.rotate(
            o3d.geometry.get_rotation_matrix_from_axis_angle([np.radians(-11.3), 0, 0]),
            center=(0, 0, 0)
        )

        print("[Map] Orientation fixes applied (INVERTED sequence for upside-down fix)")

        # Analyze ORIGINAL map scale before any scaling
        map_pts = np.asarray(self.map_original.points)
        original_extent = np.max(np.ptp(map_pts, axis=0))
        print(f"[Map] Original extent (largest dimension): {original_extent:.3f} units")
        print(f"[Map] Original bounds:")
        print(f"      X[{map_pts[:,0].min():.3f}, {map_pts[:,0].max():.3f}] span={np.ptp(map_pts[:,0]):.3f}")
        print(f"      Y[{map_pts[:,1].min():.3f}, {map_pts[:,1].max():.3f}] span={np.ptp(map_pts[:,1]):.3f}")
        print(f"      Z[{map_pts[:,2].min():.3f}, {map_pts[:,2].max():.3f}] span={np.ptp(map_pts[:,2]):.3f}")

        # Store original scale for auto-detection later
        self.map_original_extent = original_extent
        self.map_scale_applied = 1.0
        self.map_scale_locked = MAP_SCALE_FACTOR is not None

        # Apply manual scale if specified
        if MAP_SCALE_FACTOR is not None:
            print(f"\n[Map] Applying MANUAL scale factor: {MAP_SCALE_FACTOR}x")
            self.map_original.scale(MAP_SCALE_FACTOR, center=self.map_original.get_center())
            self.map_scale_applied = MAP_SCALE_FACTOR
            
            # Show new scale
            map_pts_scaled = np.asarray(self.map_original.points)
            new_extent = np.max(np.ptp(map_pts_scaled, axis=0))
            print(f"[Map] New extent after scaling: {new_extent:.3f} meters")
        else:
            print(f"[Map] Scale will be AUTO-DETECTED on first alignment attempt")

        self.map_pcd = copy.deepcopy(self.map_original)
        self.lidar_pcd = o3d.geometry.PointCloud()
        self.receiver = LiDARReceiver()

        self.axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5, origin=[0, 0, 0])

        self.vis = o3d.visualization.Visualizer()
        self.vis.create_window("Unitree G1 – Scale-Corrected Alignment", 1280, 900)
        self.vis.add_geometry(self.map_pcd)
        self.vis.add_geometry(self.lidar_pcd)
        self.vis.add_geometry(self.axis)

        opt = self.vis.get_render_option()
        opt.point_size = 2.0
        opt.background_color = [1, 1, 1]

        vc = self.vis.get_view_control()
        vc.set_front([0, -1, -0.8])
        vc.set_lookat([2, 0, 0.5])
        vc.set_up([0, 0, 1])
        vc.set_zoom(0.35)

        self.aligned = False
        self.last_transform = np.eye(4)
        self.alignment_attempts = 0

        # Create debug directory
        if SAVE_DEBUG_CLOUDS:
            import os
            os.makedirs(DEBUG_DIR, exist_ok=True)

    # --------------------------------------------------------------
    def analyze_point_clouds(self, lidar_pts, map_pts):
        """Diagnostic analysis of both clouds"""
        print("\n" + "="*60)
        print("POINT CLOUD ANALYSIS")
        print("="*60)
        
        print(f"\nLiDAR cloud: {len(lidar_pts)} points")
        print(f"  X range: [{lidar_pts[:,0].min():.2f}, {lidar_pts[:,0].max():.2f}] span={np.ptp(lidar_pts[:,0]):.2f}m")
        print(f"  Y range: [{lidar_pts[:,1].min():.2f}, {lidar_pts[:,1].max():.2f}] span={np.ptp(lidar_pts[:,1]):.2f}m")
        print(f"  Z range: [{lidar_pts[:,2].min():.2f}, {lidar_pts[:,2].max():.2f}] span={np.ptp(lidar_pts[:,2]):.2f}m")
        print(f"  Center: {lidar_pts.mean(axis=0).round(3)}")
        lidar_extent = np.max(np.ptp(lidar_pts, axis=0))
        print(f"  Largest dimension: {lidar_extent:.2f}m")
        
        print(f"\nMap cloud: {len(map_pts)} points")
        print(f"  X range: [{map_pts[:,0].min():.2f}, {map_pts[:,0].max():.2f}] span={np.ptp(map_pts[:,0]):.2f}")
        print(f"  Y range: [{map_pts[:,1].min():.2f}, {map_pts[:,1].max():.2f}] span={np.ptp(map_pts[:,1]):.2f}")
        print(f"  Z range: [{map_pts[:,2].min():.2f}, {map_pts[:,2].max():.2f}] span={np.ptp(map_pts[:,2]):.2f}")
        print(f"  Center: {map_pts.mean(axis=0).round(3)}")
        map_extent = np.max(np.ptp(map_pts, axis=0))
        print(f"  Largest dimension: {map_extent:.2f}")
        
        # Scale comparison
        scale_ratio = lidar_extent / map_extent
        print(f"\n*** SCALE ANALYSIS ***")
        print(f"  LiDAR extent: {lidar_extent:.2f}m")
        print(f"  Map extent:   {map_extent:.2f} units")
        print(f"  Ratio (LiDAR/Map): {scale_ratio:.2f}x")
        print(f"  Current map scale applied: {self.map_scale_applied}x")
        
        if not self.map_scale_locked:
            # Auto-detect scale
            if 3.0 < scale_ratio < 15.0:  # Reasonable range for scale mismatch
                suggested_scale = round(scale_ratio, 1)
                print(f"\n  💡 SUGGESTION: Map needs to be scaled by ~{suggested_scale}x")
                print(f"     Set MAP_SCALE_FACTOR = {suggested_scale} at top of file")
                return suggested_scale
        
        print("="*60 + "\n")
        return None

    # --------------------------------------------------------------
    def compute_global_registration(self, lidar_pcd, map_pcd):
        """Use RANSAC-based global registration (more robust than PCA)"""
        print("[Global] Computing FPFH features...")
        
        # Downsample
        voxel_size = 0.1
        lidar_down = lidar_pcd.voxel_down_sample(voxel_size)
        map_down = map_pcd.voxel_down_sample(voxel_size)
        
        # Compute normals
        lidar_down.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_size*2, max_nn=30))
        map_down.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel_size*2, max_nn=30))
        
        # Compute FPFH features
        radius_feature = voxel_size * 5
        lidar_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
            lidar_down,
            o3d.geometry.KDTreeSearchParamHybrid(radius=radius_feature, max_nn=100))
        map_fpfh = o3d.pipelines.registration.compute_fpfh_feature(
            map_down,
            o3d.geometry.KDTreeSearchParamHybrid(radius=radius_feature, max_nn=100))
        
        print("[Global] Running RANSAC...")
        distance_threshold = voxel_size * 1.5
        result = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
            map_down, lidar_down, map_fpfh, lidar_fpfh, True,
            distance_threshold,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
            3,  # ransac_n
            [o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.9),
             o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(distance_threshold)],
            o3d.pipelines.registration.RANSACConvergenceCriteria(100000, 0.999))
        
        print(f"[Global] RANSAC fitness: {result.fitness:.4f} | inliers: {len(result.correspondence_set)}")
        return result.transformation

    # --------------------------------------------------------------
    def try_multiple_initial_poses(self, lidar_pcd, map_pcd):
        """Try multiple starting orientations to handle uncertainty"""
        print("[Align] Trying multiple initial orientations...")
        
        best_fitness = 0
        best_transform = None
        
        # Try different Z-axis rotations (yaw)
        test_angles = [0, 90, 180, 270, 45, 135, 225, 315]
        
        for angle in test_angles:
            test_map = copy.deepcopy(map_pcd)
            R = o3d.geometry.get_rotation_matrix_from_axis_angle([0, 0, np.radians(angle)])
            center = test_map.get_center()
            test_map.rotate(R, center=center)
            
            # Quick ICP test
            result = o3d.pipelines.registration.registration_icp(
                test_map.voxel_down_sample(0.1),
                lidar_pcd.voxel_down_sample(0.1),
                0.5,
                np.eye(4),
                o3d.pipelines.registration.TransformationEstimationPointToPoint(),
                o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=20)
            )
            
            print(f"  Angle {angle:3.0f}°: fitness={result.fitness:.4f}")
            
            if result.fitness > best_fitness:
                best_fitness = result.fitness
                # Compose: first rotate, then ICP transform
                T_rot = np.eye(4)
                T_rot[:3, :3] = R
                T_rot[:3, 3] = center - R @ center
                best_transform = result.transformation @ T_rot
        
        print(f"[Align] Best initial pose: fitness={best_fitness:.4f}")
        return best_transform if best_fitness > 0.2 else None

    # --------------------------------------------------------------
    def refine_with_icp(self, lidar_pcd, map_pcd, init_transform):
        print("[ICP] Running two-stage ICP refinement...")

        # Apply initial transform
        map_temp = copy.deepcopy(map_pcd)
        map_temp.transform(init_transform)

        # Stage 1: coarse point-to-point
        src = map_temp.voxel_down_sample(0.05)
        tgt = lidar_pcd.voxel_down_sample(0.05)

        reg1 = o3d.pipelines.registration.registration_icp(
            src, tgt, ICP_THRESHOLD_COARSE, np.eye(4),
            o3d.pipelines.registration.TransformationEstimationPointToPoint(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=30)
        )

        # Stage 2: fine point-to-plane
        src = src.voxel_down_sample(0.02)
        tgt = tgt.voxel_down_sample(0.02)
        src.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))
        tgt.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.1, max_nn=30))

        reg2 = o3d.pipelines.registration.registration_icp(
            src, tgt, ICP_THRESHOLD_FINE, reg1.transformation,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=50)
        )

        print(f"[ICP] Final fitness={reg2.fitness:.4f} | RMSE={reg2.inlier_rmse:.5f}")
        
        # Compose transformations
        T_final = reg2.transformation @ reg1.transformation @ init_transform
        return T_final, reg2.fitness

    # --------------------------------------------------------------
    def save_debug_clouds(self, lidar_pcd, map_pcd, attempt_num):
        """Save clouds for offline analysis"""
        if not SAVE_DEBUG_CLOUDS:
            return
        
        try:
            o3d.io.write_point_cloud(f"{DEBUG_DIR}/lidar_{attempt_num:03d}.ply", lidar_pcd)
            o3d.io.write_point_cloud(f"{DEBUG_DIR}/map_{attempt_num:03d}.ply", map_pcd)
            print(f"[Debug] Saved clouds to {DEBUG_DIR}/")
        except Exception as e:
            print(f"[Debug] Could not save clouds: {e}")

    # --------------------------------------------------------------
    def run(self):
        print("[Viewer] Running – Press 'A' to force alignment attempt | 'R' to reset")
        try_alignment_every = 3.0
        last_try = time.time() - try_alignment_every

        while True:
            pts = self.receiver.get_points()
            if len(pts) > 500:
                self.lidar_pcd.points = o3d.utility.Vector3dVector(pts)
                z = pts[:, 2]
                norm = (z - z.min()) / (np.ptp(z) + 1e-6)
                colors = np.zeros((len(pts), 3))
                colors[:, 0] = norm      # red = high
                colors[:, 2] = 1 - norm  # blue = low
                self.lidar_pcd.colors = o3d.utility.Vector3dVector(colors)

            # Automatic alignment attempt
            if not self.aligned and len(pts) >= MIN_LIDAR_FOR_ALIGNMENT:
                now = time.time()
                if now - last_try >= try_alignment_every:
                    last_try = now
                    self.alignment_attempts += 1
                    
                    print(f"\n{'='*60}")
                    print(f"ALIGNMENT ATTEMPT #{self.alignment_attempts}")
                    print(f"{'='*60}")
                    
                    lidar_np = np.asarray(self.lidar_pcd.points)
                    map_np = np.asarray(self.map_original.points)
                    
                    # Diagnostic analysis - will suggest scale if needed
                    suggested_scale = self.analyze_point_clouds(lidar_np, map_np)
                    
                    # Auto-apply scale on first attempt if detected
                    if suggested_scale is not None and self.alignment_attempts == 1:
                        print(f"\n[Auto-Scale] Applying detected scale: {suggested_scale}x")
                        self.map_original = copy.deepcopy(self.map_pcd)  # Reset to unscaled
                        self.map_original.scale(suggested_scale, center=self.map_original.get_center())
                        self.map_scale_applied = suggested_scale
                        self.map_scale_locked = True
                        map_np = np.asarray(self.map_original.points)
                        print(f"[Auto-Scale] Map rescaled automatically")
                    
                    # Save for offline debugging
                    self.save_debug_clouds(self.lidar_pcd, self.map_original, self.alignment_attempts)
                    
                    try:
                        # Method 1: Try RANSAC-based global registration
                        print("\n[Strategy] Attempting RANSAC-based global registration...")
                        T_init = self.compute_global_registration(self.lidar_pcd, self.map_original)
                        
                        if T_init is not None:
                            T_final, fitness = self.refine_with_icp(self.lidar_pcd, self.map_original, T_init)
                            
                            if fitness > 0.3:  # Reasonable alignment threshold
                                self.map_pcd = copy.deepcopy(self.map_original)
                                self.map_pcd.transform(T_final)
                                
                                self.vis.clear_geometries()
                                self.vis.add_geometry(self.map_pcd)
                                self.vis.add_geometry(self.lidar_pcd)
                                self.vis.add_geometry(self.axis)
                                
                                print(f"\n{'='*60}")
                                print("✓ ALIGNMENT SUCCESSFUL!")
                                print(f"  Fitness: {fitness:.4f}")
                                print(f"  Transform:\n{T_final}")
                                print(f"{'='*60}\n")
                                
                                self.aligned = True
                                self.last_transform = T_final
                            else:
                                print(f"[Align] Fitness too low ({fitness:.4f}), will retry...")
                        else:
                            # Fallback: Try multiple orientations
                            print("\n[Strategy] RANSAC failed, trying multiple orientations...")
                            T_init = self.try_multiple_initial_poses(self.lidar_pcd, self.map_original)
                            
                            if T_init is not None:
                                T_final, fitness = self.refine_with_icp(self.lidar_pcd, self.map_original, T_init)
                                
                                if fitness > 0.3:
                                    self.map_pcd = copy.deepcopy(self.map_original)
                                    self.map_pcd.transform(T_final)
                                    
                                    self.vis.clear_geometries()
                                    self.vis.add_geometry(self.map_pcd)
                                    self.vis.add_geometry(self.lidar_pcd)
                                    self.vis.add_geometry(self.axis)
                                    
                                    print(f"\n✓ ALIGNMENT SUCCESSFUL (multi-pose)! Fitness: {fitness:.4f}\n")
                                    self.aligned = True
                                    self.last_transform = T_final
                    
                    except Exception as e:
                        print(f"[Error] Alignment failed: {e}")
                        import traceback
                        traceback.print_exc()

            # Update viewer
            try:
                self.vis.update_geometry(self.map_pcd)
                self.vis.update_geometry(self.lidar_pcd)
                self.vis.update_geometry(self.axis)
                self.vis.poll_events()
                self.vis.update_renderer()
            except:
                break

            time.sleep(UPDATE_RATE)

    def shutdown(self):
        self.receiver.stop()
        self.vis.destroy_window()


if __name__ == "__main__":
    viewer = Viewer()
    try:
        viewer.run()
    except KeyboardInterrupt:
        viewer.shutdown()
>>>>>>> 037320af46886fac244ab501dea8caad2361a764
