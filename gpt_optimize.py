import socket
import struct
import threading
import time
from collections import deque
import numpy as np
from scipy.spatial import cKDTree

# Set VisPy backend before importing app/scene
import vispy
vispy.use(app='pyqt5')  # Try PyQt5 first, falls back to others

from vispy import app, scene
from vispy.color import Colormap

# =====================================================
# Configuration
# =====================================================
WINDOW_SIZE = 60  # seconds
POINTS_PER_SECOND = 200000
MAX_POINTS = WINDOW_SIZE * POINTS_PER_SECOND
CLUSTER_RADIUS = 50
MIN_NEIGHBORS = 5
GAUSSIAN_SIGMA = 20

# LiDAR Orientation Correction
# Adjust these to match your LiDAR's physical mounting orientation
LIDAR_ROLL = 270      # Rotation around X axis (degrees)
LIDAR_PITCH = 0     # Rotation around Y axis (degrees)
LIDAR_YAW = 90       # Rotation around Z axis (degrees)
# Axis remapping: set to transform coordinates before rotation
# Examples: 'xyz' (no change), 'xzy' (swap Y/Z), '-x,y,z' (flip X), etc.
AXIS_REMAP = 'x,y,z'  # Default: no remapping

# GUI/update tuning
UPDATE_INTERVAL = 200  # milliseconds between visual updates (was 100)

# Safety caps to avoid unresponsive UI / VRAM exhaustion
MAX_RENDER_POINTS = 50_000       # cap sent to GPU per draw
MAX_BUFFER_POINTS = 1_000_000    # max points to keep in memory
EMERGENCY_SKIP_THRESHOLD = 900_000  # when to skip heavy render and show warning
# =====================================================

# =====================================================
# Orientation Correction Function
# =====================================================
def apply_orientation_correction(coords):
    """Apply axis remapping and rotation to correct LiDAR orientation."""
    # Step 1: Apply axis remapping
    axis_map = {'x': 0, 'y': 1, 'z': 2, '-x': 0, '-y': 1, '-z': 2}
    axis_sign = {'x': 1, 'y': 1, 'z': 1, '-x': -1, '-y': -1, '-z': -1}
    
    axes = [a.strip().lower() for a in AXIS_REMAP.split(',')]
    if len(axes) == 3:
        remapped = np.column_stack([
            coords[:, axis_map[axes[0]]] * axis_sign[axes[0]],
            coords[:, axis_map[axes[1]]] * axis_sign[axes[1]],
            coords[:, axis_map[axes[2]]] * axis_sign[axes[2]]
        ])
    else:
        remapped = coords
    
    # Step 2: Apply rotation matrices (Roll -> Pitch -> Yaw)
    roll_rad = np.radians(LIDAR_ROLL)
    pitch_rad = np.radians(LIDAR_PITCH)
    yaw_rad = np.radians(LIDAR_YAW)
    
    # Roll (X-axis rotation)
    Rx = np.array([
        [1, 0, 0],
        [0, np.cos(roll_rad), -np.sin(roll_rad)],
        [0, np.sin(roll_rad), np.cos(roll_rad)]
    ])
    
    # Pitch (Y-axis rotation)
    Ry = np.array([
        [np.cos(pitch_rad), 0, np.sin(pitch_rad)],
        [0, 1, 0],
        [-np.sin(pitch_rad), 0, np.cos(pitch_rad)]
    ])
    
    # Yaw (Z-axis rotation)
    Rz = np.array([
        [np.cos(yaw_rad), -np.sin(yaw_rad), 0],
        [np.sin(yaw_rad), np.cos(yaw_rad), 0],
        [0, 0, 1]
    ])
    
    # Combined rotation matrix
    R = Rz @ Ry @ Rx
    
    # Apply rotation
    rotated = remapped @ R.T
    
    return rotated.astype(np.float32)


# =====================================================
# Thread-safe point buffer
# =====================================================
class PointBuffer:
    def __init__(self):
        # Use a safe hard cap to avoid unbounded memory growth
        self.points = deque(maxlen=MAX_BUFFER_POINTS)
        self.lock = threading.Lock()
        self.needs_update = False
    
    def add_points(self, point_list):
        """Add points with timestamp"""
        current_time = time.time()
        with self.lock:
            for point in point_list:
                self.points.append((*point, current_time))
            self.needs_update = True
    
    def get_clustered_points(self):
        """Efficient clustering using a random subset of points."""
        with self.lock:
            n_points = len(self.points)
            if n_points < MIN_NEIGHBORS:
                return np.array([]), np.array([]), np.array([])
            
            # Randomly sample a manageable subset for clustering
            SAMPLE_LIMIT = 20000
            sample_indices = np.random.choice(n_points, min(n_points, SAMPLE_LIMIT), replace=False)
            points_array = np.array([self.points[i] for i in sample_indices])
            
            coords = points_array[:, :3].astype(np.float32)
            
            # Apply orientation correction based on LiDAR mounting
            coords = apply_orientation_correction(coords)
            
            timestamps = points_array[:, 3]
            current_time = time.time()

            # Build KD-tree on the subset (fast)
            tree = cKDTree(coords)

            valid_indices = []
            densities = []
            opacities = []

            # Small batch for smoother performance
            batch_size = 2000
            for i in range(0, len(coords), batch_size):
                batch_coords = coords[i:i + batch_size]
                neighbor_counts = tree.query_ball_point(batch_coords, CLUSTER_RADIUS, return_length=True)

                for j, count in enumerate(neighbor_counts):
                    if count >= MIN_NEIGHBORS:
                        idx = i + j
                        # Approximate density (just use count)
                        density = float(count)
                        age = current_time - timestamps[idx]
                        transparency = max(0.1, 1.0 - (age / WINDOW_SIZE))

                        valid_indices.append(idx)
                        densities.append(density)
                        opacities.append(transparency)

            if not valid_indices:
                return np.array([]), np.array([]), np.array([])

            clustered_coords = coords[valid_indices]
            density_array = np.array(densities, dtype=np.float32)
            opacity_array = np.array(opacities, dtype=np.float32)

            self.needs_update = False
            return clustered_coords, density_array, opacity_array
    
    def remove_old_points(self):
        current_time = time.time()
        with self.lock:
            while self.points and (current_time - self.points[0][3]) > WINDOW_SIZE:
                self.points.popleft()
                self.needs_update = True
    
    def should_update(self):
        with self.lock:
            return self.needs_update


# =====================================================
# Global buffer and background threads
# =====================================================
point_buffer = PointBuffer()

def udp_listener():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(('', 6767))
    
    print("UDP Listener started on port 6767...")
    
    try:
        while True:
            data, addr = sock.recvfrom(65536)
            points = []
            for i in range(0, len(data) - (len(data) % 12), 12):
                x, y, z = struct.unpack('<iii', data[i:i+12])
                points.append((x, y, z))
            if points:
                point_buffer.add_points(points)
                print(f"Received {len(points)} points from {addr}")
    except Exception as e:
        print(f"UDP listener error: {e}")
    finally:
        sock.close()


def cleanup_thread():
    while True:
        time.sleep(1)
        point_buffer.remove_old_points()


# =====================================================
# VisPy visualization
# =====================================================
class LidarCanvas(scene.SceneCanvas):
    def __init__(self):
        scene.SceneCanvas.__init__(self, keys='interactive', size=(1920, 1080),
                                   title='Lidar Point Cloud Visualizer')
        self.unfreeze()
        self.view = self.central_widget.add_view()
        self.view.camera = 'turntable'
        self.view.camera.fov = 60
        self.view.camera.distance = 1000

        self.scatter = scene.visuals.Markers()
        self.view.add(self.scatter)
        self.axis = scene.visuals.XYZAxis(parent=self.view.scene)
        self.grid = scene.visuals.GridLines(parent=self.view.scene)
        
        colors = [
            (1.0, 1.0, 0.6, 1.0),   # pale yellow
            (1.0, 0.9, 0.4, 1.0),   # warm yellow
            (1.0, 0.7, 0.1, 1.0),   # orange
            (1.0, 0.4, 0.0, 1.0),   # bright orange-red
            (1.0, 0.2, 0.0, 1.0),   # deep red
        ]
        self.colormap = Colormap(colors)
        
        self.rendered_count = 0
        self.total_count = 0
        self.frame_count = 0
        self.last_fps_time = time.time()
        self.frames_per_sec = 0

        # Cooldown to avoid hammering GPU while rotating
        self.last_update_time = time.time()
        self.update_cooldown = 0.5

        self.timer = app.Timer(interval=UPDATE_INTERVAL / 1000.0, connect=self.on_timer, start=True)
        self.text = scene.visuals.Text('', pos=(10, 30), anchor_x='left',
                                       font_size=12, color='white',
                                       parent=self.scene)
        self.freeze()

    def on_mouse_press(self, event):
        self.view.camera._interacting = True

    def on_mouse_release(self, event):
        self.view.camera._interacting = False

    def on_timer(self, event):
        self.total_count = len(point_buffer.points)

        # Emergency guard: skip if buffer enormous
        if self.total_count > EMERGENCY_SKIP_THRESHOLD:
            print(f"[EMERGENCY] Buffer too large ({self.total_count}). Skipping heavy render.")
            stats_text = (f"Rendered Points: {self.rendered_count:,}\n"
                         f"Total Buffered: {self.total_count:,}\n"
                         f"FPS: {self.frames_per_sec:.1f}\n"
                         f"\nWARNING: Too many points in buffer — rendering paused.\n"
                         f"Consider reducing POINTS_PER_SECOND or WINDOW_SIZE.")
            self.text.text = stats_text
            return

        # Skip if user is rotating or cooldown not elapsed
        if getattr(self.view.camera, "_interacting", False):
            return
        if time.time() - self.last_update_time < self.update_cooldown:
            return
        self.last_update_time = time.time()

        if point_buffer.should_update() or self.total_count > 0:
            coords, densities, opacities = point_buffer.get_clustered_points()
            print(f"Got {len(coords)} clustered points from {self.total_count} total")
            if len(coords) > 0:
                # Downsample if too large
                if len(coords) > MAX_RENDER_POINTS:
                    idx = np.random.choice(len(coords), MAX_RENDER_POINTS, replace=False)
                    coords = coords[idx]
                    densities = densities[idx]
                    opacities = opacities[idx]

                min_density = densities.min() if len(densities) > 0 else 0
                max_density = densities.max() if len(densities) > 0 else 1
                if max_density > min_density:
                    normalized_densities = (densities - min_density) / (max_density - min_density)
                else:
                    normalized_densities = np.ones_like(densities) * 0.5
                colors = self.colormap[normalized_densities].rgba
                colors[:, 3] = opacities
                self.scatter.set_data(coords, edge_width=0, face_color=colors, size=5)

                if self.rendered_count == 0 and len(coords) > 0:
                    center = coords.mean(axis=0)
                    extent = coords.max(axis=0) - coords.min(axis=0)
                    distance = np.max(extent) * 2
                    self.view.camera.center = center
                    self.view.camera.distance = distance
                    print(f"Auto-adjusted camera: center={center}, distance={distance}")
                self.rendered_count = len(coords)
            else:
                self.scatter.set_data(np.array([]), edge_width=0, face_color='white', size=5)
                self.rendered_count = 0

        self.frame_count += 1
        current_time = time.time()
        if current_time - self.last_fps_time >= 1.0:
            self.frames_per_sec = self.frame_count / (current_time - self.last_fps_time)
            self.frame_count = 0
            self.last_fps_time = current_time

        stats_text = (f"Rendered Points: {self.rendered_count:,}\n"
                     f"Total Buffered: {self.total_count:,}\n"
                     f"FPS: {self.frames_per_sec:.1f}\n"
                     f"\nControls:\n"
                     f"Left Drag: Rotate\n"
                     f"Right Drag: Pan\n"
                     f"Scroll: Zoom\n"
                     f"Space: Reset View")
        self.text.text = stats_text

    def on_key_press(self, event):
        if event.key == ' ':
            self.view.camera.reset()


# =====================================================
# Main entry point
# =====================================================
def main():
    import sys

    print("\n" + "="*60)
    print("LIDAR POINT CLOUD VISUALIZER (VisPy)")
    print("="*60)
    print(f"\nVisPy backend: {vispy.app.use_app().backend_name}")
    print(f"\nConfiguration:")
    print(f"  Window Size: {WINDOW_SIZE} seconds")
    print(f"  Max Points: {MAX_POINTS:,}")
    print(f"  Cluster Radius: {CLUSTER_RADIUS}")
    print(f"  Min Neighbors: {MIN_NEIGHBORS}")
    print(f"  Gaussian Sigma: {GAUSSIAN_SIGMA}")
    print(f"\nLiDAR Orientation:")
    print(f"  Axis Remap: {AXIS_REMAP}")
    print(f"  Roll: {LIDAR_ROLL}°")
    print(f"  Pitch: {LIDAR_PITCH}°")
    print(f"  Yaw: {LIDAR_YAW}°")
    print(f"\nControls:")
    print(f"  Left Mouse Drag: Rotate view")
    print(f"  Right Mouse Drag: Pan view")
    print(f"  Mouse Wheel: Zoom in/out")
    print(f"  Space: Reset camera")

    test_mode = '--test' in sys.argv

    if test_mode:
        print(f"\n*** TEST MODE: Generating dummy data ***")
        def test_data_generator():
            print("Generating test point clouds...")
            while True:
                center = np.random.randn(3) * 100
                points = []
                for _ in range(1000):
                    point = center + np.random.randn(3) * 30
                    points.append(tuple(point.astype(int)))
                point_buffer.add_points(points)
                print(f"Generated {len(points)} test points around {center}")
                time.sleep(0.1)
        threading.Thread(target=test_data_generator, daemon=True).start()
    else:
        print(f"\nListening for UDP packets on port 6767...")
        print(f"(Run with --test flag to generate dummy data)")
        threading.Thread(target=udp_listener, daemon=True).start()

    print("="*60 + "\n")
    threading.Thread(target=cleanup_thread, daemon=True).start()
    canvas = LidarCanvas()
    canvas.show()
    app.run()


if __name__ == '__main__':
    main()
