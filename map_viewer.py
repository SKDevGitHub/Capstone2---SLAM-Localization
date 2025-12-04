import numpy as np
import vispy
from vispy import app, scene
from vispy.scene import visuals
import open3d as o3d
import os

MAP_FILE = "lidar_map_1762721675.npy" 
USE_PCD = MAP_FILE.endswith(".pcd")

class StaticMapViewer:
    def __init__(self, map_file):
        if not os.path.exists(map_file):
            raise FileNotFoundError(f"Map file not found: {map_file}")

        # Load map points
        if map_file.endswith(".npy"):
            self.points = np.load(map_file)
        elif map_file.endswith(".pcd"):
            pcd = o3d.io.read_point_cloud(map_file)
            self.points = np.asarray(pcd.points)
        else:
            raise ValueError("Unsupported map file type. Use .npy or .pcd")

        print(f"Loaded {len(self.points)} points from {map_file}")

        # Setup VisPy canvas
        self.canvas = scene.SceneCanvas(keys='interactive', show=True, bgcolor='black', 
                                        title='Static LiDAR Map Viewer', size=(1200, 800))
        self.view = self.canvas.central_widget.add_view()
        self.view.camera = 'turntable'
        self.view.camera.distance = 30
        self.view.camera.elevation = 30
        self.view.camera.azimuth = 45

        # Create scatter visual
        self.scatter = visuals.Markers()
        self.view.add(self.scatter)

        # Add grid and axis
        grid = scene.visuals.GridLines(color=(0.3, 0.3, 0.3, 0.5))
        self.view.add(grid)
        axis = scene.visuals.XYZAxis(parent=self.view.scene)

        # Draw points
        self.display_points()

        # Key bindings
        self.canvas.events.key_press.connect(self.on_key_press)

    def display_points(self):
        """Render loaded points with a height-based color gradient."""
        z_min = self.points[:, 2].min()
        z_max = self.points[:, 2].max()
        z_range = max(z_max - z_min, 1.0)
        normalized_z = (self.points[:, 2] - z_min) / z_range

        colors = np.zeros((len(self.points), 4), dtype=np.float32)
        colors[:, 0] = 0.2 + 0.8 * normalized_z  # Red channel
        colors[:, 1] = 0.5
        colors[:, 2] = 0.8 - 0.6 * normalized_z
        colors[:, 3] = 0.8

        self.scatter.set_data(
            self.points,
            edge_color=None,
            face_color=colors,
            size=3
        )

    def on_key_press(self, event):
        if event.key == 'Q' or event.key == 'Escape':
            self.canvas.close()

    def run(self):
        app.run()


if __name__ == "__main__":
    viewer = StaticMapViewer(MAP_FILE)
    viewer.run()
