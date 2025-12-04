import numpy as np
import vispy
from vispy import app, scene
from vispy.scene import visuals
import threading
import socket
import struct
import time


MAX_POINTS = 20_000 
UDP_PORT = 6767

class PointCloudVisualizer:
    def __init__(self):
        # Circular buffer for live view
        self.point_cloud = np.empty((MAX_POINTS, 3), dtype=np.float32)
        self.index = 0
        self.lock = threading.Lock()
        
        # Persistent map storage
        self.map_points = []  # list of numpy arrays
        self.recording = False

        # Setup VisPy canvas
        self.canvas = scene.SceneCanvas(keys='interactive', show=True, bgcolor='black')
        self.view = self.canvas.central_widget.add_view()
        self.view.camera = 'turntable'
        self.view.camera.distance = 50
        
        # Create scatter visual
        self.scatter = visuals.Markers()
        self.view.add(self.scatter)

        # Keyboard bindings
        self.canvas.events.key_press.connect(self.on_key_press)

        # Threading control
        self.running = True
        
        # Start UDP receiver
        self.udp_thread = threading.Thread(target=self.udp_receiver, daemon=True)
        self.udp_thread.start()
        
        # Setup render timer
        self.timer = app.Timer(interval=0.033, connect=self.update_render, start=True)
        
        print("Visualizer started. Waiting for UDP data on port", UDP_PORT)
        print("Press 'r' to toggle recording, 's' to save map.")
        
    def udp_receiver(self):
        """Receive points via UDP."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('', UDP_PORT))
        sock.settimeout(1.0)
        
        while self.running:
            try:
                data, addr = sock.recvfrom(65536)
                num_points = len(data) // 12
                if num_points == 0:
                    continue

                new_points = np.zeros((num_points, 3), dtype=np.float32)

                for i in range(0, num_points * 12, 12):
                    x, y, z = struct.unpack('<iii', data[i:i+12])
                    new_points[i // 12] = (x / 100.0, y / 100.0, z / 100.0)

                with self.lock:
                    # Update live circular buffer
                    for p in new_points:
                        self.point_cloud[self.index] = p
                        self.index = (self.index + 1) % MAX_POINTS

                    # If recording, store points persistently
                    if self.recording:
                        self.map_points.append(new_points)

            except socket.timeout:
                continue
            except Exception as e:
                print("Error in UDP receiver:", e)
        
        sock.close()
        print("UDP receiver stopped.")
    
    def update_render(self, event):
        """Render live view."""
        with self.lock:
            drawable_points = self.point_cloud.copy()

        if drawable_points.size > 0:
            self.scatter.set_data(
                drawable_points,
                edge_color=None,
                face_color=(0.8, 1, 0.8, 0.9) if self.recording else (1, 1, 1, 0.8),
                size=5
            )
        else:
            self.scatter.set_data(np.empty((0, 3)))

    def on_key_press(self, event):
        """Handle keyboard input."""
        if event.key == 'r':
            self.recording = not self.recording
            state = "ON" if self.recording else "OFF"
            print(f"Recording toggled {state}")
        elif event.key == 's':
            if not self.map_points:
                print("No map data to save.")
                return
            # Concatenate and save
            all_points = np.vstack(self.map_points)
            filename = f"lidar_map_{int(time.time())}.npy"
            np.save(filename, all_points)
            print(f"Saved map with {len(all_points)} points to {filename}")
        elif event.key == 'escape':
            self.shutdown()
            app.quit()

    def run(self):
        app.run()
    
    def shutdown(self):
        self.running = False
        self.udp_thread.join(timeout=2.0)
        print("Visualizer shutting down.")

if __name__ == '__main__':
    visualizer = PointCloudVisualizer()
    try:
        visualizer.run()
    except KeyboardInterrupt:
        visualizer.shutdown()
