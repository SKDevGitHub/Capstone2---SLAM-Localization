import numpy as np
import vispy
from vispy import app, scene
from vispy.scene import visuals
import threading
import socket
import struct

# Configuration
MAX_POINTS = 20_000  # Maximum points to keep in sliding window
UDP_PORT = 6767

class PointCloudVisualizer:
    def __init__(self):
        # Circular buffer
        self.point_cloud = np.empty((MAX_POINTS, 3), dtype=np.float32)
        self.index = 0
        self.lock = threading.Lock()  # Thread safety for point_cloud access
        
        # Setup VisPy canvas
        self.canvas = scene.SceneCanvas(keys='interactive', show=True, bgcolor='black')
        self.view = self.canvas.central_widget.add_view()
        self.view.camera = 'turntable'
        self.view.camera.distance = 50
        
        # Create scatter visual
        self.scatter = visuals.Markers()
        self.view.add(self.scatter)
        
        # Threading control
        self.running = True
        
        # Start threads
        self.udp_thread = threading.Thread(target=self.udp_receiver, daemon=True)
        self.udp_thread.start()
        
        # Setup render timer
        self.timer = app.Timer(interval=0.033, connect=self.update_render, start=True)  # ~30 FPS
        
        print("Visualizer started. Waiting for UDP data on port", UDP_PORT)
        
    def udp_receiver(self):
        """Thread for receiving points via UDP."""
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('', UDP_PORT))
        sock.settimeout(1.0)  # Allow periodic checks of running flag
        
        print(f"Listening on port {UDP_PORT}...\n")
        
        while self.running:
            try:
                data, addr = sock.recvfrom(65536)
                
                # Parse points from binary data
                num_points = len(data) // 12
                if num_points == 0:
                    continue

                # Thread-safe update
                with self.lock:
                    # Extract points and append
                    for i in range(0, num_points * 12, 12):
                        x, y, z = struct.unpack('<iii', data[i:i+12])

                        self.point_cloud[self.index][0] = x / 100.0
                        self.point_cloud[self.index][1] = y / 100.0
                        self.point_cloud[self.index][2] = z / 100.0

                        self.index = (self.index + 1) % MAX_POINTS
                    
            except socket.timeout:
                continue
            except Exception as e:
                print(f"Error in UDP receiver: {e}")
                
        sock.close()
        print("UDP receiver stopped.")
    
    def update_render(self, event):
        """Update rendering with current drawable points."""
        try:
            # Thread-safe copy of points
            with self.lock:
                drawable_points = self.point_cloud.copy()
            
            if len(drawable_points) > 0:

                # Update scatter plot
                self.scatter.set_data(
                    drawable_points,
                    edge_color=None,
                    face_color=(1, 1, 1, 0.8),
                    size=5
                )
            else:
                # Clear if no drawable points
                self.scatter.set_data(np.empty((0, 3)))
                
        except Exception as e:
            print(f"Error in render update: {e}")
            import traceback
            traceback.print_exc()
    
    def run(self):
        """Start the application."""
        app.run()
    
    def shutdown(self):
        """Clean shutdown."""
        self.running = False
        self.udp_thread.join(timeout=2.0)

if __name__ == '__main__':
    visualizer = PointCloudVisualizer()
    
    try:
        visualizer.run()
    except KeyboardInterrupt:
        print("\nShutting down...")