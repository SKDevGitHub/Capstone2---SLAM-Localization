import socket
import struct

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind(('', 6767))

print("Listening on port 6767...\n")

try:
    while True:
        data, addr = sock.recvfrom(65536)
        print(f"Received {len(data)} bytes from {addr}")
        for i in range(0, len(data) - (len(data) % 12), 12):
            x, y, z = struct.unpack('<iii', data[i:i+12])
            print(f"{x},{y},{z}")
        print()
except KeyboardInterrupt:
    print("\nStopped.")
finally:
    sock.close()
