#ifndef UDP_LIDAR_STREAMER_H
#define UDP_LIDAR_STREAMER_H

#include <cstdint>
#include <vector>
#include <stdexcept>
#include <cstring>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

// Assumes a 12-byte point structure
struct LidarPoint {
    uint32_t x;
    uint32_t y;
    uint32_t z;
} __attribute__((packed));

static_assert(sizeof(LidarPoint) == 12, "LidarPoint must be exactly 12 bytes");

class UdpLidarStreamer {
public:
    // Constructor
    // dest_ip: destination IP address
    //   - Unicast: "192.168.1.100"
    //   - Broadcast: "255.255.255.255" or subnet broadcast like "192.168.1.255"
    //   - Multicast: "239.255.1.1" (recommended for multi-receiver scenarios)
    // dest_port: destination port
    // points_per_packet: number of points to batch per UDP packet
    UdpLidarStreamer(const char* dest_ip, uint16_t dest_port, size_t points_per_packet)
        : points_per_packet_(points_per_packet)
        , sequence_number_(0)
        , sockfd_(-1)
    {
        if (points_per_packet == 0) {
            throw std::invalid_argument("points_per_packet must be > 0");
        }

        // Calculate packet size: 4 bytes sequence + N * 12 bytes points
        size_t packet_size = 4 + points_per_packet * sizeof(LidarPoint);
        if (packet_size > 1472) {  // Safe UDP payload size
            throw std::invalid_argument("points_per_packet too large, would exceed safe MTU");
        }

        // Create UDP socket
        sockfd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sockfd_ < 0) {
            throw std::runtime_error("Failed to create socket");
        }

        // Set up destination address
        memset(&dest_addr_, 0, sizeof(dest_addr_));
        dest_addr_.sin_family = AF_INET;
        dest_addr_.sin_port = htons(dest_port);
        
        if (inet_pton(AF_INET, dest_ip, &dest_addr_.sin_addr) <= 0) {
            close(sockfd_);
            throw std::invalid_argument("Invalid destination IP address");
        }

        // Detect and configure broadcast/multicast
        uint32_t ip_addr = ntohl(dest_addr_.sin_addr.s_addr);
        
        // Check if broadcast address (255.255.255.255 or subnet broadcast)
        if (ip_addr == 0xFFFFFFFF || (ip_addr & 0xFF) == 0xFF) {
            int broadcast_enable = 1;
            if (setsockopt(sockfd_, SOL_SOCKET, SO_BROADCAST, 
                          &broadcast_enable, sizeof(broadcast_enable)) < 0) {
                close(sockfd_);
                throw std::runtime_error("Failed to enable broadcast");
            }
        }
        
        // Check if multicast address (224.0.0.0 to 239.255.255.255)
        if ((ip_addr & 0xF0000000) == 0xE0000000) {
            // Set multicast TTL (1 = local network only, increase for multi-hop)
            uint8_t ttl = 1;
            if (setsockopt(sockfd_, IPPROTO_IP, IP_MULTICAST_TTL, 
                          &ttl, sizeof(ttl)) < 0) {
                close(sockfd_);
                throw std::runtime_error("Failed to set multicast TTL");
            }
            
            // Disable multicast loopback (don't receive our own packets)
            uint8_t loop = 0;
            setsockopt(sockfd_, IPPROTO_IP, IP_MULTICAST_LOOP, &loop, sizeof(loop));
        }

        // Reserve space for the buffer
        buffer_.reserve(points_per_packet);
    }

    // Destructor - flush any remaining points and close socket
    ~UdpLidarStreamer() {
        try {
            flush();
        } catch (...) {
            // Suppress exceptions in destructor
        }
        
        if (sockfd_ >= 0) {
            close(sockfd_);
        }
    }

    // Delete copy constructor and assignment operator
    UdpLidarStreamer(const UdpLidarStreamer&) = delete;
    UdpLidarStreamer& operator=(const UdpLidarStreamer&) = delete;

    // Add a single point to the stream
    // Automatically sends a packet when buffer is full
    void addPoint(const LidarPoint& point) {
        buffer_.push_back(point);
        
        if (buffer_.size() >= points_per_packet_) {
            flush();
        }
    }

    // Convenience overload for x, y, z coordinates
    void addPoint(uint32_t x, uint32_t y, uint32_t z) {
        addPoint(LidarPoint{x, y, z});
    }

    // Manually flush the buffer (sends partially filled packet)
    // Useful at end of frame or when you need to ensure data is sent
    void flush() {
        if (buffer_.empty()) {
            return;
        }

        // Build packet: [4-byte sequence][points...]
        size_t packet_size = 4 + buffer_.size() * sizeof(LidarPoint);
        std::vector<uint8_t> packet(packet_size);
        
        // Write sequence number (network byte order)
        uint32_t seq_net = htonl(sequence_number_);
        memcpy(packet.data(), &seq_net, 4);
        
        // Write points
        memcpy(packet.data() + 4, buffer_.data(), buffer_.size() * sizeof(LidarPoint));
        
        // Send packet
        ssize_t sent = sendto(sockfd_, packet.data(), packet_size, 0,
                              (struct sockaddr*)&dest_addr_, sizeof(dest_addr_));
        
        if (sent < 0) {
            throw std::runtime_error("Failed to send UDP packet");
        }
        
        // Clear buffer and increment sequence
        buffer_.clear();
        sequence_number_++;
    }

    // Get current sequence number (for debugging/monitoring)
    uint32_t getSequenceNumber() const {
        return sequence_number_;
    }

    // Get number of buffered points
    size_t getBufferedPoints() const {
        return buffer_.size();
    }

private:
    size_t points_per_packet_;
    uint32_t sequence_number_;
    int sockfd_;
    struct sockaddr_in dest_addr_;
    std::vector<LidarPoint> buffer_;
};

#endif // UDP_LIDAR_STREAMER_H