/**
 * detection_bridge_node.cpp
 *
 * Receives UDP detection packets from CustomXRCEAgent_AI (port 50010)
 * and publishes rzv2h_perception_2d_msgs/DetectionArray to /active_track/detections.
 *
 * Packet format v1 (legacy, magic = 0x44455401, 24 B per detection):
 *   uint32_t magic
 *   int32_t  frame_w, frame_h
 *   uint8_t  num_dets
 *   per detection: x1, y1, x2, y2, conf (5×f32) + class_id (i32)
 *
 * Packet format v2 (current agent, magic = 0x44455402, 228 B per detection):
 *   uint32_t magic
 *   int32_t  frame_w, frame_h
 *   uint8_t  num_dets
 *   per detection: x1, y1, x2, y2, conf (5×f32) + class_id (i32)
 *                  + kps[17][3] (51×f32 = 204 B; x, y, vis per COCO-17 keypoint)
 *
 * Both versions are accepted; keypoints are decoded from v2 but currently not
 * propagated downstream (DetectionArray.msg has no keypoint field; the gesture
 * pipeline gets them via the separate pose port 50012).
 */
#include <rclcpp/rclcpp.hpp>
#include <rzv2h_perception_2d_msgs/msg/detection2_d_array.hpp>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>
#include <atomic>
#include <cstring>
#include <thread>

static constexpr uint32_t DET_MAGIC_V1 = 0x44455401;
static constexpr uint32_t DET_MAGIC_V2 = 0x44455402;
static constexpr uint16_t DET_UDP_PORT = 50010;

class DetectionBridgeNode : public rclcpp::Node
{
public:
    DetectionBridgeNode() : Node("detection_bridge")
    {
        pub_ = create_publisher<rzv2h_perception_2d_msgs::msg::Detection2DArray>(
            "/active_track/detections", 10);

        sock_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (sock_ < 0) {
            RCLCPP_FATAL(get_logger(), "Failed to create UDP socket");
            return;
        }

        struct sockaddr_in addr{};
        addr.sin_family      = AF_INET;
        addr.sin_port        = htons(DET_UDP_PORT);
        addr.sin_addr.s_addr = INADDR_ANY;
        if (bind(sock_, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
            RCLCPP_FATAL(get_logger(), "Failed to bind UDP port %d", DET_UDP_PORT);
            close(sock_);
            sock_ = -1;
            return;
        }

        // Set receive timeout so thread can check shutdown flag
        struct timeval tv{1, 0};
        setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        running_ = true;
        recv_thread_ = std::thread(&DetectionBridgeNode::recv_loop, this);
        RCLCPP_INFO(get_logger(), "Listening for AI detections on UDP port %d", DET_UDP_PORT);
    }

    ~DetectionBridgeNode()
    {
        running_ = false;
        if (recv_thread_.joinable()) recv_thread_.join();
        if (sock_ >= 0) close(sock_);
    }

private:
    void recv_loop()
    {
        // Sized for v2/v2.5 (228 B/det) + extra header room up to MAX_DETS=20.
        constexpr int MAX_DETS = 20;
        constexpr int V2_DET_BYTES = 5 * 4 + 4 + 17 * 3 * 4;  // 228
        constexpr int BUF_SIZE = 4 + 4 + 4 + 4 + 1 + MAX_DETS * V2_DET_BYTES;
        uint8_t buf[BUF_SIZE];

        while (running_) {
            ssize_t n = recv(sock_, buf, sizeof(buf), 0);
            if (n < 0) continue; // timeout or error
            if (n < 13) continue; // shorter than the smallest header — drop

            uint32_t magic;
            memcpy(&magic, buf, 4);
            const int per_det = (magic == DET_MAGIC_V2) ? V2_DET_BYTES
                              : (magic == DET_MAGIC_V1) ? 24
                              : 0;
            if (per_det == 0) continue;  // unknown protocol version

            int32_t frame_w, frame_h;
            memcpy(&frame_w, buf + 4, 4);
            memcpy(&frame_h, buf + 8, 4);

            // Disambiguate by exact length match:
            //   v1 / v2.0 — 13-byte header: magic|fw|fh|num   (num at offset 12)
            //   v2.5      — 17-byte header: magic|fw|fh|model_size|num
            //                                              (num at offset 16; v2 magic only)
            int header_len = 0;
            uint8_t num = 0;
            if (n >= 13) {
                const uint8_t cand = buf[12];
                if (cand <= MAX_DETS && (ssize_t)(13 + cand * per_det) == n) {
                    header_len = 13;
                    num = cand;
                }
            }
            if (header_len == 0 && magic == DET_MAGIC_V2 && n >= 17) {
                const uint8_t cand = buf[16];
                if (cand <= MAX_DETS && (ssize_t)(17 + cand * per_det) == n) {
                    header_len = 17;
                    num = cand;
                }
            }
            if (header_len == 0) continue;  // length doesn't fit any known layout

            const uint8_t* p = buf + header_len;

            auto msg = rzv2h_perception_2d_msgs::msg::Detection2DArray();
            msg.header.stamp    = now();
            msg.header.frame_id = "camera";
            msg.frame_w         = (uint32_t)frame_w;
            msg.frame_h         = (uint32_t)frame_h;

            for (int i = 0; i < num; i++) {
                float x1, y1, x2, y2, conf;
                int32_t class_id;
                memcpy(&x1,      p, 4); p += 4;
                memcpy(&y1,      p, 4); p += 4;
                memcpy(&x2,      p, 4); p += 4;
                memcpy(&y2,      p, 4); p += 4;
                memcpy(&conf,    p, 4); p += 4;
                memcpy(&class_id,p, 4); p += 4;
                if (magic == DET_MAGIC_V2) {
                    // Skip the 17×3 keypoints; not represented in DetectionArray.
                    p += 17 * 3 * 4;
                }

                auto det = rzv2h_perception_2d_msgs::msg::Detection2D();
                det.class_id   = (uint32_t)class_id;
                det.confidence = conf;
                // bbox in pixel coords relative to frame (model space = frame_w x frame_h)
                det.bbox_x     = (uint32_t)(x1 < 0 ? 0 : x1);
                det.bbox_y     = (uint32_t)(y1 < 0 ? 0 : y1);
                det.bbox_w     = (uint32_t)(x2 - x1 > 0 ? x2 - x1 : 0);
                det.bbox_h     = (uint32_t)(y2 - y1 > 0 ? y2 - y1 : 0);
                msg.detections.push_back(det);
            }

            pub_->publish(msg);
        }
    }

    rclcpp::Publisher<rzv2h_perception_2d_msgs::msg::Detection2DArray>::SharedPtr pub_;
    int               sock_    = -1;
    std::atomic_bool  running_{false};
    std::thread       recv_thread_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DetectionBridgeNode>());
    rclcpp::shutdown();
    return 0;
}
