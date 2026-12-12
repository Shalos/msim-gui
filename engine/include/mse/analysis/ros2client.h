#pragma once

#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/netsocket.h"
#include "mse/scene/components.h"

// Native C++20 ROS 2 output client supporting rosbridge v2 WebSocket (RFC 6455) and UDP JSON over mse::NetSocket.
// Zero third-party dependencies, no exceptions, no background threads, and zero heap allocations on steady-state
// Publish() calls when the caller provides pre-reserved scratch buffers.
namespace mse
{
    inline constexpr uint8_t WsOpcodeText = 0x01u;
    inline constexpr uint8_t WsOpcodeClose = 0x08u;
    inline constexpr uint8_t WsOpcodePing = 0x09u;
    inline constexpr uint8_t WsOpcodePong = 0x0Au;

    // Standard ROS 2 type string, e.g. "std_msgs/msg/Float64MultiArray", "geometry_msgs/msg/Pose".
    std::string_view ros2TypeName(Ros2MessageType type);

    // Compact message class name for UI detail badges, e.g. "Float64MultiArray", "Pose", "JointState".
    std::string_view ros2ShortTypeName(Ros2MessageType type);

    // Expected fixed channel count for fixed-schema ROS 2 message types, or 0 for variable-width schemas
    // (FLOAT64_MULTI_ARRAY, JOINT_STATE).
    constexpr uint32_t ros2ExpectedChannelCount(Ros2MessageType type)
    {
        switch(type)
        {
        case Ros2MessageType::FLOAT64:
            return 1u;
        case Ros2MessageType::VECTOR3:
            return 3u;
        case Ros2MessageType::TWIST:
        case Ros2MessageType::WRENCH:
            return 6u;
        case Ros2MessageType::POSE:
            return 7u;
        case Ros2MessageType::IMU:
            return 10u;
        case Ros2MessageType::FLOAT64_MULTI_ARRAY:
        case Ros2MessageType::JOINT_STATE:
            return 0u;
        }
        return 0u;
    }

    // Ensures a non-empty ROS 2 topic starts with '/' ("msim/signals" -> "/msim/signals").
    void normalizeRos2Topic(std::string_view topic, std::string& out);

    // RFC 6455 §1.3 Sec-WebSocket-Accept = Base64(SHA-1(clientKey + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11")).
    std::string computeWebSocketAccept(std::string_view clientKey);

    // Encodes a client-to-server RFC 6455 WebSocket frame (FIN=1, MASK=1) into `out` without allocating when reserved.
    void encodeWebSocketFrame(uint8_t opcode, std::span<const uint8_t> payload, uint32_t maskKey, std::vector<uint8_t>& out);

    // Zero-allocation ROS 2 JSON message and rosbridge v2 / UDP envelope formatters (assuming `out` has capacity).
    void formatRos2MessageJson(Ros2MessageType msgType, double time, std::string_view frameId, std::span<const std::string> channels, std::span<const double> values, std::string& out);
    void formatRosbridgeAdvertise(std::string_view topic, Ros2MessageType msgType, std::string& out);
    void formatRosbridgePublish(std::string_view topic, Ros2MessageType msgType, double time, std::string_view frameId, std::span<const std::string> channels, std::span<const double> values, std::string& out);
    void formatRosbridgeUnadvertise(std::string_view topic, std::string& out);
    void formatRos2UdpEnvelope(std::string_view topic, Ros2MessageType msgType, double time, std::string_view frameId, std::span<const std::string> channels, std::span<const double> values, std::string& out);

    class Ros2Client
    {
        public:
        Ros2Client() = default;
        ~Ros2Client();
        Ros2Client(Ros2Client&&) noexcept = default;
        Ros2Client& operator=(Ros2Client&&) noexcept = default;
        Ros2Client(const Ros2Client&) = delete;
        Ros2Client& operator=(const Ros2Client&) = delete;

        // Connects to a rosbridge v2 WebSocket server with bounded timeout, completes the RFC 6455 HTTP 101 Upgrade
        // handshake (validating Sec-WebSocket-Accept), and sends an `advertise` frame for `topic` / `msgType`.
        bool ConnectRosbridge(std::string_view host,
                              uint16_t port,
                              std::string_view topic,
                              Ros2MessageType msgType,
                              uint32_t timeoutMs,
                              std::string& scratchText,
                              std::vector<uint8_t>& scratchWire,
                              uint64_t& outBytes,
                              std::string& error);

        // Opens a non-blocking UDP socket targeting `host:port` for Ros2Transport::UDP_JSON envelopes.
        bool OpenUdp(std::string_view host, uint16_t port, std::string& error);

        // Publishes one sample over the active transport (rosbridge WebSocket text frame or UDP JSON datagram).
        // Never blocks in steady state and performs zero heap allocations when scratch buffers are pre-reserved.
        bool Publish(std::string_view topic,
                     Ros2MessageType msgType,
                     double time,
                     std::string_view frameId,
                     std::span<const std::string> channels,
                     std::span<const double> values,
                     std::string& scratchText,
                     std::vector<uint8_t>& scratchWire,
                     uint64_t& outBytes,
                     std::string& error);

        // For rosbridge, sends best-effort `unadvertise` + RFC 6455 Close (0x08) frames and closes the socket.
        // For UDP, closes the socket.
        void Disconnect(std::string_view topic, std::string& scratchText, std::vector<uint8_t>& scratchWire);

        bool IsConnected() const;

        private:
        uint32_t NextMaskKey();

        NetSocket mSocket;
        Ros2Transport mTransport = Ros2Transport::ROSBRIDGE;
        bool mConnected = false;
        uint32_t mMaskCounter = 0x5A17C391u;
    };
}
