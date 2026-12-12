#pragma once

#include <chrono>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/netsocket.h"

// Native OASIS MQTT 3.1.1 client built directly over mse::NetSocket.
// Zero third-party dependencies, no exceptions, no background threads, and zero heap allocations on steady-state
// Publish() calls when caller provides a pre-reserved wire buffer.
namespace mse
{
    inline constexpr uint32_t MaxMqttRemainingLength = 268435455u;

    // Encodes an MQTT 3.1.1 variable-length remaining length (1..4 bytes) by appending to `out`.
    bool encodeMqttRemainingLength(uint64_t length, std::vector<uint8_t>& out);

    // Pure zero-allocation MQTT 3.1.1 packet encoders (clear `out` and write within reserved capacity).
    bool encodeMqttConnect(std::string_view clientId, std::string_view username, std::string_view password, uint16_t keepAliveSec, std::vector<uint8_t>& out);
    bool encodeMqttPublish(std::string_view topic, std::span<const uint8_t> payload, int32_t qos, bool retain, uint16_t packetId, std::vector<uint8_t>& out);
    void encodeMqttPingReq(std::vector<uint8_t>& out);
    void encodeMqttDisconnect(std::vector<uint8_t>& out);

    class MqttClient
    {
        public:
        MqttClient() = default;
        ~MqttClient();
        MqttClient(MqttClient&&) noexcept = default;
        MqttClient& operator=(MqttClient&&) noexcept = default;
        MqttClient(const MqttClient&) = delete;
        MqttClient& operator=(const MqttClient&) = delete;

        // Connects to an MQTT 3.1.1 broker with bounded timeout, sends CONNECT, and validates the 4-byte CONNACK.
        // Never includes `password` in `error`.
        bool Connect(std::string_view host,
                     uint16_t port,
                     std::string_view clientId,
                     std::string_view username,
                     std::string_view password,
                     uint16_t keepAliveSec,
                     uint32_t timeoutMs,
                     std::vector<uint8_t>& wireBuf,
                     uint64_t& outConnectBytes,
                     std::string& error);

        // Encodes and transmits a PUBLISH packet non-blockingly using `wireBuf`, then drains any pending PUBACK /
        // PINGRESP bytes with a 0 ms non-blocking read. Allocates nothing on success.
        bool Publish(std::string_view topic, std::span<const uint8_t> payload, int32_t qos, bool retain, std::vector<uint8_t>& wireBuf, std::string& error);

        // Sends a best-effort DISCONNECT packet and closes the TCP socket.
        void Disconnect();

        bool IsConnected() const;

        private:
        NetSocket mSocket;
        bool mConnected = false;
        uint16_t mNextPacketId = 1;
        uint16_t mKeepAliveSec = 60;
        std::chrono::steady_clock::time_point mLastTx{};
    };
}
