#include "mqttclient.h"

#include <algorithm>

namespace mse
{
    namespace
    {
        void appendBe16(std::vector<uint8_t>& out, uint16_t value)
        {
            out.push_back(static_cast<uint8_t>((value >> 8) & 0xffu));
            out.push_back(static_cast<uint8_t>(value & 0xffu));
        }

        bool appendUtf8(std::vector<uint8_t>& out, std::string_view text)
        {
            if(text.size() > 65535u)
            {
                return false;
            }
            appendBe16(out, static_cast<uint16_t>(text.size()));
            out.insert(out.end(), text.begin(), text.end());
            return true;
        }

        std::string connackReason(uint8_t code)
        {
            switch(code)
            {
            case 1:
                return "unacceptable protocol version";
            case 2:
                return "client identifier rejected";
            case 3:
                return "broker unavailable";
            case 4:
                return "bad username or password";
            case 5:
                return "not authorized";
            default:
                return "broker refused connection (code " + std::to_string(code) + ")";
            }
        }
    }

    bool encodeMqttRemainingLength(uint64_t length, std::vector<uint8_t>& out)
    {
        if(length > MaxMqttRemainingLength)
        {
            return false;
        }
        do
        {
            uint8_t encoded = static_cast<uint8_t>(length % 128u);
            length /= 128u;
            if(length > 0)
            {
                encoded |= 0x80u;
            }
            out.push_back(encoded);
        } while(length > 0);
        return true;
    }

    bool encodeMqttConnect(std::string_view clientId, std::string_view username, std::string_view password, uint16_t keepAliveSec, std::vector<uint8_t>& out)
    {
        out.clear();
        if(clientId.size() > 65535u || username.size() > 65535u || password.size() > 65535u)
        {
            return false;
        }
        const bool hasUser = !username.empty();
        // Per OASIS MQTT 3.1.1 §3.1.2.9, Password Flag MUST be 0 if User Name Flag is 0.
        const bool hasPass = hasUser && !password.empty();
        uint8_t flags = 0x02u;  // CleanSession = 1
        if(hasUser)
        {
            flags |= 0x80u;
        }
        if(hasPass)
        {
            flags |= 0x40u;
        }
        // Variable header (10 bytes): [0x00, 0x04, 'M','Q','T','T', 0x04, flags, keepAliveHi, keepAliveLo]
        const uint64_t remaining = 10u + (2u + clientId.size()) + (hasUser ? (2u + username.size()) : 0u) + (hasPass ? (2u + password.size()) : 0u);
        out.push_back(0x10u);
        if(!encodeMqttRemainingLength(remaining, out))
        {
            out.clear();
            return false;
        }
        if(!appendUtf8(out, "MQTT"))
        {
            out.clear();
            return false;
        }
        out.push_back(0x04u);  // Protocol Level 4 (MQTT 3.1.1)
        out.push_back(flags);
        appendBe16(out, keepAliveSec);
        appendUtf8(out, clientId);
        if(hasUser)
        {
            appendUtf8(out, username);
        }
        if(hasPass)
        {
            appendUtf8(out, password);
        }
        return true;
    }

    bool encodeMqttPublish(std::string_view topic, std::span<const uint8_t> payload, int32_t qos, bool retain, uint16_t packetId, std::vector<uint8_t>& out)
    {
        out.clear();
        if(topic.empty() || topic.size() > 65535u)
        {
            return false;
        }
        const uint8_t qosBits = qos == 1 ? 1u : 0u;
        const uint8_t header = static_cast<uint8_t>(0x30u | (qosBits << 1) | (retain ? 0x01u : 0x00u));
        const uint64_t remaining = (2u + topic.size()) + (qosBits == 1u ? 2u : 0u) + payload.size();
        out.push_back(header);
        if(!encodeMqttRemainingLength(remaining, out))
        {
            out.clear();
            return false;
        }
        appendUtf8(out, topic);
        if(qosBits == 1u)
        {
            appendBe16(out, packetId == 0 ? static_cast<uint16_t>(1u) : packetId);
        }
        out.insert(out.end(), payload.begin(), payload.end());
        return true;
    }

    void encodeMqttPingReq(std::vector<uint8_t>& out)
    {
        out.clear();
        out.push_back(0xC0u);
        out.push_back(0x00u);
    }

    void encodeMqttDisconnect(std::vector<uint8_t>& out)
    {
        out.clear();
        out.push_back(0xE0u);
        out.push_back(0x00u);
    }

    MqttClient::~MqttClient()
    {
        Disconnect();
    }

    bool MqttClient::Connect(std::string_view host,
                             uint16_t port,
                             std::string_view clientId,
                             std::string_view username,
                             std::string_view password,
                             uint16_t keepAliveSec,
                             uint32_t timeoutMs,
                             std::vector<uint8_t>& wireBuf,
                             uint64_t& outConnectBytes,
                             std::string& error)
    {
        Disconnect();
        outConnectBytes = 0;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        const auto remainingMs = [&deadline]() -> uint32_t
        {
            const auto now = std::chrono::steady_clock::now();
            if(now >= deadline)
            {
                return 0u;
            }
            return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        };

        if(!mSocket.ConnectTcp(host, port, timeoutMs, error))
        {
            return false;
        }
        if(!encodeMqttConnect(clientId, username, password, keepAliveSec, wireBuf))
        {
            mSocket.Close();
            error = "failed to encode MQTT CONNECT packet";
            return false;
        }
        outConnectBytes = wireBuf.size();
        if(!mSocket.SendTcpNonBlocking(wireBuf.data(), wireBuf.size(), std::max<uint32_t>(remainingMs(), 1u), error))
        {
            mSocket.Close();
            return false;
        }
        // Wait for 4-byte CONNACK within the bounded connect timeout.
        uint8_t ack[4] = {};
        uint64_t gotTotal = 0;
        while(gotTotal < 4)
        {
            const uint32_t rem = remainingMs();
            if(!mSocket.WaitReadable(rem))
            {
                mSocket.Close();
                error = "MQTT CONNACK timed out";
                return false;
            }
            uint64_t gotNow = 0;
            bool peerClosed = false;
            if(!mSocket.RecvNonBlocking(ack + gotTotal, 4u - gotTotal, gotNow, peerClosed, error))
            {
                mSocket.Close();
                return false;
            }
            gotTotal += gotNow;
            if(peerClosed && gotTotal < 4)
            {
                mSocket.Close();
                error = "MQTT broker closed connection before CONNACK";
                return false;
            }
        }
        if(ack[0] != 0x20u || ack[1] != 0x02u)
        {
            mSocket.Close();
            error = "invalid MQTT CONNACK packet from broker";
            return false;
        }
        if(ack[3] != 0x00u)
        {
            mSocket.Close();
            error = "MQTT CONNACK rejected: " + connackReason(ack[3]);
            return false;
        }
        mConnected = true;
        mNextPacketId = 1u;
        mKeepAliveSec = keepAliveSec;
        mLastTx = std::chrono::steady_clock::now();
        return true;
    }

    bool MqttClient::Publish(std::string_view topic, std::span<const uint8_t> payload, int32_t qos, bool retain, std::vector<uint8_t>& wireBuf, std::string& error)
    {
        if(!mConnected || !mSocket.IsOpen())
        {
            error = "MQTT client is not connected";
            return false;
        }
        uint16_t packetId = 0;
        if(qos == 1)
        {
            packetId = mNextPacketId;
            mNextPacketId = mNextPacketId == 65535u ? static_cast<uint16_t>(1u) : static_cast<uint16_t>(mNextPacketId + 1u);
        }
        if(!encodeMqttPublish(topic, payload, qos, retain, packetId, wireBuf))
        {
            error = "failed to encode MQTT PUBLISH packet";
            return false;
        }
        if(!mSocket.SendTcpNonBlocking(wireBuf.data(), wireBuf.size(), 0u, error))
        {
            mConnected = false;
            mSocket.Close();
            return false;
        }
        const auto now = std::chrono::steady_clock::now();
        if(mKeepAliveSec > 0)
        {
            const auto halfKeepAlive = std::chrono::seconds(std::max<uint16_t>(1u, static_cast<uint16_t>(mKeepAliveSec / 2u)));
            if(now - mLastTx >= halfKeepAlive)
            {
                uint8_t ping[2] = {0xC0u, 0x00u};
                std::string ignored;
                mSocket.SendTcpNonBlocking(ping, sizeof(ping), 0u, ignored);
            }
        }
        mLastTx = now;

        // Non-blocking drain of any pending PUBACK / PINGRESP bytes (0 ms, never stalls OnStep).
        uint8_t rxBuf[256];
        for(uint32_t round = 0; round < 4u; ++round)
        {
            uint64_t readBytes = 0;
            bool peerClosed = false;
            std::string rxErr;
            if(!mSocket.RecvNonBlocking(rxBuf, sizeof(rxBuf), readBytes, peerClosed, rxErr))
            {
                mConnected = false;
                mSocket.Close();
                break;
            }
            if(peerClosed)
            {
                mConnected = false;
                mSocket.Close();
                break;
            }
            if(readBytes < sizeof(rxBuf))
            {
                break;
            }
        }
        return true;
    }

    void MqttClient::Disconnect()
    {
        if(mConnected && mSocket.IsOpen())
        {
            const uint8_t disc[2] = {0xE0u, 0x00u};
            std::string ignored;
            mSocket.SendTcpNonBlocking(disc, sizeof(disc), 10u, ignored);
            // Briefly drain any in-flight PUBACK / broker close so our TCP close is graceful (FIN, not RST).
            uint8_t drain[256];
            for(int iter = 0; iter < 4; ++iter)
            {
                if(!mSocket.WaitReadable(5u))
                {
                    break;
                }
                uint64_t got = 0;
                bool peerClosed = false;
                if(!mSocket.RecvNonBlocking(drain, sizeof(drain), got, peerClosed, ignored) || peerClosed || got == 0)
                {
                    break;
                }
            }
        }
        mSocket.Close();
        mConnected = false;
    }

    bool MqttClient::IsConnected() const
    {
        return mConnected && mSocket.IsOpen();
    }
}
