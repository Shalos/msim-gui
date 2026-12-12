#include "ros2client.h"

#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstring>

namespace mse
{
    namespace
    {
        constexpr std::string_view WsGuid = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

        uint32_t rotl32(uint32_t v, uint32_t shift)
        {
            return (v << shift) | (v >> (32u - shift));
        }

        // Self-contained FIPS 180-4 SHA-1 used strictly for RFC 6455 Sec-WebSocket-Accept validation.
        std::array<uint8_t, 20> sha1Digest(std::string_view input)
        {
            uint32_t h0 = 0x67452301u;
            uint32_t h1 = 0xEFCDAB89u;
            uint32_t h2 = 0x98BADCFEu;
            uint32_t h3 = 0x10325476u;
            uint32_t h4 = 0xC3D2E1F0u;

            const uint64_t bitLen = static_cast<uint64_t>(input.size()) * 8u;
            std::vector<uint8_t> padded;
            padded.reserve(input.size() + 72u);
            padded.insert(padded.end(), reinterpret_cast<const uint8_t*>(input.data()), reinterpret_cast<const uint8_t*>(input.data()) + input.size());
            padded.push_back(0x80u);
            while((padded.size() % 64u) != 56u)
            {
                padded.push_back(0x00u);
            }
            for(int shift = 56; shift >= 0; shift -= 8)
            {
                padded.push_back(static_cast<uint8_t>((bitLen >> shift) & 0xffu));
            }

            uint32_t w[80];
            for(uint64_t offset = 0; offset < padded.size(); offset += 64u)
            {
                const uint8_t* block = padded.data() + offset;
                for(uint32_t i = 0; i < 16u; ++i)
                {
                    w[i] = (static_cast<uint32_t>(block[i * 4u]) << 24)
                           | (static_cast<uint32_t>(block[i * 4u + 1u]) << 16)
                           | (static_cast<uint32_t>(block[i * 4u + 2u]) << 8)
                           | static_cast<uint32_t>(block[i * 4u + 3u]);
                }
                for(uint32_t i = 16u; i < 80u; ++i)
                {
                    w[i] = rotl32(w[i - 3u] ^ w[i - 8u] ^ w[i - 14u] ^ w[i - 16u], 1u);
                }

                uint32_t a = h0;
                uint32_t b = h1;
                uint32_t c = h2;
                uint32_t d = h3;
                uint32_t e = h4;

                for(uint32_t i = 0; i < 80u; ++i)
                {
                    uint32_t f = 0;
                    uint32_t k = 0;
                    if(i < 20u)
                    {
                        f = (b & c) | ((~b) & d);
                        k = 0x5A827999u;
                    }
                    else if(i < 40u)
                    {
                        f = b ^ c ^ d;
                        k = 0x6ED9EBA1u;
                    }
                    else if(i < 60u)
                    {
                        f = (b & c) | (b & d) | (c & d);
                        k = 0x8F1BBCDCu;
                    }
                    else
                    {
                        f = b ^ c ^ d;
                        k = 0xCA62C1D6u;
                    }
                    const uint32_t temp = rotl32(a, 5u) + f + e + k + w[i];
                    e = d;
                    d = c;
                    c = rotl32(b, 30u);
                    b = a;
                    a = temp;
                }
                h0 += a;
                h1 += b;
                h2 += c;
                h3 += d;
                h4 += e;
            }

            std::array<uint8_t, 20> out{};
            const uint32_t words[5] = {h0, h1, h2, h3, h4};
            for(uint32_t i = 0; i < 5u; ++i)
            {
                out[i * 4u + 0u] = static_cast<uint8_t>((words[i] >> 24) & 0xffu);
                out[i * 4u + 1u] = static_cast<uint8_t>((words[i] >> 16) & 0xffu);
                out[i * 4u + 2u] = static_cast<uint8_t>((words[i] >> 8) & 0xffu);
                out[i * 4u + 3u] = static_cast<uint8_t>(words[i] & 0xffu);
            }
            return out;
        }

        std::string encodeBase64(std::span<const uint8_t> data)
        {
            static constexpr char Alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
            std::string out;
            out.reserve(((data.size() + 2u) / 3u) * 4u);
            uint64_t i = 0;
            while(i + 3u <= data.size())
            {
                const uint32_t triple = (static_cast<uint32_t>(data[i]) << 16) | (static_cast<uint32_t>(data[i + 1u]) << 8) | static_cast<uint32_t>(data[i + 2u]);
                out.push_back(Alphabet[(triple >> 18) & 0x3fu]);
                out.push_back(Alphabet[(triple >> 12) & 0x3fu]);
                out.push_back(Alphabet[(triple >> 6) & 0x3fu]);
                out.push_back(Alphabet[triple & 0x3fu]);
                i += 3u;
            }
            const uint64_t rem = data.size() - i;
            if(rem == 1u)
            {
                const uint32_t triple = static_cast<uint32_t>(data[i]) << 16;
                out.push_back(Alphabet[(triple >> 18) & 0x3fu]);
                out.push_back(Alphabet[(triple >> 12) & 0x3fu]);
                out.push_back('=');
                out.push_back('=');
            }
            else if(rem == 2u)
            {
                const uint32_t triple = (static_cast<uint32_t>(data[i]) << 16) | (static_cast<uint32_t>(data[i + 1u]) << 8);
                out.push_back(Alphabet[(triple >> 18) & 0x3fu]);
                out.push_back(Alphabet[(triple >> 12) & 0x3fu]);
                out.push_back(Alphabet[(triple >> 6) & 0x3fu]);
                out.push_back('=');
            }
            return out;
        }

        void appendInt64(std::string& out, int64_t value)
        {
            char buffer[32];
            const std::to_chars_result res = std::to_chars(buffer, buffer + sizeof(buffer), value);
            if(res.ec == std::errc())
            {
                out.append(buffer, res.ptr);
            }
        }

        void appendJsonDouble(std::string& out, double value)
        {
            if(!std::isfinite(value))
            {
                out.append("0");
                return;
            }
            if(value == 0.0)
            {
                value = 0.0;
            }
            char buffer[48];
            const std::to_chars_result res = std::to_chars(buffer, buffer + sizeof(buffer), value);
            if(res.ec == std::errc())
            {
                out.append(buffer, res.ptr);
            }
            else
            {
                out.append("0");
            }
        }

        void appendJsonString(std::string& out, std::string_view text)
        {
            static constexpr char Hex[] = "0123456789abcdef";
            out.push_back('"');
            for(const char raw : text)
            {
                const unsigned char c = static_cast<unsigned char>(raw);
                switch(c)
                {
                case '"':
                    out.append("\\\"");
                    break;
                case '\\':
                    out.append("\\\\");
                    break;
                case '\b':
                    out.append("\\b");
                    break;
                case '\f':
                    out.append("\\f");
                    break;
                case '\n':
                    out.append("\\n");
                    break;
                case '\r':
                    out.append("\\r");
                    break;
                case '\t':
                    out.append("\\t");
                    break;
                default:
                    if(c < 0x20u)
                    {
                        out.append("\\u00");
                        out.push_back(Hex[(c >> 4) & 0x0fu]);
                        out.push_back(Hex[c & 0x0fu]);
                    }
                    else
                    {
                        out.push_back(raw);
                    }
                    break;
                }
            }
            out.push_back('"');
        }

        double channelOrZero(std::span<const double> values, uint64_t index)
        {
            return index < values.size() ? values[index] : 0.0;
        }

        void appendVec3Fields(std::string& out, double x, double y, double z)
        {
            out.append("{\"x\":");
            appendJsonDouble(out, x);
            out.append(",\"y\":");
            appendJsonDouble(out, y);
            out.append(",\"z\":");
            appendJsonDouble(out, z);
            out.push_back('}');
        }

        void appendRosHeader(std::string& out, double time, std::string_view frameId)
        {
            const double clamped = (std::isfinite(time) && time >= 0.0) ? time : 0.0;
            int64_t sec = static_cast<int64_t>(std::floor(clamped));
            int64_t nsec = static_cast<int64_t>(std::llround((clamped - static_cast<double>(sec)) * 1e9));
            if(nsec >= 1000000000LL)
            {
                sec += 1;
                nsec -= 1000000000LL;
            }
            if(nsec < 0)
            {
                nsec = 0;
            }
            out.append("{\"stamp\":{\"sec\":");
            appendInt64(out, sec);
            out.append(",\"nanosec\":");
            appendInt64(out, nsec);
            out.append("},\"frame_id\":");
            appendJsonString(out, frameId);
            out.push_back('}');
        }

        void appendRos2MessageBody(Ros2MessageType msgType, double time, std::string_view frameId, std::span<const std::string> channels, std::span<const double> values, std::string& out)
        {
            switch(msgType)
            {
            case Ros2MessageType::FLOAT64:
                out.append("{\"data\":");
                appendJsonDouble(out, channelOrZero(values, 0));
                out.push_back('}');
                break;

            case Ros2MessageType::FLOAT64_MULTI_ARRAY:
                out.append("{\"layout\":{\"dim\":[],\"data_offset\":0},\"data\":[");
                for(uint64_t i = 0; i < values.size(); ++i)
                {
                    if(i > 0)
                    {
                        out.push_back(',');
                    }
                    appendJsonDouble(out, values[i]);
                }
                out.append("]}");
                break;

            case Ros2MessageType::VECTOR3:
                appendVec3Fields(out, channelOrZero(values, 0), channelOrZero(values, 1), channelOrZero(values, 2));
                break;

            case Ros2MessageType::TWIST:
                out.append("{\"linear\":");
                appendVec3Fields(out, channelOrZero(values, 0), channelOrZero(values, 1), channelOrZero(values, 2));
                out.append(",\"angular\":");
                appendVec3Fields(out, channelOrZero(values, 3), channelOrZero(values, 4), channelOrZero(values, 5));
                out.push_back('}');
                break;

            case Ros2MessageType::WRENCH:
                out.append("{\"force\":");
                appendVec3Fields(out, channelOrZero(values, 0), channelOrZero(values, 1), channelOrZero(values, 2));
                out.append(",\"torque\":");
                appendVec3Fields(out, channelOrZero(values, 3), channelOrZero(values, 4), channelOrZero(values, 5));
                out.push_back('}');
                break;

            case Ros2MessageType::POSE:
                // Scalar-first quaternion convention [x, y, z, qw, qx, qy, qz] matching spatial Body.position.
                out.append("{\"position\":");
                appendVec3Fields(out, channelOrZero(values, 0), channelOrZero(values, 1), channelOrZero(values, 2));
                out.append(",\"orientation\":{\"x\":");
                appendJsonDouble(out, channelOrZero(values, 4));
                out.append(",\"y\":");
                appendJsonDouble(out, channelOrZero(values, 5));
                out.append(",\"z\":");
                appendJsonDouble(out, channelOrZero(values, 6));
                out.append(",\"w\":");
                appendJsonDouble(out, channelOrZero(values, 3));
                out.append("}}");
                break;

            case Ros2MessageType::JOINT_STATE:
                out.append("{\"header\":");
                appendRosHeader(out, time, frameId);
                out.append(",\"name\":[");
                for(uint64_t i = 0; i < values.size(); ++i)
                {
                    if(i > 0)
                    {
                        out.push_back(',');
                    }
                    if(i < channels.size() && !channels[i].empty())
                    {
                        appendJsonString(out, channels[i]);
                    }
                    else
                    {
                        out.append("\"ch");
                        appendInt64(out, static_cast<int64_t>(i + 1u));
                        out.push_back('"');
                    }
                }
                out.append("],\"position\":[");
                for(uint64_t i = 0; i < values.size(); ++i)
                {
                    if(i > 0)
                    {
                        out.push_back(',');
                    }
                    appendJsonDouble(out, values[i]);
                }
                out.append("],\"velocity\":[],\"effort\":[]}");
                break;

            case Ros2MessageType::IMU:
                // Scalar-first quaternion convention [qw, qx, qy, qz, wx, wy, wz, ax, ay, az].
                out.append("{\"header\":");
                appendRosHeader(out, time, frameId);
                out.append(",\"orientation\":{\"x\":");
                appendJsonDouble(out, channelOrZero(values, 1));
                out.append(",\"y\":");
                appendJsonDouble(out, channelOrZero(values, 2));
                out.append(",\"z\":");
                appendJsonDouble(out, channelOrZero(values, 3));
                out.append(",\"w\":");
                appendJsonDouble(out, channelOrZero(values, 0));
                out.append("},\"angular_velocity\":");
                appendVec3Fields(out, channelOrZero(values, 4), channelOrZero(values, 5), channelOrZero(values, 6));
                out.append(",\"linear_acceleration\":");
                appendVec3Fields(out, channelOrZero(values, 7), channelOrZero(values, 8), channelOrZero(values, 9));
                out.push_back('}');
                break;
            }
        }

        char toLowerAscii(char c)
        {
            return (c >= 'A' && c <= 'Z') ? static_cast<char>(c - 'A' + 'a') : c;
        }

        bool iequalsPrefix(std::string_view line, std::string_view prefix)
        {
            if(line.size() < prefix.size())
            {
                return false;
            }
            for(uint64_t i = 0; i < prefix.size(); ++i)
            {
                if(toLowerAscii(line[i]) != toLowerAscii(prefix[i]))
                {
                    return false;
                }
            }
            return true;
        }

        std::string_view trimSpaces(std::string_view text)
        {
            while(!text.empty() && (text.front() == ' ' || text.front() == '\t' || text.front() == '\r'))
            {
                text.remove_prefix(1);
            }
            while(!text.empty() && (text.back() == ' ' || text.back() == '\t' || text.back() == '\r'))
            {
                text.remove_suffix(1);
            }
            return text;
        }
    }

    std::string_view ros2TypeName(Ros2MessageType type)
    {
        switch(type)
        {
        case Ros2MessageType::FLOAT64_MULTI_ARRAY:
            return "std_msgs/msg/Float64MultiArray";
        case Ros2MessageType::FLOAT64:
            return "std_msgs/msg/Float64";
        case Ros2MessageType::VECTOR3:
            return "geometry_msgs/msg/Vector3";
        case Ros2MessageType::TWIST:
            return "geometry_msgs/msg/Twist";
        case Ros2MessageType::WRENCH:
            return "geometry_msgs/msg/Wrench";
        case Ros2MessageType::POSE:
            return "geometry_msgs/msg/Pose";
        case Ros2MessageType::JOINT_STATE:
            return "sensor_msgs/msg/JointState";
        case Ros2MessageType::IMU:
            return "sensor_msgs/msg/Imu";
        }
        return "std_msgs/msg/Float64MultiArray";
    }

    std::string_view ros2ShortTypeName(Ros2MessageType type)
    {
        switch(type)
        {
        case Ros2MessageType::FLOAT64_MULTI_ARRAY:
            return "Float64MultiArray";
        case Ros2MessageType::FLOAT64:
            return "Float64";
        case Ros2MessageType::VECTOR3:
            return "Vector3";
        case Ros2MessageType::TWIST:
            return "Twist";
        case Ros2MessageType::WRENCH:
            return "Wrench";
        case Ros2MessageType::POSE:
            return "Pose";
        case Ros2MessageType::JOINT_STATE:
            return "JointState";
        case Ros2MessageType::IMU:
            return "Imu";
        }
        return "Float64MultiArray";
    }

    void normalizeRos2Topic(std::string_view topic, std::string& out)
    {
        out.clear();
        if(topic.empty())
        {
            return;
        }
        if(topic.front() != '/')
        {
            out.push_back('/');
        }
        out.append(topic);
    }

    std::string computeWebSocketAccept(std::string_view clientKey)
    {
        std::string combined;
        combined.reserve(clientKey.size() + WsGuid.size());
        combined.append(clientKey);
        combined.append(WsGuid);
        const std::array<uint8_t, 20> digest = sha1Digest(combined);
        return encodeBase64(digest);
    }

    void encodeWebSocketFrame(uint8_t opcode, std::span<const uint8_t> payload, uint32_t maskKey, std::vector<uint8_t>& out)
    {
        out.clear();
        out.push_back(static_cast<uint8_t>(0x80u | (opcode & 0x0fu)));
        const uint64_t len = payload.size();
        if(len < 126u)
        {
            out.push_back(static_cast<uint8_t>(0x80u | len));
        }
        else if(len <= 65535u)
        {
            out.push_back(static_cast<uint8_t>(0x80u | 126u));
            out.push_back(static_cast<uint8_t>((len >> 8) & 0xffu));
            out.push_back(static_cast<uint8_t>(len & 0xffu));
        }
        else
        {
            out.push_back(static_cast<uint8_t>(0x80u | 127u));
            for(int shift = 56; shift >= 0; shift -= 8)
            {
                out.push_back(static_cast<uint8_t>((len >> shift) & 0xffu));
            }
        }
        const uint8_t mask[4] = {
            static_cast<uint8_t>((maskKey >> 24) & 0xffu),
            static_cast<uint8_t>((maskKey >> 16) & 0xffu),
            static_cast<uint8_t>((maskKey >> 8) & 0xffu),
            static_cast<uint8_t>(maskKey & 0xffu),
        };
        out.push_back(mask[0]);
        out.push_back(mask[1]);
        out.push_back(mask[2]);
        out.push_back(mask[3]);
        const uint64_t payloadOffset = out.size();
        out.resize(payloadOffset + len);
        for(uint64_t i = 0; i < len; ++i)
        {
            out[payloadOffset + i] = static_cast<uint8_t>(payload[i] ^ mask[i & 3u]);
        }
    }

    void formatRos2MessageJson(Ros2MessageType msgType, double time, std::string_view frameId, std::span<const std::string> channels, std::span<const double> values, std::string& out)
    {
        out.clear();
        appendRos2MessageBody(msgType, time, frameId, channels, values, out);
    }

    void formatRosbridgeAdvertise(std::string_view topic, Ros2MessageType msgType, std::string& out)
    {
        out.clear();
        out.append("{\"op\":\"advertise\",\"topic\":");
        appendJsonString(out, topic);
        out.append(",\"type\":");
        appendJsonString(out, ros2TypeName(msgType));
        out.push_back('}');
    }

    void formatRosbridgePublish(std::string_view topic, Ros2MessageType msgType, double time, std::string_view frameId, std::span<const std::string> channels, std::span<const double> values, std::string& out)
    {
        out.clear();
        out.append("{\"op\":\"publish\",\"topic\":");
        appendJsonString(out, topic);
        out.append(",\"msg\":");
        appendRos2MessageBody(msgType, time, frameId, channels, values, out);
        out.push_back('}');
    }

    void formatRosbridgeUnadvertise(std::string_view topic, std::string& out)
    {
        out.clear();
        out.append("{\"op\":\"unadvertise\",\"topic\":");
        appendJsonString(out, topic);
        out.push_back('}');
    }

    void formatRos2UdpEnvelope(std::string_view topic, Ros2MessageType msgType, double time, std::string_view frameId, std::span<const std::string> channels, std::span<const double> values, std::string& out)
    {
        out.clear();
        out.append("{\"topic\":");
        appendJsonString(out, topic);
        out.append(",\"type\":");
        appendJsonString(out, ros2TypeName(msgType));
        out.append(",\"t\":");
        appendJsonDouble(out, time);
        out.append(",\"msg\":");
        appendRos2MessageBody(msgType, time, frameId, channels, values, out);
        out.push_back('}');
    }

    Ros2Client::~Ros2Client()
    {
        mSocket.Close();
        mConnected = false;
    }

    uint32_t Ros2Client::NextMaskKey()
    {
        mMaskCounter = mMaskCounter * 1664525u + 1013904223u;
        return mMaskCounter == 0u ? 0xA5A55A5Au : mMaskCounter;
    }

    bool Ros2Client::ConnectRosbridge(std::string_view host,
                                      uint16_t port,
                                      std::string_view topic,
                                      Ros2MessageType msgType,
                                      uint32_t timeoutMs,
                                      std::string& scratchText,
                                      std::vector<uint8_t>& scratchWire,
                                      uint64_t& outBytes,
                                      std::string& error)
    {
        mSocket.Close();
        mConnected = false;
        mTransport = Ros2Transport::ROSBRIDGE;
        outBytes = 0;

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
        if(!mSocket.ConnectTcp(host, port, timeoutMs, error))
        {
            return false;
        }

        const auto remainingMs = [&]() -> uint32_t
        {
            const auto now = std::chrono::steady_clock::now();
            if(now >= deadline)
            {
                return 0u;
            }
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
            return ms > 0 ? static_cast<uint32_t>(ms) : 1u;
        };

        // Generate a deterministic 16-byte nonce -> 24-character Base64 Sec-WebSocket-Key.
        uint8_t nonce[16];
        for(uint32_t i = 0; i < 4u; ++i)
        {
            const uint32_t k = NextMaskKey();
            nonce[i * 4u + 0u] = static_cast<uint8_t>((k >> 24) & 0xffu);
            nonce[i * 4u + 1u] = static_cast<uint8_t>((k >> 16) & 0xffu);
            nonce[i * 4u + 2u] = static_cast<uint8_t>((k >> 8) & 0xffu);
            nonce[i * 4u + 3u] = static_cast<uint8_t>(k & 0xffu);
        }
        const std::string wsKey = encodeBase64(nonce);
        const std::string expectedAccept = computeWebSocketAccept(wsKey);

        std::string request;
        request.reserve(256u + host.size());
        request.append("GET / HTTP/1.1\r\nHost: ");
        request.append(host);
        request.push_back(':');
        appendInt64(request, static_cast<int64_t>(port));
        request.append("\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: ");
        request.append(wsKey);
        request.append("\r\nSec-WebSocket-Version: 13\r\n\r\n");

        if(!mSocket.SendTcpNonBlocking(request.data(), request.size(), remainingMs(), error))
        {
            mSocket.Close();
            return false;
        }

        // Read HTTP 101 response headers up to \r\n\r\n within remaining timeoutMs.
        std::string response;
        response.reserve(512u);
        uint8_t chunk[256];
        uint64_t headerEnd = std::string::npos;
        while(headerEnd == std::string::npos)
        {
            uint64_t got = 0;
            bool peerClosed = false;
            if(!mSocket.RecvNonBlocking(chunk, sizeof(chunk), got, peerClosed, error))
            {
                mSocket.Close();
                return false;
            }
            if(got > 0)
            {
                response.append(reinterpret_cast<const char*>(chunk), static_cast<size_t>(got));
                headerEnd = response.find("\r\n\r\n");
                if(headerEnd != std::string::npos)
                {
                    break;
                }
                if(response.size() > 4096u)
                {
                    mSocket.Close();
                    error = "WebSocket handshake response headers too large";
                    return false;
                }
                continue;
            }
            if(peerClosed)
            {
                mSocket.Close();
                error = "rosbridge server closed connection during WebSocket handshake";
                return false;
            }
            const uint32_t waitMs = remainingMs();
            if(waitMs == 0 || !mSocket.WaitReadable(waitMs))
            {
                mSocket.Close();
                error = "timed out waiting for WebSocket 101 Switching Protocols";
                return false;
            }
        }

        const std::string_view headers(response.data(), headerEnd);
        const uint64_t firstLineEnd = headers.find("\r\n");
        const std::string_view statusLine = firstLineEnd == std::string_view::npos ? headers : headers.substr(0, firstLineEnd);
        if(!statusLine.starts_with("HTTP/") || statusLine.find(" 101") == std::string_view::npos)
        {
            mSocket.Close();
            error = "WebSocket handshake rejected: expected HTTP 101 Switching Protocols";
            return false;
        }

        bool acceptMatched = false;
        uint64_t pos = firstLineEnd == std::string_view::npos ? headers.size() : (firstLineEnd + 2u);
        while(pos < headers.size())
        {
            const uint64_t next = headers.find("\r\n", pos);
            const std::string_view line = next == std::string_view::npos ? headers.substr(pos) : headers.substr(pos, next - pos);
            if(iequalsPrefix(line, "sec-websocket-accept:"))
            {
                const std::string_view value = trimSpaces(line.substr(21));
                acceptMatched = (value == expectedAccept);
                break;
            }
            if(next == std::string_view::npos)
            {
                break;
            }
            pos = next + 2u;
        }
        if(!acceptMatched)
        {
            mSocket.Close();
            error = "WebSocket handshake failed: invalid or missing Sec-WebSocket-Accept";
            return false;
        }

        // Advertise topic to rosbridge v2 immediately after handshake.
        formatRosbridgeAdvertise(topic, msgType, scratchText);
        const std::span<const uint8_t> advBytes(reinterpret_cast<const uint8_t*>(scratchText.data()), scratchText.size());
        encodeWebSocketFrame(WsOpcodeText, advBytes, NextMaskKey(), scratchWire);
        if(!mSocket.SendTcpNonBlocking(scratchWire.data(), scratchWire.size(), remainingMs(), error))
        {
            mSocket.Close();
            return false;
        }
        outBytes = scratchWire.size();
        mConnected = true;
        return true;
    }

    bool Ros2Client::OpenUdp(std::string_view host, uint16_t port, std::string& error)
    {
        mSocket.Close();
        mConnected = false;
        mTransport = Ros2Transport::UDP_JSON;
        if(!mSocket.OpenUdp(host, port, error))
        {
            return false;
        }
        mConnected = true;
        return true;
    }

    bool Ros2Client::Publish(std::string_view topic,
                             Ros2MessageType msgType,
                             double time,
                             std::string_view frameId,
                             std::span<const std::string> channels,
                             std::span<const double> values,
                             std::string& scratchText,
                             std::vector<uint8_t>& scratchWire,
                             uint64_t& outBytes,
                             std::string& error)
    {
        outBytes = 0;
        if(!mConnected || !mSocket.IsOpen())
        {
            error = "ROS 2 output is not connected";
            return false;
        }
        if(mTransport == Ros2Transport::UDP_JSON)
        {
            formatRos2UdpEnvelope(topic, msgType, time, frameId, channels, values, scratchText);
            outBytes = scratchText.size();
            return mSocket.SendUdp(scratchText.data(), scratchText.size(), error);
        }

        // Drain any incoming rosbridge responses/pings with 0 ms non-blocking reads so peer close is detected promptly.
        uint8_t drain[128];
        for(int iter = 0; iter < 4; ++iter)
        {
            uint64_t got = 0;
            bool peerClosed = false;
            std::string recvErr;
            if(!mSocket.RecvNonBlocking(drain, sizeof(drain), got, peerClosed, recvErr))
            {
                mConnected = false;
                mSocket.Close();
                error = recvErr;
                return false;
            }
            if(peerClosed)
            {
                mConnected = false;
                mSocket.Close();
                error = "rosbridge server closed connection";
                return false;
            }
            if(got == 0)
            {
                break;
            }
        }

        formatRosbridgePublish(topic, msgType, time, frameId, channels, values, scratchText);
        const std::span<const uint8_t> pubBytes(reinterpret_cast<const uint8_t*>(scratchText.data()), scratchText.size());
        encodeWebSocketFrame(WsOpcodeText, pubBytes, NextMaskKey(), scratchWire);
        outBytes = scratchWire.size();
        if(!mSocket.SendTcpNonBlocking(scratchWire.data(), scratchWire.size(), 0u, error))
        {
            mConnected = false;
            mSocket.Close();
            return false;
        }
        return true;
    }

    void Ros2Client::Disconnect(std::string_view topic, std::string& scratchText, std::vector<uint8_t>& scratchWire)
    {
        if(mConnected && mSocket.IsOpen() && mTransport == Ros2Transport::ROSBRIDGE)
        {
            std::string ignored;
            formatRosbridgeUnadvertise(topic, scratchText);
            const std::span<const uint8_t> unadvBytes(reinterpret_cast<const uint8_t*>(scratchText.data()), scratchText.size());
            encodeWebSocketFrame(WsOpcodeText, unadvBytes, NextMaskKey(), scratchWire);
            mSocket.SendTcpNonBlocking(scratchWire.data(), scratchWire.size(), 0u, ignored);

            // RFC 6455 Close frame (opcode 0x08) with normal closure code 1000 (0x03 0xE8).
            const uint8_t closePayload[2] = {0x03u, 0xE8u};
            encodeWebSocketFrame(WsOpcodeClose, closePayload, NextMaskKey(), scratchWire);
            mSocket.SendTcpNonBlocking(scratchWire.data(), scratchWire.size(), 0u, ignored);
        }
        mConnected = false;
        mSocket.Close();
    }

    bool Ros2Client::IsConnected() const
    {
        return mConnected && mSocket.IsOpen();
    }
}
