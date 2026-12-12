#pragma once

#include <cstdint>
#include <filesystem>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "mse/scene/components.h"

// Zero-allocation wire formatters, channel-name resolution and telemetry structures shared by all external signal
// output blocks (file_output, ...). Formatting functions write strictly into caller-owned pre-allocated buffers so
// steady-state simulation steps perform zero heap allocations.
namespace mse
{
    inline constexpr char BinaryFrameMagic[4] = {'M', 'S', 'I', 'M'};
    inline constexpr uint8_t BinaryFrameVersion = 1;
    inline constexpr uint8_t BinaryFlagFloat32 = 1u << 0;
    inline constexpr uint8_t BinaryFlagIncludeTime = 1u << 1;

    // "csv", "tsv", "json_object", "json_array", "binary_f64", "binary_f32"
    std::string_view getBlockOutputFormatName(BlockOutputFormat format);

    // True for binary_f64 and binary_f32.
    constexpr bool isBinaryOutputFormat(BlockOutputFormat format)
    {
        return format == BlockOutputFormat::BINARY_F64 || format == BlockOutputFormat::BINARY_F32;
    }

    // Resolved, unique, non-empty channel names for an external output block's combined inputs.
    struct OutputChannelSpec
    {
        std::vector<std::string> Names;
    };

    // Combines inferred input labels with optional comma-separated Block.output_fields overrides and deduplicates any
    // colliding names deterministically ("x", "x_2", ...).
    OutputChannelSpec resolveOutputChannels(std::span<const std::string> inferredLabels, std::string_view outputFieldsOverride);

    // Live runtime telemetry for one external output block (reported by sim.status).
    struct OutputStatus
    {
        std::string Name;
        BlockKind Kind = BlockKind::FILE_OUTPUT;
        bool Enabled = true;
        bool Connected = false;
        std::string Target;
        BlockOutputFormat Format = BlockOutputFormat::CSV;
        // Optional format string override (e.g. ROS 2 message type "geometry_msgs/msg/Pose"); when empty,
        // getBlockOutputFormatName(Format) is reported.
        std::string FormatLabel;
        uint32_t Channels = 0;
        uint64_t Sent = 0;
        uint64_t Bytes = 0;
        uint64_t Dropped = 0;
        std::string LastError;
    };

    // Run-level configuration governing external output blocks.
    struct BlockOutputOptions
    {
        // False disables actual disk/network/serial I/O while still formatting into pre-allocated scratch buffers so
        // telemetry and coverage checks observe real wire-level byte counts hermetically.
        bool EnableExternalOutputs = true;
        // Relative file paths resolve against BaseDirectory (current working directory if empty).
        std::filesystem::path BaseDirectory;
        // If non-empty, every resolved output path must lie inside SandboxDirectory (checked via isPathInside before
        // creating directories or opening files). A sandbox escape is always a hard error regardless of on_error.
        std::filesystem::path SandboxDirectory;
    };

    // Decodes escape sequences (\n, \r, \t, \\) in a message delimiter string into `out`.
    void decodeEscapeDelimiter(std::string_view raw, std::string& out);

    // Zero-allocation wire formatters (assuming `out` has sufficient reserved capacity).
    void formatCsvHeader(std::span<const std::string> channels, bool includeTime, char delimiter, std::string& out);
    void formatCsvRow(double time, std::span<const double> values, bool includeTime, char delimiter, std::string& out);
    void formatJsonObject(double time, uint64_t step, std::span<const std::string> channels, std::span<const double> values, bool includeTime, std::string& out);
    void formatJsonArray(double time, uint64_t step, std::span<const double> values, bool includeTime, std::string& out);
    void formatBinaryFrame(double time, uint64_t step, std::span<const double> values, bool includeTime, bool float32, std::vector<uint8_t>& out);
}
