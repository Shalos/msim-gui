#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace mse
{
    // Whole-file reads. Return nothing (and log an error naming the path) if the file cannot be read.
    std::optional<std::string> readTextFile(const std::filesystem::path& path);
    std::optional<std::vector<uint8_t>> readBinaryFile(const std::filesystem::path& path);

    // Whole-file writes. The data goes to a new temporary file in the same directory ("<name>.<process>-<n>.part", a
    // name no file had: created exclusively, so no file of the user's is written over or removed), which then
    // replaces the target, so a failed or interrupted write - a full disk, a directory that cannot be written -
    // never leaves a half-written file under the target name, and a failed one leaves no temporary file either.
    // Missing parent directories are created. Return false (and log an error naming the path) on failure.
    bool writeTextFile(const std::filesystem::path& path, std::string_view text);
    bool writeBinaryFile(const std::filesystem::path& path, std::span<const uint8_t> data);
    // The same for a file made of several parts one after the other, with the permissions the file gets before it
    // replaces the target (perms::unknown: as created). False with `error` (one line naming the path); nothing is
    // logged.
    bool writeFileParts(const std::filesystem::path& path, std::span<const std::span<const uint8_t>> parts, std::filesystem::perms permissions, std::string& error);
}
