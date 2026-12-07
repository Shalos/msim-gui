#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include "mse/core/json.h"
#include "mse/sim/recording.h"

// The results file ".msimres": a recording (the description of the simulated model and its frames) in a binary form
// with checksums. docs/results-format.md describes it.
namespace mse
{
    // The newest version this program writes and reads. A reader refuses a newer one. Version 2 is version 1
    // followed by the contact section (the recording's ContactLog: the table of colliders and the events); a
    // recording whose log has neither colliders nor events is still written as version 1, byte for byte what it
    // was, so a program that knows only version 1 reads every file of a run without colliders and says of the
    // others that their version is newer. Version 3 is written for a recording with block outputs (its
    // description's member "blocks", and at the end of every frame one value per block), with the contact section
    // after the frames if the run had colliders; a recording without blocks is written as version 1 or 2, byte for
    // byte as before. Version 4 is version 3 for a recording with a block of more than one value (a vector signal:
    // its entry of "blocks" has "width", and every frame holds that many values for it); a recording whose blocks all
    // have one value is written as version 3, byte for byte as before. Version 5 is written for a recording with
    // non-gravity ForceComponent elements (its description's member "forces", and 6 doubles per force - Fx, Fy, Fz,
    // Tx, Ty, Tz - before the block outputs in every frame); blocks (scalar or vector) and contacts are optional in
    // version 5, and recordings without force elements stay version 1 to 4 byte for byte as before.
    inline constexpr uint32_t ResultsFormatVersion = 5;
    // Largest description (the model as JSON text) a reader accepts: 16 MiB, some tens of thousands of bodies.
    inline constexpr uint64_t MaxResultsDescriptionBytes = 16ull * 1024 * 1024;
    // Largest table of colliders (JSON text) a reader accepts: 16 MiB, far more than the 4096 colliders a world
    // takes by default need.
    inline constexpr uint64_t MaxResultsColliderTableBytes = 16ull * 1024 * 1024;

    struct ResultsLoadResult
    {
        // The recording, or nullptr with Error set.
        std::shared_ptr<SimRecording> Loaded;
        std::string Error;
    };

    // The description of a simulated model as JSON, and back. modelInfoFromJson returns false and sets `error` if a
    // member is missing or of the wrong type, a name is unknown, or an index points outside its list.
    Json modelInfoToJson(const SimModelInfo& info);
    bool modelInfoFromJson(const Json& json, SimModelInfo& info, std::string& error);

    // The file as bytes: a 48-byte header (magic, format version, sizes, CRC-32 of the description, of the frames
    // and of the header itself), the description as compact JSON text, then the frames as the 64 bits of each double,
    // all little-endian; then, for a recording with a contact log, the contact section with checksums of its own.
    // The version is 1, 2 with a contact section, 3 with block outputs (with or without the section), 4 with a block
    // of more than one value.
    // The same recording gives the same bytes. Returns false and sets `error` if the description or the table of
    // colliders cannot be written as JSON (a name that is not valid UTF-8).
    bool writeResults(const SimRecording& recording, std::vector<uint8_t>& data, std::string& error);
    // Errors: not a results file, a newer format version, a size that does not fit the data, a wrong checksum (the
    // file is damaged), a description that does not parse or does not describe frames of the stored size, or more
    // frames than MaxRecordingBytes hold, blocks that do not fit the version (a width only in version 4, a version 4
    // file with no width, a width that is not 2 ... MaxSignalWidth) or have more than MaxRecordedBlockValues values,
    // a contact section whose signature, sizes or checksums are wrong or whose
    // events name a collider that is not in its table. Every size is checked against the data before anything is
    // allocated. The loaded recording's contact log holds exactly the events of the file (its capacity is their
    // number).
    ResultsLoadResult readResults(std::span<const uint8_t> data);
    // True if the data starts with the magic of a results file.
    bool isResultsFile(std::span<const uint8_t> data);

    // Files. Failures are reported in the result (saveResults: false with `error` set); nothing is thrown.
    bool saveResults(const SimRecording& recording, const std::filesystem::path& path, std::string& error);
    ResultsLoadResult loadResults(const std::filesystem::path& path);

    // The identity of a recording: SHA-256 of the bytes writeResults gives (the description, every frame, the
    // contact section) as 64 lower-case hexadecimal digits - what sha256sum prints for the file saveResults writes.
    // Empty with `error` set if the recording cannot be written (writeResults).
    std::string resultsChecksum(const SimRecording& recording, std::string& error);
}
