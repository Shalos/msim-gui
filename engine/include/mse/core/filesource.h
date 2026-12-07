#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// Where the files of a scene come from: the model, its mesh and image assets, its environment panoramas, its
// scripts and what they require. Everything the engine reads for a scene at run time is read through a FileSource.
// There are two: a directory on disk (the editor: the directory of the model file) and a pack (mse/core/pack.h:
// the exported program). A name is a path with "/" relative to the source's root.
namespace mse
{
    enum class FileStatus : uint8_t
    {
        OK,
        // there is no such file
        MISSING,
        // the name leads to something that is no regular file (a directory)
        NOT_A_FILE,
        // a confined directory: the name leads out of the root (through "..", an absolute path or a link)
        OUTSIDE,
        // the name cannot be resolved (Detail says why)
        UNREADABLE
    };

    struct FileStat
    {
        FileStatus Status = FileStatus::MISSING;
        uint64_t Size = 0;
        // OK: the name by which the source knows the file - normalized; for a confined directory the path relative
        // to the root with every link resolved.
        std::string Name;
        // UNREADABLE: the reason.
        std::string Detail;
    };

    // The name in the form sources compare: lexically normalized ("a/./b" and "a/b" are one file) with "/"
    // separators. Nothing for an empty name, one that normalizes to nothing (".") or one with a byte below 0x20.
    std::optional<std::string> normalizeFileName(std::string_view name);

    // Whether a file lies inside a directory (given with every link resolved, as std::filesystem::canonical gives
    // it), the file's links resolved as far as it exists. A path whose part that does not exist yet holds ".." is
    // never inside: the system would resolve the ".." against the directories that are made for it, which may be
    // links that lead out ("new/../link/x"). False if the path cannot be resolved.
    bool isPathInside(const std::filesystem::path& path, const std::filesystem::path& directory);

    // The kinds of sources: a directory on disk, a pack, and the recording of what is read through another source.
    enum class FileSourceKind : uint8_t
    {
        DIRECTORY,
        PACK,
        RECORDING
    };
    // Every kind, in the order of the enumeration.
    std::span<const FileSourceKind> getFileSourceKinds();
    // "directory", "pack", "recording"
    std::string_view getFileSourceKindName(FileSourceKind kind);

    class FileSource
    {
        public:
        virtual ~FileSource() = default;

        virtual FileSourceKind GetKind() const = 0;

        // Whether the file exists, without reading it.
        virtual FileStat Stat(std::string_view name) const = 0;
        // The whole file, if it exists and is at most `maxBytes` long. Nothing otherwise, with `error` set to one
        // line that names the file. Nothing is logged.
        virtual std::optional<std::vector<uint8_t>> Read(std::string_view name, uint64_t maxBytes, std::string& error) const = 0;
        // What the source is, for messages: "the directory '<path>'", "the pack '<path>'".
        virtual std::string Describe() const = 0;
        // True if the source is a pack (GetKind): a file that is missing was not packed.
        bool IsPack() const;
    };

    // A directory on disk.
    //   - not confined: a name is resolved as root / name; an absolute name is itself, ".." leads where it leads
    //     (the assets of a model may lie beside its directory);
    //   - confined: nothing outside the root is ever read: a name is resolved with every link on its way, and what
    //     then lies outside the root - through "..", an absolute path or a link - is OUTSIDE (the scripts of a model).
    //     The root itself is resolved once, when the source is made; a root that is no directory gives a source
    //     without files (IsValid is false).
    class DirectoryFileSource : public FileSource
    {
        public:
        // `fence`: if not empty, a directory (links resolved) outside which no file is read whatever the name -
        // also for a source that is not confined to its root (the editor's --sandbox-dir).
        DirectoryFileSource(const std::filesystem::path& root, bool confined, const std::filesystem::path& fence = {});

        FileSourceKind GetKind() const override;
        FileStat Stat(std::string_view name) const override;
        std::optional<std::vector<uint8_t>> Read(std::string_view name, uint64_t maxBytes, std::string& error) const override;
        std::string Describe() const override;

        const std::filesystem::path& GetRoot() const;
        bool IsConfined() const;
        bool IsValid() const;

        private:
        // The file a name stands for; false with `stat` filled if there is none.
        bool Resolve(std::string_view name, std::filesystem::path& file, FileStat& stat) const;

        std::filesystem::path mRoot;
        std::filesystem::path mFence;
        bool mConfined = false;
        bool mValid = true;
    };

    // Passes everything on to another source and keeps what was read through it: the closure of what a scene
    // needs, for the export. A name is kept in normalized form with the bytes that were read; a read that failed
    // keeps nothing.
    class RecordingFileSource : public FileSource
    {
        public:
        // Most files and most bytes kept; a read beyond either still succeeds, is not kept and sets IsOverflowed.
        RecordingFileSource(std::shared_ptr<const FileSource> inner, uint32_t maxFiles, uint64_t maxBytes);

        FileSourceKind GetKind() const override;
        FileStat Stat(std::string_view name) const override;
        std::optional<std::vector<uint8_t>> Read(std::string_view name, uint64_t maxBytes, std::string& error) const override;
        std::string Describe() const override;

        // What was read, by name (sorted).
        const std::map<std::string, std::vector<uint8_t>>& GetFiles() const;
        uint64_t GetBytes() const;
        bool IsOverflowed() const;

        private:
        std::shared_ptr<const FileSource> mInner;
        uint32_t mMaxFiles;
        uint64_t mMaxBytes;
        // Reading is const for every source; what a read leaves here is the purpose of this one.
        mutable std::map<std::string, std::vector<uint8_t>> mFiles;
        mutable uint64_t mBytes = 0;
        mutable bool mOverflowed = false;
    };
}
