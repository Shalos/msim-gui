#pragma once

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include <imgui.h>

#include "uicontext.h"

// Cross-platform modal file dialog (Windows and Linux) for opening and saving models, compiled models and results,
// with folder navigation (back, up, clickable breadcrumbs, direct path editing, places/drives sidebar, sortable
// file table, extension filter, new folder creation) and a dedicated Examples tab for bundled models.
namespace mse::editor
{
    enum class FileDialogPurpose : uint8_t
    {
        NONE,
        OPEN,
        SAVE_AS,
        COMPILE,
        SAVE_RESULTS,
        LOAD_RESULTS,
        EXPORT_PATH
    };

    enum class FileDialogAction : uint8_t
    {
        NONE,
        ACCEPTED,
        CANCELLED
    };

    struct FileDialogResult
    {
        FileDialogAction Action = FileDialogAction::NONE;
        FileDialogPurpose Purpose = FileDialogPurpose::NONE;
        std::string Path;
    };

    // Locates the bundled examples directory (assets/examples) relative to the working directory or the executable.
    // Returns an empty path if no directory containing .msim examples is found.
    std::filesystem::path findExamplesDirectory();

    class FileDialog
    {
        public:
        // Opens the dialog for `purpose`. When `examplesTab` is true and `purpose` is OPEN, starts on the Examples tab.
        void Open(FileDialogPurpose purpose, const std::filesystem::path& documentPath, const std::vector<std::string>& recentFiles, bool examplesTab = false);

        // Draws the modal popup while open. Returns ACCEPTED with the chosen path or CANCELLED when closed.
        FileDialogResult Draw(UiContext& context, const ImVec2& center);

        bool IsOpen() const;

        private:
        struct Entry
        {
            std::string Name;
            std::string Extension;
            std::string TypeLabel;
            std::filesystem::path FullPath;
            uint64_t SizeBytes = 0;
            bool IsDirectory = false;
        };

        struct ExampleEntry
        {
            std::string RelativePath;
            std::string CategoryId;
            std::string CategoryTitle;
            std::string Title;
            std::string Summary;
            std::vector<std::string> Tags;
            std::string FileName;
            std::string Dimension;
            std::string Analysis;
            std::filesystem::path FullPath;
        };

        struct ExampleCategory
        {
            std::string Id;
            std::string Title;
            std::string Description;
            uint32_t Count = 0;
        };

        struct PlaceEntry
        {
            std::string ItemId;
            std::string Label;
            std::filesystem::path Path;
            bool IsExamples = false;
            bool IsDrive = false;
        };

        enum class SortColumn : uint8_t
        {
            NAME,
            TYPE,
            SIZE
        };

        void RefreshPlaces(const std::filesystem::path& documentPath, const std::vector<std::string>& recentFiles);
        void RefreshExamples();
        void RefreshEntries();
        void SortEntries();
        void NavigateTo(const std::filesystem::path& directory, bool recordHistory = true);
        void NavigateUp();
        void NavigateBack();
        bool MatchesFilter(const Entry& entry) const;
        bool IsExampleVisible(int32_t index) const;
        void EnsureSelectedExampleVisible();
        bool TryAccept(std::string& acceptedPath);
        void DrawBrowseTab(UiContext& context, bool& accepted, bool& doubleClicked);
        void DrawExamplesTab(UiContext& context, bool& accepted);
        void DrawExampleCategoriesSidebar(UiContext& context, float width, float height);
        void DrawExampleDetailsPanel(UiContext& context, float height);
        void DrawNavBar(UiContext& context);
        void DrawPlacesSidebar(UiContext& context, float width, float height);
        void DrawFileTable(UiContext& context, float height, bool& doubleClicked);

        FileDialogPurpose mPurpose = FileDialogPurpose::NONE;
        bool mRequestOpen = false;
        bool mOpen = false;
        bool mExamplesTab = false;
        bool mSwitchToExamples = false;
        bool mSwitchToBrowse = false;

        std::filesystem::path mCwd;
        std::filesystem::path mDirectory;
        std::filesystem::path mExamplesDir;
        std::vector<std::filesystem::path> mBackHistory;

        std::string mFileName;
        std::string mFilterText;
        bool mShowAllFiles = false;

        bool mEditingDir = false;
        std::string mDirEditText;

        bool mCreatingFolder = false;
        std::string mNewFolderName;
        std::string mErrorText;

        std::vector<PlaceEntry> mPlaces;
        std::vector<Entry> mEntries;
        bool mEntriesTruncated = false;
        std::vector<ExampleEntry> mExamples;
        std::vector<ExampleCategory> mExampleCategories;
        std::string mSelectedCategory = "all";
        std::string mExampleFilter;
        int32_t mSelectedExample = -1;

        SortColumn mSortColumn = SortColumn::NAME;
        bool mSortAscending = true;
    };
}
