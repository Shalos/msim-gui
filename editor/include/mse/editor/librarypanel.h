#pragma once

#include <cstdint>
#include <span>
#include <string_view>
#include <type_traits>

#include "mse/core/json.h"

// Catalog and drag-and-drop payload shared between the Library panel and the Diagram canvas.
// Standalone public header (no Dear ImGui or private editor headers).
namespace mse::editor
{
    // Dear ImGui drag-and-drop payload type identifier for Library -> Diagram insertion.
    inline constexpr const char* LibraryDragType = "mse-library";

    enum class LibraryItemKind : uint8_t
    {
        BLOCK,
        BODY,
        JOINT,
        SPRING_DAMPER,
        FORCE,
        DRIVER,
        SENSOR,
        SCENE_SCRIPT
    };

    // Trivially copyable payload carried through Dear ImGui's drag-and-drop buffer.
    struct LibraryDragPayload
    {
        LibraryItemKind Kind = LibraryItemKind::BLOCK;
        uint8_t SubKind = 0;
        char Key[32] = {};
        char Label[48] = {};
    };
    static_assert(std::is_trivially_copyable_v<LibraryDragPayload>);

    struct LibraryCatalogItem
    {
        const char* Id = "";
        const char* Category = "";
        const char* Label = "";
        const char* Description = "";
        const char* Ports = "";
        LibraryItemKind Kind = LibraryItemKind::BLOCK;
        uint8_t SubKind = 0;
        const char* TypeName = "";
    };

    // All catalog entries in display order across categories.
    std::span<const LibraryCatalogItem> getLibraryCatalog();

    // Looks up one catalog entry by its stable Id (e.g. "pid", "script", "joint_revolute"); nullptr if absent.
    const LibraryCatalogItem* findLibraryItem(std::string_view id);

    // Builds the atomic `entity.create` parameter object for inserting `item` (with optional NodeLayout placement
    // at canvas coordinates (x, y) and selection enabled).
    Json buildLibraryCreateParams(const LibraryCatalogItem& item, double x, double y, bool placeNode = true);
}
