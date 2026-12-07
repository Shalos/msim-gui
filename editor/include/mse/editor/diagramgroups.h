#pragma once

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "mse/core/json.h"

// The diagram's groups (docs/architecture.md, "Groups"): named sets of nodes of the
// diagram - entity nodes and parameter nodes - that can be collapsed into one node. A group is a record of the
// document's editor data, the member "groups" (docs/model-format.md, "Editor data"): no entity, no component, nothing
// the simulation or the pack sees. The commands node.group ... node.group_remove change it (editor/src/groupcommands.cpp);
// the node graph reads it (nodegraph.h).
namespace mse::editor
{
    // The member of the document's editor data that holds the groups, and the prefix of a group's node in items and
    // commands ("group:controller").
    inline constexpr const char* GroupsMember = "groups";
    inline constexpr const char* GroupNodePrefix = "group:";
    // Most groups of a document (docs/architecture.md, "Groups"), most members and parameters of one group together (the
    // graph's MaxGraphNodes), the longest name in bytes, and the most warnings a reading of the groups gives (a count
    // of its own beside the plots').
    inline constexpr uint32_t MaxDiagramGroups = 256;
    inline constexpr uint32_t MaxGroupMembers = 4096;
    inline constexpr uint32_t MaxGroupNameBytes = 256;
    inline constexpr uint32_t MaxGroupWarnings = 32;

    // One record of editor.groups as read: its name, the members (entity identifiers as the file writes them) and the
    // parameters it names, whether it is collapsed, and its place while it was placed by hand. Record: its index in
    // the file's array (a record left out is not counted: the next one keeps its own index).
    struct DiagramGroup
    {
        std::string Name;
        std::vector<std::string> Members;
        std::vector<std::string> Parameters;
        bool Collapsed = false;
        bool Placed = false;
        double X = 0.0;
        double Y = 0.0;
        uint32_t Record = 0;
    };

    // Reads the groups of the document's editor data (its member "groups"; none when it is absent). Editor data never
    // refuses a file: a "groups" that is no array, a record that is no object, has no usable name (1 to 256 bytes of
    // UTF-8 without control characters) or the name of an earlier record, or "members" or "parameters" that are no
    // arrays, is left out; a member that is no identifier text or a parameter that is no text is left out of its
    // record; "collapsed" that is no boolean is false; a "place" that is no pair of finite numbers within 1e9 is left out
    // (the group is placed automatically); records past MaxDiagramGroups and members past MaxGroupMembers are left
    // out. Each with a warning that names it ("editor.groups[2].members[5] ..."), at most MaxGroupWarnings, into
    // `warnings` when it is given. Members that name no entity, or a node another group holds, are kept here: the
    // graph does not use them (they stay in the file until a command changes the group).
    std::vector<DiagramGroup> readDiagramGroups(const Json& editorData, std::vector<std::string>* warnings);
    // A record as the commands write it: name, members, parameters, collapsed, and place only while placed.
    Json diagramGroupToJson(const DiagramGroup& group);
    // Whether a name can be a group's: 1 to 256 bytes of UTF-8 without control characters. `reason` says why not.
    bool checkGroupName(std::string_view name, std::string& reason);
}
