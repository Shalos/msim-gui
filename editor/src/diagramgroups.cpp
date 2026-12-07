#include "diagramgroups.h"

#include <algorithm>
#include <cmath>
#include <optional>

#include "mse/core/uuid.h"
#include "mse/editor/uistate.h"

namespace mse::editor
{
    namespace
    {
        void warnGroups(std::vector<std::string>* warnings, std::string text)
        {
            if(warnings != nullptr && warnings->size() < MaxGroupWarnings)
            {
                warnings->push_back(std::move(text));
            }
        }

        // A list of texts ("members", "parameters"): absent is empty; an element that is no text (or, for members,
        // no identifier) is left out with a warning; a member is held in the identifier's canonical text (as
        // Uuid::ToString writes it), so that the commands compare members as texts; past MaxGroupMembers the rest goes
        // with one warning for the record (full: given already). False if the member is there and no array.
        bool readTextList(const Json& record, const char* key, bool identifiers, const std::string& where, uint32_t& total, bool& full, std::vector<std::string>& list, std::vector<std::string>* warnings)
        {
            const Json* member = jsonFind(record, key);
            if(member == nullptr)
            {
                return true;
            }
            if(!member->is_array())
            {
                return false;
            }
            const uint64_t remaining = total < MaxGroupMembers ? MaxGroupMembers - total : 0;
            list.reserve(list.size() + std::min<uint64_t>(member->size(), remaining));
            for(uint64_t i = 0; i < member->size(); ++i)
            {
                if(total >= MaxGroupMembers)
                {
                    if(!full)
                    {
                        warnGroups(warnings, where + ": more than " + std::to_string(MaxGroupMembers) + " members and parameters; the rest was skipped");
                    }
                    full = true;
                    break;
                }
                std::string text;
                const bool isText = jsonToString((*member)[i], text);
                const std::optional<Uuid> id = identifiers && isText ? Uuid::Parse(text) : std::nullopt;
                if(!isText || (identifiers && !id.has_value()))
                {
                    warnGroups(warnings, where + "." + key + "[" + std::to_string(i) + "] is not " + (identifiers ? "an entity's identifier" : "a parameter's name") + " and was skipped");
                    continue;
                }
                list.push_back(id.has_value() ? id->ToString() : std::move(text));
                ++total;
            }
            return true;
        }
    }

    bool checkGroupName(std::string_view name, std::string& reason)
    {
        if(name.empty() || name.size() > MaxGroupNameBytes)
        {
            reason = "a group's name has 1 to " + std::to_string(MaxGroupNameBytes) + " bytes";
            return false;
        }
        if(!isValidUtf8(name))
        {
            reason = "a group's name is UTF-8 text";
            return false;
        }
        for(const char c : name)
        {
            const uint8_t byte = static_cast<uint8_t>(c);
            if(byte < 0x20 || byte == 0x7F)
            {
                reason = "a group's name has no control characters";
                return false;
            }
        }
        return true;
    }

    std::vector<DiagramGroup> readDiagramGroups(const Json& editorData, std::vector<std::string>* warnings)
    {
        std::vector<DiagramGroup> groups;
        const Json* list = editorData.is_object() ? jsonFind(editorData, GroupsMember) : nullptr;
        if(list == nullptr)
        {
            return groups;
        }
        if(!list->is_array())
        {
            warnGroups(warnings, "editor.groups is not an array and was skipped");
            return groups;
        }
        for(uint64_t i = 0; i < list->size(); ++i)
        {
            const std::string where = "editor.groups[" + std::to_string(i) + "]";
            if(groups.size() >= MaxDiagramGroups)
            {
                warnGroups(warnings, "editor.groups: more than " + std::to_string(MaxDiagramGroups) + " groups; the rest was skipped");
                break;
            }
            const Json& record = (*list)[i];
            if(!record.is_object())
            {
                warnGroups(warnings, where + " is not a group (an object) and was skipped");
                continue;
            }
            DiagramGroup group;
            group.Record = static_cast<uint32_t>(i);
            std::string reason;
            const Json* name = jsonFind(record, "name");
            if(name == nullptr || !jsonToString(*name, group.Name) || !checkGroupName(group.Name, reason))
            {
                warnGroups(warnings, where + ": \"name\" must be a text of 1 to " + std::to_string(MaxGroupNameBytes) + " bytes without control characters; the group was skipped");
                continue;
            }
            const bool taken = std::any_of(groups.begin(), groups.end(), [&group](const DiagramGroup& earlier)
                                           {
                                               return earlier.Name == group.Name;
                                           });
            if(taken)
            {
                warnGroups(warnings, where + ": the name '" + group.Name.substr(0, 64) + "' is an earlier group's; the group was skipped");
                continue;
            }
            uint32_t total = 0;
            bool full = false;
            if(!readTextList(record, "members", true, where, total, full, group.Members, warnings) || !readTextList(record, "parameters", false, where, total, full, group.Parameters, warnings))
            {
                warnGroups(warnings, where + ": \"members\" and \"parameters\" must be arrays of texts; the group was skipped");
                continue;
            }
            if(const Json* collapsed = jsonFind(record, "collapsed"); collapsed != nullptr && !jsonToBool(*collapsed, group.Collapsed))
            {
                group.Collapsed = false;
                warnGroups(warnings, where + ": \"collapsed\" is not a boolean; the group is expanded");
            }
            if(const Json* place = jsonFind(record, "place"))
            {
                double x = 0.0;
                double y = 0.0;
                if(place->is_array() && place->size() == 2 && jsonToDouble((*place)[0], x) && jsonToDouble((*place)[1], y) && std::isfinite(x) && std::isfinite(y) && std::fabs(x) <= MaxNodeCoordinate && std::fabs(y) <= MaxNodeCoordinate)
                {
                    group.Placed = true;
                    group.X = x;
                    group.Y = y;
                }
                else
                {
                    warnGroups(warnings, where + ": \"place\" is not [x, y] of numbers within 1e9; the group is placed automatically");
                }
            }
            groups.push_back(std::move(group));
        }
        return groups;
    }

    Json diagramGroupToJson(const DiagramGroup& group)
    {
        Json json = Json::object();
        json["name"] = group.Name;
        json["members"] = group.Members;
        json["parameters"] = group.Parameters;
        json["collapsed"] = group.Collapsed;
        if(group.Placed)
        {
            json["place"] = Json::array({group.X, group.Y});
        }
        return json;
    }
}
