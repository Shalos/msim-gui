#include "docgen.h"

#include <cmath>

#include "mse/editor/rpcserver.h"
#include "mse/scene/reflection.h"

namespace mse::editor
{
    namespace
    {
        std::string compact(const Json& json)
        {
            std::string text;
            formatJson(json, JsonStyle::COMPACT, text);
            return text;
        }

        // Text inside a table cell: a '|' would end the cell.
        std::string cell(std::string_view text)
        {
            std::string result;
            for(char c : text)
            {
                if(c == '|')
                {
                    result += "\\|";
                }
                else if(c == '\n')
                {
                    result += ' ';
                }
                else
                {
                    result += c;
                }
            }
            return result;
        }

        std::string describeType(const Json& schema)
        {
            std::string text;
            if(const Json* type = jsonFind(schema, "type"))
            {
                std::string name;
                if(jsonToString(*type, name))
                {
                    text = name;
                }
                else if(type->is_array())
                {
                    for(const Json& alternative : *type)
                    {
                        if(jsonToString(alternative, name))
                        {
                            text += (text.empty() ? "" : " or ") + name;
                        }
                    }
                }
            }
            else
            {
                text = "any";
            }
            std::string format;
            const Json* formatMember = jsonFind(schema, "format");
            if(formatMember != nullptr && jsonToString(*formatMember, format) && format == "entity")
            {
                text = text == "string" ? "entity" : "entity or null";
            }
            if(format == "path" || format == "project-path")
            {
                text = "file";
            }
            if(const Json* values = jsonFind(schema, "enum"))
            {
                std::string names;
                for(const Json& value : *values)
                {
                    std::string name;
                    if(jsonToString(value, name))
                    {
                        names += (names.empty() ? "" : ", ") + ("`" + name + "`");
                    }
                }
                text = "one of " + names;
            }
            if(const Json* items = jsonFind(schema, "items"))
            {
                text = "array of " + describeType(*items);
            }
            return text;
        }

        std::string description(const Json& schema)
        {
            std::string text;
            if(const Json* member = jsonFind(schema, "description"))
            {
                jsonToString(*member, text);
            }
            return text;
        }

        bool isRequired(const Json& schema, const std::string& name)
        {
            if(const Json* required = jsonFind(schema, "required"))
            {
                for(const Json& key : *required)
                {
                    std::string text;
                    if(jsonToString(key, text) && text == name)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // The members of an object schema as a table; nested object schemas (the items of an array) follow as
        // "name[]." rows.
        void writeMembers(const Json& schema, const std::string& prefix, bool withRequired, std::string& out)
        {
            const Json* properties = jsonFind(schema, "properties");
            if(properties == nullptr)
            {
                return;
            }
            for(auto member = properties->begin(); member != properties->end(); ++member)
            {
                out += "| `" + prefix + member.key() + "` | " + cell(describeType(member.value())) + " | ";
                if(withRequired)
                {
                    out += std::string(isRequired(schema, member.key()) ? "yes" : "no") + " | ";
                }
                out += cell(description(member.value())) + " |\n";
                if(const Json* items = jsonFind(member.value(), "items"))
                {
                    writeMembers(*items, prefix + member.key() + "[].", withRequired, out);
                }
            }
        }

        bool hasMembers(const Json& schema)
        {
            const Json* properties = jsonFind(schema, "properties");
            return properties != nullptr && !properties->empty();
        }

        std::string modeText(ModeMask modes)
        {
            if(modes == ModeAll)
            {
                return "all";
            }
            if(modes == ModeDynamic)
            {
                return "dynamic";
            }
            if(modes == ModeKinematic)
            {
                return "kinematic";
            }
            if(modes == ModePlanar)
            {
                return "planar";
            }
            if(modes == ModeSpatial)
            {
                return "spatial";
            }
            std::string text;
            const std::pair<ModeMask, const char*> all[] = {{ModePlanarKinematic, "planar kinematic"}, {ModePlanarDynamic, "planar dynamic"}, {ModeSpatialKinematic, "spatial kinematic"}, {ModeSpatialDynamic, "spatial dynamic"}};
            for(const auto& [mode, name] : all)
            {
                if((modes & mode) != 0)
                {
                    text += (text.empty() ? "" : ", ") + std::string(name);
                }
            }
            return text;
        }

        std::string rangeText(const FieldInfo& field)
        {
            const bool numeric = field.Type == FieldType::DOUBLE || field.Type == FieldType::INT || field.Type == FieldType::VEC3 || field.Type == FieldType::VEC4;
            std::string text;
            if(numeric && std::isfinite(field.Min) && field.Type != FieldType::INT)
            {
                text += std::string(field.ExclusiveMin ? "> " : ">= ") + formatDouble(field.Min);
            }
            else if(numeric && field.Type == FieldType::INT && field.Min > -2147483648.0)
            {
                text += ">= " + std::to_string(static_cast<int64_t>(field.Min));
            }
            if(numeric && std::isfinite(field.Max) && field.Type != FieldType::INT)
            {
                text += (text.empty() ? "" : ", ") + std::string(field.ExclusiveMax ? "< " : "<= ") + formatDouble(field.Max);
            }
            else if(numeric && field.Type == FieldType::INT && field.Max < 2147483647.0)
            {
                text += (text.empty() ? "" : ", ") + ("<= " + std::to_string(static_cast<int64_t>(field.Max)));
            }
            if(field.MaxLength > 0)
            {
                text += "at most " + std::to_string(field.MaxLength) + (field.Type == FieldType::ENTITIES ? " entities" : " bytes");
            }
            if(!field.EnumValues.empty())
            {
                for(const EnumValueInfo& value : field.EnumValues)
                {
                    text += (text.empty() ? "" : ", ") + ("`" + std::string(value.Name) + "`");
                    if(value.Modes != ModeAll)
                    {
                        text += " (" + modeText(value.Modes) + ")";
                    }
                }
            }
            return text;
        }

        // When a field is used: model kinds, the controlling field, the planar components.
        std::string usedText(const ComponentInfo& component, const FieldInfo& field)
        {
            std::string text = modeText(field.Modes);
            if(field.EnableField != nullptr)
            {
                const FieldInfo* controller = findField(component, field.EnableField);
                std::string values;
                for(uint32_t bit = 0; bit < 64 && controller != nullptr; ++bit)
                {
                    if((field.EnableMask & (1ull << bit)) == 0)
                    {
                        continue;
                    }
                    if(controller->Type == FieldType::BOOL)
                    {
                        values += (values.empty() ? "" : ", ") + std::string(bit == 1 ? "true" : "false");
                    }
                    else if(bit < controller->EnumValues.size())
                    {
                        values += (values.empty() ? "" : ", ") + std::string(controller->EnumValues[bit].Name);
                    }
                }
                text += "; `" + std::string(field.EnableField) + "` is " + values;
                if(field.HasPlanarRule)
                {
                    std::string planar;
                    for(uint32_t bit = 0; bit < 64 && controller != nullptr && bit < controller->EnumValues.size(); ++bit)
                    {
                        if((field.PlanarEnableMask & (1ull << bit)) != 0)
                        {
                            planar += (planar.empty() ? "" : ", ") + std::string(controller->EnumValues[bit].Name);
                        }
                    }
                    text += " (planar: " + (planar.empty() ? std::string("never") : planar) + ")";
                }
            }
            if(field.Type == FieldType::VEC3 && field.Planar != PlanarUse::ALL)
            {
                text += std::string("; planar: ") + (field.Planar == PlanarUse::XY ? "x, y" : "z");
            }
            if(field.UnlessSet != nullptr)
            {
                text += "; not while `" + std::string(field.UnlessSet) + "` is set";
            }
            return text;
        }
    }

    std::string generateCommandDocs(const CommandRegistry& registry)
    {
        std::string out;
        out += "# Commands\n\n";
        out += "Generated by `msim-editor --print-docs commands` from the command registry; do not edit. `tools/check_docs.sh --update`\n";
        out += "rewrites this file, and a test fails when it is out of date.\n\n";
        out += "Every change to the scene and to the editor's state is one of these commands. The user interface, scripts and the\n";
        out += "agent protocol all execute them through the same registry. The protocol is JSON-RPC 2.0, one request per line,\n";
        out += "`\"method\"` the command name, `\"params\"` its parameter object: on standard input and output\n";
        out += "(`msim-editor --stdio`), on a Unix domain socket (`--listen`; `msimctl` is its client), and as the tool `call` of\n";
        out += "the Model Context Protocol (`--mcp`). `docs/agent-guide.md` describes the transports; `agent.describe_commands`\n";
        out += "returns this document's index, and one command in full, at run time.\n\n";
        out += "- A parameter of type *entity* is a string: the entity's identifier, or its name if exactly one entity has that\n";
        out += "  name.\n";
        out += "- A parameter of type *file* is a string: the name of a file, relative to the program's working directory unless\n";
        out += "  its description says otherwise. A program started with `--sandbox-dir DIR` refuses every file outside `DIR`\n";
        out += "  (`outside_sandbox`), before the command runs.\n";
        out += "- Effects: *read-only* changes nothing; *undoable* changes the document and is one step of `edit.undo`;\n";
        out += "  *replaces-document* loads another document and empties the history; *session* changes the session outside the\n";
        out += "  document (history position, the document's file, quitting) or writes a file.\n";
        out += "- A command that fails changes nothing.\n";
        out += "- The examples work on the scene that `tests/scenes/slider_crank.jsonl` builds. Those of `sim.*` refer to a run that was started (`sim.start`) and has taken some steps, those of `results.*` and `analysis.*` to the results of the whole run "
               "(`sim.run`), saved as `slider_crank.msimres`. Those of `physics.*` refer to the same scene with colliders - a floor (a plane on an entity of its own, 0.025 below the mechanism), a sphere on the crank, a capsule along the rod and a box on the slider that "
               "reaches into the floor - and a run that has taken some steps.\n\n";
        out += "## Errors\n\n";
        out += "A request that cannot be executed is answered with a JSON-RPC error: `{\"code\": <number>, \"message\": <one sentence>,\n";
        out += "\"data\": {...}}`. The message is for a person and may change; `data` is for a program and does not:\n\n";
        out += "- `data.code`: one of the codes below, always there.\n";
        out += "- `data.command`: the command (the request's `\"method\"`, at most 64 bytes of it), whenever the request named one.\n";
        out += "- `data.path`: the parameter at fault as a path into `\"params\"`: `mass`, `components.Body.mass`, `nodes[2].x`. Always\n";
        out += "  there with `invalid_params` (empty when the parameters as a whole are at fault); with other codes where one\n";
        out += "  parameter caused the failure (the file that could not be written).\n";
        out += "- `data.expected`: with a path, what the command takes there, in words (`integer`, `one of: planar, spatial`, the\n";
        out += "  range).\n";
        out += "- `data.given`: with a path, the value that was sent - as it is if it is a number, a boolean, null or small, cut to\n";
        out += "  " + std::to_string(MaxGivenBytes) + " bytes if it is a longer string, a sentence with the size for a larger array or object. Absent when the\n";
        out += "  parameter is missing.\n\n";
        out += "| `data.code` | JSON-RPC code | Meaning |\n|---|---|---|\n";
        for(const ErrorCodeInfo& info : getErrorCodeTable())
        {
            out += "| `" + std::string(info.Code) + "` | " + std::to_string(info.RpcCode) + " | " + cell(info.Meaning) + " |\n";
        }
        out += "\n## Index\n\n";
        out += "| Command | Effect | |\n|---|---|---|\n";
        for(const Command& command : registry.GetCommands())
        {
            const uint64_t sentence = command.Doc.find(". ");
            //the anchor of a heading: its text without the punctuation
            std::string anchor;
            for(char c : command.Name)
            {
                if(c != '.')
                {
                    anchor += c;
                }
            }
            out += "| [`" + command.Name + "`](#" + anchor + ") | " + std::string(getCommandEffectName(command.Effect)) + " | " + cell(sentence == std::string::npos ? command.Doc : command.Doc.substr(0, sentence + 1)) + " |\n";
        }
        for(const Command& command : registry.GetCommands())
        {
            out += "\n## " + command.Name + "\n\n";
            out += command.Doc + "\n\n";
            out += "Effect: " + std::string(getCommandEffectName(command.Effect)) + ".\n\n";
            if(hasMembers(command.Params))
            {
                out += "| Parameter | Type | Required | |\n|---|---|---|---|\n";
                writeMembers(command.Params, "", true, out);
            }
            else
            {
                out += "No parameters.\n";
            }
            out += "\n";
            if(hasMembers(command.Result))
            {
                out += "| Result | Type | |\n|---|---|---|\n";
                writeMembers(command.Result, "", false, out);
            }
            else
            {
                out += "The result is an empty object.\n";
            }
            Json request = Json::object();
            request["jsonrpc"] = "2.0";
            request["id"] = 1;
            request["method"] = command.Name;
            request["params"] = command.Example;
            out += "\nExample:\n\n```json\n" + compact(request) + "\n```\n";
        }
        return out;
    }

    std::string generateComponentDocs()
    {
        std::string out;
        out += "# Components\n\n";
        out += "Generated by `msim-editor --print-docs components` from the reflection table; do not edit. `tools/check_docs.sh --update`\n";
        out += "rewrites this file, and a test fails when it is out of date.\n\n";
        out += "The components of the scene and their fields, as model files (`docs/model-format.md`) and commands\n";
        out += "(`docs/commands.md`) name them.\n\n";
        out += "- Label (group): what the user interface calls the field, and the group of the Properties panel it stands\n";
        out += "  under (none: the component's first group); \"Shown as\" is what it calls the component. Labels are not keys:\n";
        out += "  files, commands and scripts use the field's and the component's names.\n";
        out += "- Types and their JSON form: `bool` true or false; `int` an integer; `double` a number; `vec3` `[x, y, z]`; `vec4`\n";
        out += "  `[x, y, z, w]`; `quat` `[w, x, y, z]`; `string`, `asset`, `expression` a string; `enum` one of the listed names;\n";
        out += "  `uuid`, `entity` an identifier `\"xxxxxxxx-xxxx-xxxx-xxxx-xxxxxxxxxxxx\"` or null; `properties` an object of\n";
        out += "  booleans, numbers and strings.\n";
        out += "- Unit: what a number measures, in the model's own consistent units (the settings name them); angles are radians.\n";
        out += "- Used: the model kinds (planar or spatial, kinematic or dynamic) in which the field means something, the value\n";
        out += "  another field must have for it, and for vectors the components a planar model uses. Outside that the field keeps\n";
        out += "  its value and is ignored.\n";
        out += "- A point field (\"fixes\" in the last column) names an attachment point and sets the body field it fixes: setting\n";
        out += "  it by a command also sets that body field to the point's body, in the same step of undo, and setting the body\n";
        out += "  field to another body clears it. A field \"left out of model files while it holds its default\" is written\n";
        out += "  only when it is set, so a model that does not use it is the file it was before the field existed.\n";
        out += "- Binding: whether the field can be bound to a parameter of the settings (the Bindings component; a vector as a\n";
        out += "  whole or by component): `run` - the run's model gets the parameter's value at its start and again whenever\n";
        out += "  `sim.set_parameter` changes it during the run; `start` - only at the start (a change during the run does not\n";
        out += "  reach the model). Empty: the field cannot be bound.\n";
        for(const ComponentInfo& component : getComponentTable())
        {
            out += "\n## " + std::string(component.Name) + "\n\n";
            out += "Shown as: " + std::string(component.Label) + ".";
            if(!component.Groups.empty())
            {
                out += " Groups:";
                for(uint64_t g = 0; g < component.Groups.size(); ++g)
                {
                    out += std::string(g == 0 ? " " : ", ") + component.Groups[g];
                }
                out += ".";
            }
            out += "\n\n" + std::string(component.Doc);
            if(component.Required)
            {
                out += " Every entity has it.";
            }
            out += "\n\n| Field | Label (group) | Type | Unit | Default | Range or values | Used | Binding | |\n|---|---|---|---|---|---|---|---|---|\n";
            for(const FieldInfo& field : component.Fields)
            {
                std::string type(getFieldTypeName(field.Type));
                if((field.Type == FieldType::ENTITY || field.Type == FieldType::ENTITIES) && field.RequiredComponent != nullptr)
                {
                    type += " with " + std::string(field.RequiredComponent);
                }
                if(field.ReadOnly)
                {
                    type += ", read-only";
                }
                const std::string label = std::string(field.Label) + (field.Group != nullptr ? " (" + std::string(field.Group) + ")" : "");
                out += "| `" + std::string(field.Name) + "` | " + cell(label) + " | " + type + " | " + (field.Unit == UnitKind::NONE ? "" : std::string(getUnitKindName(field.Unit))) + " | `" + cell(compact(fieldValueToJson(field, field.Default))) + "` | " + cell(rangeText(field)) + " | "
                       + cell(usedText(component, field)) + " | " + (field.Binding == FieldBinding::NONE ? std::string() : std::string(getFieldBindingName(field.Binding))) + " | " + cell(field.Doc) + (field.Required ? " Must be set." : "") + (field.BodyField != nullptr ? cell(" Fixes `" + std::string(field.BodyField) + "`.") : "")
                       + (field.OmittedAtDefault ? " Left out of model files while it holds its default." : "") + " |\n";
            }
        }
        return out;
    }
}
