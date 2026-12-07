#include "resultsfile.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstring>
#include <limits>

#include "mse/core/checksum.h"
#include "mse/core/fileio.h"
#include "mse/scene/reflection.h"
#include "mse/scene/scenefile.h"

// The results file ".msimres". All integers are little-endian.
//
//   offset  size  content
//        0     8  magic: 'M' 'S' 'I' 'M' 'R' 0x0d 0x0a 0x1a
//        8     4  format version (ResultsFormatVersion)
//       12     4  size of the description in bytes
//       16     8  number of frames
//       24     4  doubles per frame
//       28     4  simulation steps between two frames
//       32     4  frames whose results could not be evaluated
//       36     4  CRC-32 of the description
//       40     4  CRC-32 of the frames
//       44     4  CRC-32 of the bytes 0 to 43
//       48        the description: the simulated model as compact JSON text (modelInfoToJson)
//        .        the frames: frames * doubles per frame values, each the 64 bits of the double
// Format version 2 - written for a recording whose contact log has colliders or events - goes on with the contact
// section (docs/results-format.md has the layout of an event); version 3 - a recording with block outputs: the
// description has "blocks" and the frames end with their values - has the section after the frames when the run
// had colliders, and nothing after them otherwise; version 4 is version 3 for a recording with a block of more than
// one value (its entry in "blocks" has "width", and the frames hold that many values for it):
//        0     8  magic: 'M' 'S' 'I' 'M' 'C' 0x0d 0x0a 0x1a
//        8     4  size of the collider table in bytes
//       12     4  number of contact events
//       16     4  bytes per event (120)
//       20     4  CRC-32 of the collider table
//       24     4  CRC-32 of the events
//       28     4  CRC-32 of the section's bytes 0 to 27
//       32        the collider table: compact JSON text, [{"id": ..., "name": ...}, ...] by collider index
//        .        the events
namespace mse
{
    namespace
    {
        constexpr std::array<uint8_t, 8> Magic = {'M', 'S', 'I', 'M', 'R', 0x0d, 0x0a, 0x1a};
        constexpr uint64_t HeaderSize = 48;
        constexpr std::array<uint8_t, 8> ContactMagic = {'M', 'S', 'I', 'M', 'C', 0x0d, 0x0a, 0x1a};
        constexpr uint64_t ContactHeaderSize = 32;
        // An event in the file: step, begin step (8 bytes each), collider A, collider B, phase, zero (4 each), then
        // 11 doubles: time, begin time, position, normal, depth, approach speed, deepest.
        constexpr uint64_t ContactEventBytes = 120;
        // Format version of a file without a contact section and blocks: what was written before there were contacts;
        // of a file with a contact section and no blocks.
        constexpr uint32_t PlainFormatVersion = 1;
        constexpr uint32_t ContactFormatVersion = 2;
        // Of a file with scalar block outputs, vector block outputs, and force element outputs.
        constexpr uint32_t BlockFormatVersion = 3;
        constexpr uint32_t VectorBlockFormatVersion = 4;
        constexpr uint32_t ForceFormatVersion = 5;

        void put32(uint8_t* out, uint32_t value)
        {
            for(uint32_t i = 0; i < 4; ++i)
            {
                out[i] = static_cast<uint8_t>(value >> (8 * i));
            }
        }

        void put64(uint8_t* out, uint64_t value)
        {
            for(uint32_t i = 0; i < 8; ++i)
            {
                out[i] = static_cast<uint8_t>(value >> (8 * i));
            }
        }

        uint32_t get32(const uint8_t* bytes)
        {
            uint32_t value = 0;
            for(uint32_t i = 0; i < 4; ++i)
            {
                value |= static_cast<uint32_t>(bytes[i]) << (8 * i);
            }
            return value;
        }

        uint64_t get64(const uint8_t* bytes)
        {
            uint64_t value = 0;
            for(uint32_t i = 0; i < 8; ++i)
            {
                value |= static_cast<uint64_t>(bytes[i]) << (8 * i);
            }
            return value;
        }

        // The names of an enumeration as the model file writes them: the reflection table's.
        std::span<const EnumValueInfo> enumNames(const ComponentInfo* component, const char* field)
        {
            const FieldInfo* info = component != nullptr ? findField(*component, field) : nullptr;
            return info != nullptr ? info->EnumValues : std::span<const EnumValueInfo>();
        }

        std::string enumName(std::span<const EnumValueInfo> names, uint32_t index)
        {
            return index < names.size() ? names[index].Name : "";
        }

        bool enumIndex(std::span<const EnumValueInfo> names, const std::string& name, uint32_t& index)
        {
            for(uint32_t i = 0; i < names.size(); ++i)
            {
                if(name == names[i].Name)
                {
                    index = i;
                    return true;
                }
            }
            return false;
        }

        constexpr const char* ConstraintKindNames[] = {"ground", "joint", "driver"};

        Json vectorJson(const Vec3& v)
        {
            Json json = Json::array();
            json.push_back(v.x);
            json.push_back(v.y);
            json.push_back(v.z);
            return json;
        }

        // Reads the members of the description, each with its type; the first failure is kept.
        class Reader
        {
            public:
            Reader(const Json& json, std::string where, std::string& error)
                : mJson(json),
                  mWhere(std::move(where)),
                  mError(error)
            {
                if(!json.is_object())
                {
                    Fail("", "is not an object");
                }
            }

            bool Ok() const
            {
                return mError.empty();
            }

            const Json* Member(const char* key)
            {
                const Json* member = jsonFind(mJson, key);
                if(member == nullptr && Ok())
                {
                    Fail(key, "is missing");
                }
                return member;
            }

            void Number(const char* key, double& out)
            {
                const Json* member = Member(key);
                if(member != nullptr && (!jsonToDouble(*member, out) || !std::isfinite(out)))
                {
                    Fail(key, "is not a finite number");
                }
            }

            void Index(const char* key, uint32_t& out, uint64_t limit)
            {
                const Json* member = Member(key);
                int64_t value = 0;
                if(member != nullptr)
                {
                    if(!jsonToInt(*member, value) || value < 0 || static_cast<uint64_t>(value) >= limit)
                    {
                        Fail(key, "is not a whole number in its range");
                    }
                    else
                    {
                        out = static_cast<uint32_t>(value);
                    }
                }
            }

            void Bool(const char* key, bool& out)
            {
                const Json* member = Member(key);
                if(member != nullptr && !jsonToBool(*member, out))
                {
                    Fail(key, "is not true or false");
                }
            }

            void String(const char* key, std::string& out)
            {
                const Json* member = Member(key);
                if(member != nullptr && !jsonToString(*member, out))
                {
                    Fail(key, "is not a string");
                }
            }

            void Id(const char* key, Uuid& out)
            {
                std::string text;
                String(key, text);
                if(Ok())
                {
                    const std::optional<Uuid> id = Uuid::Parse(text);
                    if(!id.has_value())
                    {
                        Fail(key, "is not an identifier");
                    }
                    else
                    {
                        out = *id;
                    }
                }
            }

            void Vector(const char* key, Vec3& out)
            {
                const Json* member = Member(key);
                if(member == nullptr)
                {
                    return;
                }
                bool ok = member->is_array() && member->size() == 3;
                for(uint32_t i = 0; ok && i < 3; ++i)
                {
                    double value = 0.0;
                    ok = jsonToDouble((*member)[i], value) && std::isfinite(value);
                    out[static_cast<int32_t>(i)] = value;
                }
                if(!ok)
                {
                    Fail(key, "is not a list of three finite numbers");
                }
            }

            void Enum(const char* key, std::span<const EnumValueInfo> names, uint32_t& out)
            {
                std::string name;
                String(key, name);
                if(Ok() && !enumIndex(names, name, out))
                {
                    Fail(key, "has the unknown value '" + name.substr(0, 32) + "'");
                }
            }

            // The array member, or nullptr after a failure.
            const Json* Array(const char* key)
            {
                const Json* member = Member(key);
                if(member != nullptr && !member->is_array())
                {
                    Fail(key, "is not a list");
                    return nullptr;
                }
                return member;
            }

            void Fail(const std::string& key, const std::string& what)
            {
                if(mError.empty())
                {
                    mError = "the description of the results is damaged: " + mWhere + (key.empty() ? "" : (mWhere.empty() ? "'" : " '") + key + "'") + " " + what;
                }
            }

            private:
            const Json& mJson;
            std::string mWhere;
            std::string& mError;
        };

        ResultsLoadResult fail(std::string error)
        {
            ResultsLoadResult result;
            result.Error = std::move(error);
            return result;
        }
    }

    Json modelInfoToJson(const SimModelInfo& info)
    {
        const std::span<const EnumValueInfo> dimensions = enumNames(&getSettingsInfo(), "dimension");
        const std::span<const EnumValueInfo> analyses = enumNames(&getSettingsInfo(), "analysis");
        const std::span<const EnumValueInfo> jointTypes = enumNames(findComponent("Joint"), "type");
        const std::span<const EnumValueInfo> coordinates = enumNames(findComponent("Driver"), "coordinate");
        const std::span<const EnumValueInfo> forceTypes = enumNames(findComponent("Force"), "type");

        Json json = Json::object();
        json["dimension"] = enumName(dimensions, static_cast<uint32_t>(info.Dimension));
        json["analysis"] = enumName(analyses, static_cast<uint32_t>(info.Analysis));
        json["step_size"] = info.StepSize;
        json["end_time"] = info.EndTime;
        json["stabilization"] = info.Stabilization;
        json["alpha"] = info.Alpha;
        json["beta"] = info.Beta;
        json["kinematic_tolerance"] = info.KinematicTolerance;
        json["gravity"] = vectorJson(info.Gravity);
        Json parameters = Json::array();
        for(const SimParameterInfo& parameter : info.Parameters)
        {
            Json entry = Json::object();
            entry["name"] = parameter.Name;
            entry["value"] = parameter.Value;
            parameters.push_back(std::move(entry));
        }
        json["parameters"] = std::move(parameters);

        Json bodies = Json::array();
        for(const SimBodyInfo& body : info.Bodies)
        {
            Json entry = Json::object();
            entry["id"] = body.Id.ToString();
            entry["name"] = body.Name;
            entry["ground"] = body.Ground;
            entry["mass"] = body.Mass;
            entry["inertia"] = vectorJson(body.Inertia);
            entry["force"] = vectorJson(body.Force);
            entry["torque"] = vectorJson(body.Torque);
            bodies.push_back(std::move(entry));
        }
        json["bodies"] = std::move(bodies);

        Json constraints = Json::array();
        for(const SimConstraintInfo& constraint : info.Constraints)
        {
            Json entry = Json::object();
            entry["id"] = constraint.Id.ToString();
            entry["name"] = constraint.Name;
            entry["kind"] = ConstraintKindNames[static_cast<uint32_t>(constraint.Kind)];
            entry["type"] = enumName(jointTypes, static_cast<uint32_t>(constraint.Type));
            entry["coordinate"] = enumName(coordinates, static_cast<uint32_t>(constraint.Coordinate));
            entry["expression"] = constraint.Expression;
            entry["body_i"] = constraint.BodyI;
            entry["body_j"] = constraint.BodyJ;
            entry["first_row"] = constraint.FirstRow;
            entry["rows"] = constraint.RowCount;
            constraints.push_back(std::move(entry));
        }
        json["constraints"] = std::move(constraints);

        Json springs = Json::array();
        for(const SimSpringDamperInfo& spring : info.SpringDampers)
        {
            Json entry = Json::object();
            entry["id"] = spring.Id.ToString();
            entry["name"] = spring.Name;
            entry["body_i"] = spring.BodyI;
            entry["body_j"] = spring.BodyJ;
            entry["pi"] = vectorJson(spring.Pi);
            entry["pj"] = vectorJson(spring.Pj);
            entry["free_length"] = spring.FreeLength;
            entry["stiffness"] = spring.Stiffness;
            entry["damping"] = spring.Damping;
            entry["actuator_force"] = spring.ActuatorForce;
            springs.push_back(std::move(entry));
        }
        json["spring_dampers"] = std::move(springs);

        Json points = Json::array();
        for(const SimPointInfo& point : info.Points)
        {
            Json entry = Json::object();
            entry["id"] = point.Id.ToString();
            entry["name"] = point.Name;
            entry["body"] = point.Body;
            entry["position"] = vectorJson(point.Position);
            points.push_back(std::move(entry));
        }
        json["points"] = std::move(points);

        //only a recording with force elements has the member: the descriptions of the others are what they were
        if(!info.Forces.empty())
        {
            Json forces = Json::array();
            for(const SimForceInfo& force : info.Forces)
            {
                Json entry = Json::object();
                entry["id"] = force.Entity.ToString();
                entry["name"] = force.Name;
                entry["type"] = enumName(forceTypes, static_cast<uint32_t>(force.Type));
                entry["body_i"] = force.BodyI;
                if(force.BodyJ == NoBody)
                {
                    entry["body_j"] = nullptr;
                }
                else
                {
                    entry["body_j"] = force.BodyJ;
                }
                forces.push_back(std::move(entry));
            }
            json["forces"] = std::move(forces);
        }

        //only a recording with blocks has the member: the descriptions of the others are what they were
        if(!info.Blocks.empty())
        {
            Json blocks = Json::array();
            for(const SimBlockInfo& block : info.Blocks)
            {
                Json entry = Json::object();
                entry["id"] = block.Id.ToString();
                entry["name"] = block.Name;
                //a vector's width only: a recording of scalar blocks is described as before vectors
                if(block.Width != 1)
                {
                    entry["width"] = block.Width;
                }
                blocks.push_back(std::move(entry));
            }
            json["blocks"] = std::move(blocks);
        }
        return json;
    }

    bool modelInfoFromJson(const Json& json, SimModelInfo& info, std::string& error)
    {
        const std::span<const EnumValueInfo> dimensions = enumNames(&getSettingsInfo(), "dimension");
        const std::span<const EnumValueInfo> analyses = enumNames(&getSettingsInfo(), "analysis");
        const std::span<const EnumValueInfo> jointTypes = enumNames(findComponent("Joint"), "type");
        const std::span<const EnumValueInfo> coordinates = enumNames(findComponent("Driver"), "coordinate");
        const std::span<const EnumValueInfo> forceTypes = enumNames(findComponent("Force"), "type");

        error.clear();
        SimModelInfo read;
        Reader top(json, "", error);
        uint32_t index = 0;
        top.Enum("dimension", dimensions, index);
        read.Dimension = static_cast<ModelDimension>(index);
        index = 0;
        top.Enum("analysis", analyses, index);
        read.Analysis = static_cast<AnalysisType>(index);
        top.Number("step_size", read.StepSize);
        top.Number("end_time", read.EndTime);
        top.Bool("stabilization", read.Stabilization);
        top.Number("alpha", read.Alpha);
        top.Number("beta", read.Beta);
        top.Number("kinematic_tolerance", read.KinematicTolerance);
        top.Vector("gravity", read.Gravity);
        if(top.Ok() && !(read.StepSize > 0.0))
        {
            top.Fail("step_size", "is not greater than 0");
        }

        if(const Json* parameters = top.Array("parameters"))
        {
            for(const Json& entry : *parameters)
            {
                SimParameterInfo parameter;
                Reader reader(entry, "a parameter", error);
                reader.String("name", parameter.Name);
                reader.Number("value", parameter.Value);
                read.Parameters.push_back(std::move(parameter));
            }
        }
        if(const Json* bodies = top.Array("bodies"))
        {
            for(const Json& entry : *bodies)
            {
                SimBodyInfo body;
                Reader reader(entry, "a body", error);
                reader.Id("id", body.Id);
                reader.String("name", body.Name);
                reader.Bool("ground", body.Ground);
                reader.Number("mass", body.Mass);
                reader.Vector("inertia", body.Inertia);
                reader.Vector("force", body.Force);
                reader.Vector("torque", body.Torque);
                read.Bodies.push_back(std::move(body));
            }
        }
        const uint64_t bodyCount = read.Bodies.size();
        if(const Json* constraints = top.Array("constraints"))
        {
            uint32_t nextRow = 0;
            for(const Json& entry : *constraints)
            {
                SimConstraintInfo constraint;
                Reader reader(entry, "a constraint", error);
                reader.Id("id", constraint.Id);
                reader.String("name", constraint.Name);
                std::string kind;
                reader.String("kind", kind);
                uint32_t kindIndex = 0;
                while(kindIndex < 3 && kind != ConstraintKindNames[kindIndex])
                {
                    kindIndex++;
                }
                if(reader.Ok() && kindIndex == 3)
                {
                    reader.Fail("kind", "has the unknown value '" + kind.substr(0, 32) + "'");
                }
                constraint.Kind = static_cast<SimConstraintKind>(kindIndex % 3);
                index = 0;
                reader.Enum("type", jointTypes, index);
                constraint.Type = static_cast<JointType>(index);
                index = 0;
                reader.Enum("coordinate", coordinates, index);
                constraint.Coordinate = static_cast<DriverCoordinate>(index);
                reader.String("expression", constraint.Expression);
                reader.Index("body_i", constraint.BodyI, bodyCount);
                reader.Index("body_j", constraint.BodyJ, bodyCount);
                reader.Index("first_row", constraint.FirstRow, MaxFrameDoubles);
                reader.Index("rows", constraint.RowCount, MaxFrameDoubles);
                //the rows follow each other without gaps: the frames are laid out that way
                if(reader.Ok() && constraint.FirstRow != nextRow)
                {
                    reader.Fail("first_row", "does not follow the rows of the constraint before");
                }
                nextRow = constraint.FirstRow + constraint.RowCount;
                read.Constraints.push_back(std::move(constraint));
            }
        }
        if(const Json* springs = top.Array("spring_dampers"))
        {
            for(const Json& entry : *springs)
            {
                SimSpringDamperInfo spring;
                Reader reader(entry, "a spring-damper", error);
                reader.Id("id", spring.Id);
                reader.String("name", spring.Name);
                reader.Index("body_i", spring.BodyI, bodyCount);
                reader.Index("body_j", spring.BodyJ, bodyCount);
                reader.Vector("pi", spring.Pi);
                reader.Vector("pj", spring.Pj);
                reader.Number("free_length", spring.FreeLength);
                reader.Number("stiffness", spring.Stiffness);
                reader.Number("damping", spring.Damping);
                reader.Number("actuator_force", spring.ActuatorForce);
                read.SpringDampers.push_back(std::move(spring));
            }
        }
        if(const Json* points = top.Array("points"))
        {
            for(const Json& entry : *points)
            {
                SimPointInfo point;
                Reader reader(entry, "a point of interest", error);
                reader.Id("id", point.Id);
                reader.String("name", point.Name);
                reader.Index("body", point.Body, bodyCount);
                reader.Vector("position", point.Position);
                read.Points.push_back(std::move(point));
            }
        }
        //optional: a recording without force elements has no such member
        if(const Json* forces = jsonFind(json, "forces"); forces != nullptr && error.empty())
        {
            if(!forces->is_array() || forces->size() > MaxRecordedForces)
            {
                top.Fail("forces", forces->is_array() ? "has " + std::to_string(forces->size()) + " entries; a run records at most " + std::to_string(MaxRecordedForces) + " forces" : std::string("is not a list"));
            }
            for(uint64_t i = 0; error.empty() && forces->is_array() && i < forces->size(); ++i)
            {
                SimForceInfo force;
                Reader reader((*forces)[i], "a force", error);
                reader.Id("id", force.Entity);
                reader.String("name", force.Name);
                uint32_t typeIndex = 0;
                reader.Enum("type", forceTypes, typeIndex);
                force.Type = static_cast<ForceType>(typeIndex);
                if(reader.Ok() && force.Type == ForceType::GRAVITY)
                {
                    reader.Fail("type", "cannot be 'gravity' in recorded forces");
                }
                reader.Index("body_i", force.BodyI, bodyCount);
                if(const Json* bodyJ = reader.Member("body_j"); bodyJ != nullptr && reader.Ok())
                {
                    if(bodyJ->is_null())
                    {
                        force.BodyJ = NoBody;
                    }
                    else
                    {
                        int64_t value = 0;
                        if(!jsonToInt(*bodyJ, value) || value < 0 || static_cast<uint64_t>(value) >= bodyCount)
                        {
                            reader.Fail("body_j", "is not null or a whole number in its range");
                        }
                        else
                        {
                            force.BodyJ = static_cast<uint32_t>(value);
                        }
                    }
                }
                read.Forces.push_back(std::move(force));
            }
        }
        //optional: a recording without blocks has no such member
        if(const Json* blocks = jsonFind(json, "blocks"); blocks != nullptr && error.empty())
        {
            if(!blocks->is_array() || blocks->size() > MaxRecordedBlocks)
            {
                top.Fail("blocks", blocks->is_array() ? "has " + std::to_string(blocks->size()) + " entries; a run records at most " + std::to_string(MaxRecordedBlocks) + " blocks" : std::string("is not a list"));
            }
            for(uint64_t i = 0; error.empty() && blocks->is_array() && i < blocks->size(); ++i)
            {
                SimBlockInfo block;
                Reader reader((*blocks)[i], "a block", error);
                reader.Id("id", block.Id);
                reader.String("name", block.Name);
                //optional: only a vector has it, an integer 2 ... MaxSignalWidth
                if(const Json* width = (*blocks)[i].is_object() ? jsonFind((*blocks)[i], "width") : nullptr; width != nullptr && reader.Ok())
                {
                    int64_t value = 0;
                    if(!jsonToInt(*width, value) || value < 2 || value > MaxSignalWidth)
                    {
                        reader.Fail("width", "is not a whole number from 2 to " + std::to_string(MaxSignalWidth));
                    }
                    block.Width = static_cast<uint32_t>(std::clamp<int64_t>(value, 1, MaxSignalWidth));
                }
                read.Blocks.push_back(std::move(block));
            }
        }
        if(!error.empty())
        {
            return false;
        }
        info = std::move(read);
        return true;
    }

    namespace
    {
        // Reads the contact section of a version 2 file into `log`. Every size is checked against the bytes that
        // are there before anything is allocated. Returns false and sets `error`.
        bool readContactSection(std::span<const uint8_t> section, ContactLog& log, std::string& error)
        {
            if(section.size() < ContactHeaderSize || std::memcmp(section.data(), ContactMagic.data(), ContactMagic.size()) != 0)
            {
                error = "the results file is damaged: its contact section does not start with its signature";
                return false;
            }
            if(get32(section.data() + 28) != crc32(section.first(28)))
            {
                error = "the results file is damaged: the checksum of the header of its contact section is wrong";
                return false;
            }
            const uint64_t tableSize = get32(section.data() + 8);
            const uint64_t eventCount = get32(section.data() + 12);
            const uint64_t eventBytes = get32(section.data() + 16);
            const uint64_t rest = section.size() - ContactHeaderSize;
            if(eventBytes != ContactEventBytes || tableSize > MaxResultsColliderTableBytes || tableSize > rest || eventCount > MaxContactEventLimit || rest - tableSize != eventCount * ContactEventBytes)
            {
                error = "the results file is damaged: the header of its contact section names sizes that cannot be";
                return false;
            }
            const std::span<const uint8_t> table = section.subspan(ContactHeaderSize, tableSize);
            const std::span<const uint8_t> events = section.subspan(ContactHeaderSize + tableSize);
            if(get32(section.data() + 20) != crc32(table))
            {
                error = "the results file is damaged: the checksum of its table of colliders is wrong";
                return false;
            }
            if(get32(section.data() + 24) != crc32(events))
            {
                error = "the results file is damaged: the checksum of its contact events is wrong";
                return false;
            }
            std::string parseError;
            const std::optional<Json> json = parseJson(std::string_view(reinterpret_cast<const char*>(table.data()), table.size()), parseError);  // bytes as characters
            if(!json.has_value() || !json->is_array())
            {
                error = "the table of colliders of the results is damaged: " + (json.has_value() ? std::string("it is not a list") : parseError);
                return false;
            }
            //a run without colliders writes version 1: a version 2 file names at least one collider (otherwise it
            //would be written again as another file)
            if(json->empty())
            {
                error = "the results file is damaged: its contact section has no collider";
                return false;
            }
            std::vector<ContactLogCollider> colliders;
            colliders.reserve(json->size());
            for(const Json& entry : *json)
            {
                const Json* id = jsonFind(entry, "id");
                const Json* name = jsonFind(entry, "name");
                std::string idText;
                ContactLogCollider collider;
                const std::optional<Uuid> parsed = id != nullptr && jsonToString(*id, idText) ? Uuid::Parse(idText) : std::nullopt;
                if(!parsed.has_value() || name == nullptr || !jsonToString(*name, collider.Name))
                {
                    error = "the table of colliders of the results is damaged: collider " + std::to_string(colliders.size()) + " has no valid 'id' and 'name'";
                    return false;
                }
                collider.Entity = *parsed;
                colliders.push_back(std::move(collider));
            }
            ContactLog loaded(static_cast<uint32_t>(eventCount));
            loaded.Reserve(static_cast<uint32_t>(eventCount));
            const uint8_t* in = events.data();
            for(uint64_t i = 0; i < eventCount; ++i)
            {
                ContactEvent event;
                event.Step = get64(in);
                event.BeginStep = get64(in + 8);
                event.ColliderA = get32(in + 16);
                event.ColliderB = get32(in + 20);
                const uint32_t phase = get32(in + 24);
                double values[11];
                for(uint32_t k = 0; k < 11; ++k)
                {
                    values[k] = std::bit_cast<double>(get64(in + 32 + 8 * k));
                }
                //a run logs beginnings and ends, never the contacts that persist
                if(phase > static_cast<uint32_t>(ContactPhase::END) || phase == static_cast<uint32_t>(ContactPhase::PERSIST) || get32(in + 28) != 0 || event.ColliderA >= colliders.size() || event.ColliderB >= colliders.size())
                {
                    error = "the results file is damaged: contact event " + std::to_string(i) + " names a phase or a collider that does not exist";
                    return false;
                }
                if(!std::all_of(std::begin(values), std::end(values), [](double value)
                                {
                                    return std::isfinite(value);
                                }))
                {
                    error = "the results file is damaged: contact event " + std::to_string(i) + " has a value that is not a finite number";
                    return false;
                }
                event.Phase = static_cast<ContactPhase>(phase);
                event.Time = values[0];
                event.BeginTime = values[1];
                event.Position = Vec3(values[2], values[3], values[4]);
                event.Normal = Vec3(values[5], values[6], values[7]);
                event.Depth = values[8];
                event.ApproachSpeed = values[9];
                event.MaxDepth = values[10];
                loaded.Append(event);
                in += ContactEventBytes;
            }
            loaded.SetColliders(std::move(colliders));
            log = std::move(loaded);
            return true;
        }
    }

    bool writeResults(const SimRecording& recording, std::vector<uint8_t>& data, std::string& error)
    {
        std::string description;
        if(!formatJson(modelInfoToJson(recording.GetInfo()), JsonStyle::COMPACT, description))
        {
            error = "the results cannot be written: a name in the model is not valid UTF-8 text";
            return false;
        }
        if(description.size() > MaxResultsDescriptionBytes)
        {
            error = "the results cannot be written: the description of the model is larger than " + std::to_string(MaxResultsDescriptionBytes) + " bytes";
            return false;
        }
        //what the reader refuses is not written: samples at finite times one after the other, events that begin or
        //end with finite values
        const uint32_t timeIndex = recording.GetLayout().Time;
        double previousTime = -std::numeric_limits<double>::infinity();
        for(uint32_t sample = 0; sample < recording.GetSampleCount(); ++sample)
        {
            const double time = recording.GetFrame(sample)[timeIndex];
            if(!std::isfinite(time) || !(time > previousTime))
            {
                error = "the results cannot be written: sample " + std::to_string(sample) + " has a time that is not finite or not after the sample before it";
                return false;
            }
            previousTime = time;
        }
        for(const ContactEvent& event : recording.GetContactLog().GetEvents())
        {
            const double values[] = {event.Time, event.BeginTime, event.Position.x, event.Position.y, event.Position.z, event.Normal.x, event.Normal.y, event.Normal.z, event.Depth, event.ApproachSpeed, event.MaxDepth};
            if(event.Phase == ContactPhase::PERSIST || !std::all_of(std::begin(values), std::end(values), [](double value)
                                                                    {
                                                                        return std::isfinite(value);
                                                                    }))
            {
                error = "the results cannot be written: a contact event persists or has a value that is not a finite number";
                return false;
            }
        }
        //the contact section, if the run had colliders: a recording without them gives the bytes of version 1
        const ContactLog& log = recording.GetContactLog();
        const bool contacts = !log.GetColliders().empty() || !log.GetEvents().empty();
        std::string table;
        if(contacts)
        {
            Json colliders = Json::array();
            for(const ContactLogCollider& collider : log.GetColliders())
            {
                Json entry = Json::object();
                entry["id"] = collider.Entity.ToString();
                entry["name"] = collider.Name;
                colliders.push_back(std::move(entry));
            }
            if(!formatJson(colliders, JsonStyle::COMPACT, table))
            {
                error = "the results cannot be written: the name of a collider is not valid UTF-8 text";
                return false;
            }
            if(table.size() > MaxResultsColliderTableBytes)
            {
                error = "the results cannot be written: the table of colliders is larger than " + std::to_string(MaxResultsColliderTableBytes) + " bytes";
                return false;
            }
        }
        const uint64_t eventCount = log.GetEvents().size();
        const uint64_t sectionBytes = contacts ? ContactHeaderSize + table.size() + eventCount * ContactEventBytes : 0;
        const uint32_t frameSize = recording.GetLayout().Size;
        const uint64_t frames = recording.GetSampleCount();
        const uint64_t frameBytes = frames * frameSize * sizeof(double);
        data.assign(HeaderSize + description.size() + frameBytes + sectionBytes, 0);
        std::memcpy(data.data() + HeaderSize, description.data(), description.size());
        uint8_t* out = data.data() + HeaderSize + description.size();
        for(uint32_t sample = 0; sample < frames; ++sample)
        {
            for(double value : recording.GetFrame(sample))
            {
                put64(out, std::bit_cast<uint64_t>(value));
                out += 8;
            }
        }
        if(contacts)
        {
            uint8_t* section = out;
            std::memcpy(section, ContactMagic.data(), ContactMagic.size());
            put32(section + 8, static_cast<uint32_t>(table.size()));
            put32(section + 12, static_cast<uint32_t>(eventCount));
            put32(section + 16, static_cast<uint32_t>(ContactEventBytes));
            std::memcpy(section + ContactHeaderSize, table.data(), table.size());  // NOLINT(bugprone-not-null-terminated-result): the name table's bytes; the file states their length, no terminator
            uint8_t* next = section + ContactHeaderSize + table.size();
            for(const ContactEvent& event : log.GetEvents())
            {
                put64(next, event.Step);
                put64(next + 8, event.BeginStep);
                put32(next + 16, event.ColliderA);
                put32(next + 20, event.ColliderB);
                put32(next + 24, static_cast<uint32_t>(event.Phase));
                put32(next + 28, 0);
                const double values[11] = {event.Time, event.BeginTime, event.Position.x, event.Position.y, event.Position.z, event.Normal.x, event.Normal.y, event.Normal.z, event.Depth, event.ApproachSpeed, event.MaxDepth};
                for(uint32_t i = 0; i < 11; ++i)
                {
                    put64(next + 32 + 8 * i, std::bit_cast<uint64_t>(values[i]));
                }
                next += ContactEventBytes;
            }
            const std::span<const uint8_t> sectionBytesNow(section, sectionBytes);
            put32(section + 20, crc32(sectionBytesNow.subspan(ContactHeaderSize, table.size())));
            put32(section + 24, crc32(sectionBytesNow.subspan(ContactHeaderSize + table.size())));
            put32(section + 28, crc32(sectionBytesNow.first(28)));
        }
        std::memcpy(data.data(), Magic.data(), Magic.size());
        const bool forces = !recording.GetInfo().Forces.empty();
        const bool blocks = !recording.GetInfo().Blocks.empty();
        const bool vectors = std::any_of(recording.GetInfo().Blocks.begin(), recording.GetInfo().Blocks.end(), [](const SimBlockInfo& block)
                                         {
                                             return block.Width != 1;
                                         });
        put32(data.data() + 8, forces ? ForceFormatVersion : (vectors ? VectorBlockFormatVersion : (blocks ? BlockFormatVersion : (contacts ? ContactFormatVersion : PlainFormatVersion))));
        put32(data.data() + 12, static_cast<uint32_t>(description.size()));
        put64(data.data() + 16, frames);
        put32(data.data() + 24, frameSize);
        put32(data.data() + 28, recording.GetRecordEvery());
        put32(data.data() + 32, recording.GetInvalidCount());
        const std::span<const uint8_t> bytes(data);
        put32(data.data() + 36, crc32(bytes.subspan(HeaderSize, description.size())));
        put32(data.data() + 40, crc32(bytes.subspan(HeaderSize + description.size(), frameBytes)));
        put32(data.data() + 44, crc32(bytes.first(44)));
        return true;
    }

    bool isResultsFile(std::span<const uint8_t> data)
    {
        return data.size() >= Magic.size() && std::memcmp(data.data(), Magic.data(), Magic.size()) == 0;
    }

    ResultsLoadResult readResults(std::span<const uint8_t> data)
    {
        if(!isResultsFile(data))
        {
            return fail("not a results file (.msimres): the data does not start with its signature");
        }
        if(data.size() < HeaderSize)
        {
            return fail("the results file is damaged: it ends inside its header");
        }
        if(get32(data.data() + 44) != crc32(data.first(44)))
        {
            return fail("the results file is damaged: the checksum of its header is wrong");
        }
        const uint32_t version = get32(data.data() + 8);
        if(version == 0 || version > ResultsFormatVersion)
        {
            return fail("the results file has format version " + std::to_string(version) + "; this program reads up to version " + std::to_string(ResultsFormatVersion));
        }
        const uint64_t descriptionSize = get32(data.data() + 12);
        const uint64_t frames = get64(data.data() + 16);
        const uint64_t frameSize = get32(data.data() + 24);
        const uint32_t recordEvery = get32(data.data() + 28);
        const uint32_t invalid = get32(data.data() + 32);
        const uint64_t rest = data.size() - HeaderSize;
        //every size against the data that is there, before anything is allocated; the divisions cannot overflow
        if(descriptionSize > MaxResultsDescriptionBytes || descriptionSize > rest || frameSize == 0 || frameSize > MaxFrameDoubles || recordEvery == 0)
        {
            return fail("the results file is damaged: its header names sizes that cannot be");
        }
        //version 1 ends with its frames; version 2 has the contact section after them; versions 3 and 4 have it if
        //anything follows the frames
        const uint64_t afterDescription = rest - descriptionSize;
        if(version != PlainFormatVersion && frames > afterDescription / (frameSize * sizeof(double)))
        {
            return fail("the results file is damaged: its size does not fit the number of frames in its header");
        }
        const uint64_t afterFrames = version != PlainFormatVersion ? afterDescription - frames * frameSize * sizeof(double) : 0;
        const bool contacts = version == ContactFormatVersion || (version >= BlockFormatVersion && afterFrames > 0);
        if(contacts && afterFrames < ContactHeaderSize)
        {
            return fail("the results file is damaged: its size does not fit the number of frames in its header");
        }
        const uint64_t frameBytes = version != PlainFormatVersion ? frames * frameSize * sizeof(double) : afterDescription;
        if(frameBytes % (frameSize * sizeof(double)) != 0 || frameBytes / (frameSize * sizeof(double)) != frames || invalid > frames)
        {
            return fail("the results file is damaged: its size does not fit the number of frames in its header");
        }
        if(frameBytes > MaxRecordingBytes)
        {
            return fail("the results file holds " + std::to_string(frameBytes) + " bytes of frames; at most " + std::to_string(MaxRecordingBytes) + " can be loaded");
        }
        const std::span<const uint8_t> description = data.subspan(HeaderSize, descriptionSize);
        const std::span<const uint8_t> frameData = data.subspan(HeaderSize + descriptionSize, frameBytes);
        if(get32(data.data() + 36) != crc32(description))
        {
            return fail("the results file is damaged: the checksum of its description is wrong");
        }
        if(get32(data.data() + 40) != crc32(frameData))
        {
            return fail("the results file is damaged: the checksum of its frames is wrong");
        }
        std::string error;
        const std::optional<Json> json = parseJson(std::string_view(reinterpret_cast<const char*>(description.data()), description.size()), error);  // bytes as characters
        if(!json.has_value())
        {
            return fail("the description of the results is damaged: " + error);
        }
        SimModelInfo info;
        if(!modelInfoFromJson(*json, info, error))
        {
            return fail(error);
        }
        //forces are version 5's, and a version 5 file has them (otherwise it would be written as version 1..4)
        if(info.Forces.empty() == (version == ForceFormatVersion))
        {
            return fail(info.Forces.empty() ? "the results file is damaged: it is of format version 5 and its description has no forces" : "the results file is damaged: its description has forces, which only format version 5 has");
        }
        if(info.Forces.size() > MaxRecordedForces)
        {
            return fail("the results file is damaged: its description has " + std::to_string(info.Forces.size()) + " forces; a run records at most " + std::to_string(MaxRecordedForces));
        }
        if(version < ForceFormatVersion)
        {
            //blocks are version 3's and 4's, and such a file has them (otherwise it would be written as version 1 or 2); a
            //block of more than one value is version 4's, and a version 4 file has one (otherwise it would be version 3)
            if(info.Blocks.empty() == (version >= BlockFormatVersion))
            {
                return fail(info.Blocks.empty() ? "the results file is damaged: it is of format version " + std::to_string(version) + " and its description has no blocks" : "the results file is damaged: its description has blocks, which only format versions 3 to 5 have");
            }
            const bool vectors = std::any_of(info.Blocks.begin(), info.Blocks.end(), [](const SimBlockInfo& block)
                                             {
                                                 return block.Width != 1;
                                             });
            if(vectors != (version == VectorBlockFormatVersion))
            {
                return fail(vectors ? "the results file is damaged: its description has blocks of more than one value, which only format versions 4 and 5 have" : "the results file is damaged: it is of format version 4 and its description has no block of more than one value");
            }
        }
        const uint32_t values = getBlockValueCount(info.Blocks);
        if(values > MaxRecordedBlockValues)
        {
            return fail("the results file is damaged: its blocks have " + std::to_string(values) + " values; a run records at most " + std::to_string(MaxRecordedBlockValues));
        }
        const uint32_t layoutSize = makeFrameLayout(info, values).Size;
        if(layoutSize != frameSize)
        {
            return fail("the results file is damaged: its description is of a model with " + std::to_string(layoutSize) + " values per frame, its frames have " + std::to_string(frameSize));
        }
        ResultsLoadResult result;
        //a limit that holds exactly what the file has (and at least the smallest a recording takes)
        result.Loaded = std::make_shared<SimRecording>(std::move(info), frameBytes, recordEvery);
        std::vector<double> frame(frameSize);
        const uint8_t* in = frameData.data();
        const uint32_t timeIndex = result.Loaded->GetLayout().Time;
        double previousTime = -std::numeric_limits<double>::infinity();
        for(uint64_t sample = 0; sample < frames; ++sample)
        {
            for(uint64_t i = 0; i < frameSize; ++i)
            {
                frame[i] = std::bit_cast<double>(get64(in));
                in += 8;
            }
            //a run's samples are taken at finite times, one after the other: the readers of a recording rely on it
            //(the sample at a time is found from the first time and the period)
            if(!std::isfinite(frame[timeIndex]) || !(frame[timeIndex] > previousTime))
            {
                return fail("the results file is damaged: sample " + std::to_string(sample) + " has a time that is not finite or not after the sample before it");
            }
            previousTime = frame[timeIndex];
            if(!result.Loaded->Append(frame))
            {
                return fail("the results file holds more frames than a recording takes");
            }
        }
        for(uint32_t i = 0; i < invalid; ++i)
        {
            result.Loaded->CountInvalid();
        }
        if(contacts && !readContactSection(data.subspan(HeaderSize + descriptionSize + frameBytes), result.Loaded->GetContactLog(), error))
        {
            return fail(error);
        }
        return result;
    }

    bool saveResults(const SimRecording& recording, const std::filesystem::path& path, std::string& error)
    {
        std::vector<uint8_t> data;
        if(!writeResults(recording, data, error))
        {
            return false;
        }
        if(!writeBinaryFile(path, data))
        {
            error = "cannot write the file '" + path.string() + "'";
            return false;
        }
        return true;
    }

    ResultsLoadResult loadResults(const std::filesystem::path& path)
    {
        std::error_code code;
        const uint64_t size = std::filesystem::file_size(path, code);
        if(code)
        {
            return fail("cannot read the file '" + path.string() + "': " + code.message());
        }
        if(size > HeaderSize + MaxResultsDescriptionBytes + MaxRecordingBytes + ContactHeaderSize + MaxResultsColliderTableBytes + MaxContactEventLimit * ContactEventBytes)
        {
            return fail("the file '" + path.string() + "' is larger than a results file can be");
        }
        const std::optional<std::vector<uint8_t>> data = readBinaryFile(path);
        if(!data)
        {
            return fail("cannot read the file '" + path.string() + "'");
        }
        return readResults(*data);
    }

    std::string resultsChecksum(const SimRecording& recording, std::string& error)
    {
        std::vector<uint8_t> data;
        if(!writeResults(recording, data, error))
        {
            return {};
        }
        return sha256Hex(data);
    }
}
