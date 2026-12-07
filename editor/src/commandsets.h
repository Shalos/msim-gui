#pragma once

#include <vector>

#include "mse/editor/commandregistry.h"
#include "mse/scene/reflection.h"
#include "mse/scene/scene.h"

// The groups of commands that registerCommands (sessioncommands.cpp) registers. Private to the editor library.
namespace mse::editor
{
    // ui.*, view.*, render.*
    void registerUiCommands(CommandRegistry& registry);
    // entity.*, hierarchy.*, component.*, field.*, selection.*, settings.*, scene.*, expression.*, point.*
    void registerSceneCommands(CommandRegistry& registry);

    // Writes one field of an entity's component as field.set, node.link and node.unlink do, with the rule of
    // attachment points (FieldInfo::BodyField): setting a point field to a point that lies below a body also writes
    // the body field it fixes, and setting a body field to a body that a set point is not on clears that point
    // field - each in the same step of undo. Every edit is applied only if it changes something; `changed` says
    // whether one did. Returns false if an edit failed (CommandContext::Apply has said why).
    bool applyFieldEdit(CommandContext& context, const Uuid& entity, const ComponentInfo& info, const FieldInfo& field, FieldValue value, bool& changed);
    // asset.*
    void registerAssetCommands(CommandRegistry& registry);
    // sim.*, results.*, analysis.*
    void registerSimCommands(CommandRegistry& registry);
    // node.*
    void registerNodeCommands(CommandRegistry& registry);
    // What node.connect (and node.create_linked) and entity.destroy do to the folded sources they leave unread
    // (docs/architecture.md, "Signal ports and folded sources"): findFoldedInputs gives the folded sources
    // (findFoldedSources) among the inputs of the blocks `readers`, each once, found before the command's own edits;
    // removeUnreadSources destroys each of them that no block input (a scope's and an actuator's included) and no plot
    // curve names any more, in the same step of undo - leaving the selection first -, and appends its identifier to
    // `removed`; one that is gone already is skipped. Returns false if an edit failed.
    std::vector<Uuid> findFoldedInputs(const Scene& scene, const std::vector<Entity>& readers);
    bool removeUnreadSources(CommandContext& context, const std::vector<Uuid>& sources, Json& removed);
    // node.group, node.ungroup, node.rename_group, node.collapse, node.expand, node.group_add, node.group_remove
    void registerGroupCommands(CommandRegistry& registry);
    // What the commands that destroy and copy entities and rename or remove parameters do to the diagram's groups
    // (docs/architecture.md, "Groups"), each an edit of the editor data in the same step of undo, after the command's own edits:
    // the destroyed entities leave their groups (a group left without nodes is removed); the copies of members join
    // their originals' groups (`copies`: original, copy); a renamed parameter keeps its groups; a removed one leaves
    // them. Returns false if the edit failed.
    bool keepGroupsAfterDestroy(CommandContext& context, const std::vector<Uuid>& gone);
    bool keepGroupsAfterDuplicate(CommandContext& context, const std::vector<std::pair<Uuid, Uuid>>& copies);
    bool keepGroupsAfterParameters(CommandContext& context, const std::string& from, const std::string& to);
    bool keepGroupsAfterParameterRemoval(CommandContext& context);
    // node.move and node.auto_layout of groups: each named group placed by hand at X, Y (Placed) or given back to the
    // automatic layout, one edit of the editor data; `changed` counts the groups whose place changed.
    struct GroupPlace
    {
        std::string Name;
        bool Placed = false;
        double X = 0.0;
        double Y = 0.0;
    };
    bool placeGroups(CommandContext& context, const std::vector<GroupPlace>& places, uint32_t& changed);
    // field.bind, field.unbind, node.expose, settings.rename_parameter
    void registerBindingCommands(CommandRegistry& registry);
    // field.bind and field.unbind on an entity, for the commands that bind as part of what they do (node.connect,
    // node.disconnect): the key `text` bound to the number parameter `parameter` (refused as field.bind refuses,
    // naming `fieldPath` or `parameterPath`; `binding` is the binding's kind, "run" or "start"), or its binding
    // removed. `changed` says whether anything changed.
    bool bindField(CommandContext& context, Entity entity, const std::string& text, const std::string& parameter, std::string_view fieldPath, std::string_view parameterPath, bool& changed, std::string& binding);
    bool unbindField(CommandContext& context, Entity entity, const std::string& text, bool& changed);
    // What settings.set does when it changes the list of parameters: for every parameter name that the list had
    // and has no longer, the bindings to it are removed (a Bindings component with its last binding) and the
    // actuators that set it lose their parameter (Block.parameter becomes empty: the validation then asks for one),
    // in the same step of undo. Returns false if an edit failed; `removed` counts the bindings and actuators changed.
    bool dropParameterUses(CommandContext& context, const PropertyList& before, const PropertyList& after, uint32_t& removed);
    // playback.*
    void registerPlaybackCommands(CommandRegistry& registry);
    // plot.*, spectrum.*, points.*
    void registerPlotCommands(CommandRegistry& registry);
    // jacobian.*
    void registerJacobianCommands(CommandRegistry& registry);
    // state.*
    void registerStateCommands(CommandRegistry& registry);
    // Resolves a "state" parameter (null / "model" / "Model definition" / snapshot UUID / unique snapshot name) to a
    // state Uuid (nil = built-in Model definition). Calls FailParam on error.
    bool resolveStateParam(CommandContext& context, const Json& value, std::string_view paramPath, bool allowBuiltIn, Uuid& outId);
    // physics.*
    void registerPhysicsCommands(CommandRegistry& registry);
    // script.*
    void registerScriptCommands(CommandRegistry& registry);
    // export.*
    void registerExportCommands(CommandRegistry& registry);
    // agent.*, events.*, sim.wait
    void registerAgentCommands(CommandRegistry& registry);
}
