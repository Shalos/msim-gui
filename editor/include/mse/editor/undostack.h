#pragma once

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "mse/core/json.h"
#include "mse/core/uuid.h"
#include "mse/scene/reflection.h"

namespace mse::editor
{
    enum class EditKind : uint8_t
    {
        // one field of a component, or of the settings, changes its value
        FIELD,
        // a component is added to or removed from an entity
        COMPONENT,
        // an entity with its descendants is created or destroyed
        ENTITIES,
        // an entity moves to another parent or sibling position
        MOVE,
        // the selection changes
        SELECTION,
        // one member of the scene's editor data (Scene::GetEditorData: "plots", "spectrum") changes
        EDITOR_DATA,
        // the scene's saved simulation state snapshots and/or active start state (Scene::GetSceneStates) change
        STATES
    };

    // One primitive change of the document that can be applied and taken back (applyEdit in session.h). Commands
    // change the document only through edits, so undo and redo need no code per command. Which members are used
    // depends on the kind.
    struct SceneEdit
    {
        EditKind Kind = EditKind::FIELD;
        // FIELD, COMPONENT, MOVE: the entity (nil with Component "SimSettings": the settings).
        // ENTITIES: the root of the created or destroyed subtree.
        Uuid Entity;
        // FIELD, COMPONENT: names of the reflection table.
        std::string Component;
        std::string Field;
        // FIELD: the value before and after.
        FieldValue Before;
        FieldValue After;
        // COMPONENT: true if the edit adds the component, false if it removes it.
        // ENTITIES: true if the edit creates the entities, false if it destroys them.
        bool Added = true;
        // COMPONENT: the component's fields (componentToJson). ENTITIES: the entities as an array of entity objects
        // (entityToJson), the root first, depth first.
        Json Data;
        // MOVE: parent (nil: root) and sibling index before and after. ENTITIES: IndexAfter is the root's sibling
        // index while it exists.
        Uuid ParentBefore;
        Uuid ParentAfter;
        uint32_t IndexBefore = 0;
        uint32_t IndexAfter = 0;
        // SELECTION
        std::vector<Uuid> SelectionBefore;
        std::vector<Uuid> SelectionAfter;
        // EDITOR_DATA: Field names the member; its value before and after, null where the member does not exist;
        // IndexBefore and IndexAfter its position among the members before and after (where a member that comes
        // back is put).
        Json EditorBefore;
        Json EditorAfter;
        // STATES: full SceneStates serialized via sceneStatesToJson before and after. AffectsStartState marks whether
        // the active start state or its physics data changed (drives UndoRecord::ChangesModel and result staleness).
        Json StatesBefore;
        Json StatesAfter;
        bool AffectsStartState = false;
    };

    // What one executed command changed: one step of undo.
    struct UndoRecord
    {
        // Name of the command, for the history.
        std::string Command;
        // In the order they were applied.
        std::vector<SceneEdit> Edits;
        // Not empty: the record may be merged with the one before it if that has the same key (a drag that issues
        // one command per frame becomes one step).
        std::string MergeKey;
        // Set by the stack: a number no other state of the document has.
        uint64_t Serial = 0;
        // Set by the stack: estimate of the memory the record holds.
        uint64_t Bytes = 0;
        // Set by the stack: the record changes something a model file holds (not only the selection).
        bool ChangesDocument = false;
        // Set by the stack: the record changes what a simulation reads (not only the selection or editor data).
        bool ChangesModel = false;
    };

    // Limits of the history: beyond either the oldest steps are dropped.
    inline constexpr uint32_t DefaultUndoRecords = 256;
    inline constexpr uint64_t DefaultUndoBytes = 64ull * 1024 * 1024;

    // The history of executed commands. It only keeps the records and the position; applying and taking back edits
    // is done by the session functions undo and redo.
    class UndoStack
    {
        public:
        explicit UndoStack(uint32_t maxRecords = DefaultUndoRecords, uint64_t maxBytes = DefaultUndoBytes);

        // Adds the record of a command that was just executed. Records that could be redone are dropped. If the
        // record has a merge key equal to that of the last record, its edits are merged into that record instead
        // (for the same field: the first "before" and the last "after"). Then the oldest records are dropped until
        // the limits hold; at least the newest record is kept.
        void Push(UndoRecord record);

        // The record that undo would take back, or redo would apply again; nullptr if there is none.
        const UndoRecord* PeekUndo() const;
        const UndoRecord* PeekRedo() const;
        // Moves the position after the caller took a record back or applied it again.
        void MoveBack();
        void MoveForward();
        void Clear();

        uint32_t GetUndoCount() const;
        uint32_t GetRedoCount() const;
        uint64_t GetBytes() const;
        // Command names: what undo would take back, newest first, and what redo would apply, next first.
        std::vector<std::string> GetUndoNames() const;
        std::vector<std::string> GetRedoNames() const;

        // A number that identifies the state the document is in: it changes with every Push, MoveBack and
        // MoveForward and comes back when undo and redo return to a state. A session remembers the number at which
        // the document was saved.
        uint64_t GetStateSerial() const;
        // The same for the document alone: it does not change with steps that only change the selection, which no
        // model file holds. A session remembers this number to know whether the document has unsaved changes.
        uint64_t GetDocumentSerial() const;
        // The same for the model alone - the entities, their components and the settings: it does not change
        // with steps that only change the selection or the editor data (plot definitions), which no simulation
        // reads. Results of a run are those of the model with this number; the viewport's collision world too.
        uint64_t GetModelSerial() const;

        private:
        void Trim();

        std::deque<UndoRecord> mRecords;  // bounded by mMaxRecords and mMaxBytes
        uint32_t mPosition = 0;  // records [0, mPosition) are applied
        uint32_t mMaxRecords;
        uint64_t mMaxBytes;
        uint64_t mBytes = 0;
        uint64_t mNextSerial = 1;
        uint64_t mBaseSerial = 0;  // the state below the oldest record
        uint64_t mBaseDocumentSerial = 0;  // the document below the oldest record
        uint64_t mBaseModelSerial = 0;  // the model below the oldest record
    };

    // Estimate of the memory an edit holds: its strings, values and JSON data.
    uint64_t estimateEditBytes(const SceneEdit& edit);
}
