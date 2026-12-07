#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "mse/asset/assetregistry.h"
#include "mse/physics/debuglines.h"
#include "mse/physics/physicsworld.h"
#include "mse/scene/scene.h"
#include "mse/scene/scenevalidation.h"

// What the viewport draws of the collision world: the wireframes of the colliders and the markers of the contacts,
// as the line segments of mse/physics/debuglines.h. Which world they come from follows what the viewport shows:
//   - a playback: a world built from the playback's copy of the document, its bodies posed as the sample shown and
//     the pairs that touch at those poses found anew (the recording's contact log holds only the begin and the end
//     of every contact, not the points in between);
//   - a simulation run: the run's own world - the colliders where the simulation has them, the contacts of the
//     current step;
//   - otherwise: a world built from the document and kept until the document or its assets change. A document has
//     no contacts: nothing is collided before a run.
// A scene whose world cannot be built as a whole is drawn without the colliders that are at fault; the issues say
// which and why (the inspector shows them at their fields). Nothing here writes to the log.
namespace mse::editor
{
    class EditorSession;

    enum class ColliderOverlaySource : uint8_t
    {
        // The scene shown has no world: no collider that can be built, or a run without colliders.
        NONE,
        DOCUMENT,
        RUN,
        PLAYBACK
    };

    // "none", "document", "run", "playback".
    std::string_view getColliderOverlaySourceName(ColliderOverlaySource source);

    // Most wireframe lines the viewport draws (a mesh collider has three per triangle); colliders beyond that are
    // left out as a whole and the data says so. Every line is a quad of the overlay batch.
    inline constexpr uint32_t MaxColliderOverlayLines = 60000;
    // Most colliders with an error that are left out to build the rest: a scene with more shows no wireframes.
    inline constexpr uint32_t MaxSkippedColliders = 256;

    struct ColliderOverlayData
    {
        ColliderOverlaySource Source = ColliderOverlaySource::NONE;
        // Colliders of the world the lines come from.
        uint32_t Colliders = 0;
        // Colliders of the scene that are not in that world because they cannot be built.
        uint32_t Skipped = 0;
        // Pairs that touch (run and playback).
        uint32_t Contacts = 0;
        // The sizes the lines were made with.
        DebugLineOptions Options;
        // collectColliderLines of the world; empty when not asked for.
        std::vector<DebugLine> ColliderLines;
        // collectContactLines of the world; empty when not asked for or when the source is the document.
        std::vector<DebugLine> ContactLines;
        // MaxColliderOverlayLines cut the wireframes.
        bool Truncated = false;
        // What the world said when it was built from the document or the playback's copy (errors and warnings);
        // empty for a run, which does not start with errors.
        std::vector<SceneIssue> Issues;
        // One line for the viewport: why colliders are missing from the picture; empty if nothing is.
        std::string Message;
    };

    // The sizes of the lines for a world, chosen once per world so that the picture does not change while bodies
    // move: with R the radius of the sphere around the bounds of all colliders that have bounds (1 if there is
    // none), a plane is a square of half size 2 R + the distance of its origin from that sphere's center, a contact
    // marker has half size R / 20 and a contact normal the length R / 4. A run's sizes are those of its start, a
    // playback's those of the document's world (the same, unless the document changed since the run).
    DebugLineOptions makeColliderLineOptions(const PhysicsWorld& world);

    // PhysicsWorld::Create for a scene, and if that fails because of colliders at fault, once more for a copy of
    // the scene without them. `issues` are those of the first attempt; `skipped` counts the colliders left out.
    // Returns nullptr if nothing can be built (an error that names no collider, more than MaxSkippedColliders at
    // fault, or the rest fails too).
    std::unique_ptr<PhysicsWorld> buildWorldWithoutFaults(const Scene& scene, AssetRegistry* assets, std::vector<SceneIssue>& issues, uint32_t& skipped);

    class ColliderOverlay
    {
        public:
        // The lines for what the viewport shows now. Worlds and lines are computed only when what they depend on
        // changed: the model (the history's model serial: selecting or defining a plot builds nothing) and the assets'
        // generation for a built world, the run's step for a run, the sample for a playback, an optional non-destructive
        // state preview scene, and what is asked for.
        const ColliderOverlayData& Get(EditorSession& session, bool colliders, bool contacts, const Scene* previewScene = nullptr, uint64_t previewSerial = 0);
        // The issues of the document's colliders (errors and warnings of its world), for the inspector. Builds
        // the document's world if the document changed since it was built.
        const std::vector<SceneIssue>& GetDocumentIssues(EditorSession& session);
        // Changes whenever Get returns other data than before.
        uint64_t GetSerial() const;
        // How often a world was built (for tests: a world is kept while nothing changed).
        uint64_t GetBuildCount() const;
        // Forgets everything (the document was replaced).
        void Clear();

        private:
        struct BuiltWorld
        {
            std::unique_ptr<PhysicsWorld> World;
            std::vector<SceneIssue> Issues;
            uint32_t Skipped = 0;
            DebugLineOptions Options;
            const Scene* Source = nullptr;
            uint64_t ModelSerial = 0;
            uint64_t AssetGeneration = 0;
            bool Valid = false;
        };

        void Build(BuiltWorld& built, const Scene& scene, EditorSession& session);
        bool IsCurrent(const BuiltWorld& built, const Scene& scene, const EditorSession& session) const;

        BuiltWorld mDocument;
        BuiltWorld mPlayback;
        // The run's world the options were made for.
        const PhysicsWorld* mRunWorld = nullptr;
        DebugLineOptions mRunOptions;
        ColliderOverlayData mData;
        uint64_t mDataKey = 0;
        bool mHasData = false;
        uint64_t mSerial = 0;
        uint64_t mBuildCount = 0;
    };
}
