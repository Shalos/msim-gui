#include "collideroverlay.h"

#include <algorithm>
#include <cmath>

#include "mse/editor/session.h"

namespace mse::editor
{
    namespace
    {
        // Longest text of an issue that goes into the viewport's line.
        constexpr uint32_t MaxMessageText = 160;

        void hashBytes(uint64_t& hash, const void* data, uint64_t size)
        {
            const uint8_t* bytes = static_cast<const uint8_t*>(data);
            for(uint64_t i = 0; i < size; ++i)
            {
                hash = (hash ^ bytes[i]) * 1099511628211ull;
            }
        }

        template <typename T>
        void hashValue(uint64_t& hash, const T& value)
        {
            hashBytes(hash, &value, sizeof(T));
        }

        // The rotation of a world matrix without its scale, as PhysicsWorld::Create reads an entity's.
        Quat rotationOf(const Mat4& world)
        {
            glm::dmat3 axes(1.0);
            for(int32_t c = 0; c < 3; ++c)
            {
                const Vec3 column(world[c]);
                const double length = glm::length(column);
                if(length > 0.0 && std::isfinite(length))
                {
                    axes[c] = column / length;
                }
            }
            return glm::normalize(glm::quat_cast(axes));
        }

        uint32_t countErrors(const std::vector<SceneIssue>& issues)
        {
            uint32_t errors = 0;
            for(const SceneIssue& issue : issues)
            {
                errors += issue.Severity == IssueSeverity::ERROR ? 1u : 0u;
            }
            return errors;
        }
    }

    std::string_view getColliderOverlaySourceName(ColliderOverlaySource source)
    {
        switch(source)
        {
        case ColliderOverlaySource::DOCUMENT:
            return "document";
        case ColliderOverlaySource::RUN:
            return "run";
        case ColliderOverlaySource::PLAYBACK:
            return "playback";
        case ColliderOverlaySource::NONE:
            break;
        }
        return "none";
    }

    DebugLineOptions makeColliderLineOptions(const PhysicsWorld& world)
    {
        Vec3 low(0.0);
        Vec3 high(0.0);
        bool any = false;
        const uint32_t count = world.GetColliderCount();
        for(uint32_t i = 0; i < count; ++i)
        {
            const ColliderBounds bounds = world.GetColliderBounds(i);
            if(bounds.Infinite)
            {
                continue;
            }
            low = any ? glm::min(low, bounds.Min) : bounds.Min;
            high = any ? glm::max(high, bounds.Max) : bounds.Max;
            any = true;
        }
        const Vec3 center = 0.5 * (low + high);
        double radius = any ? 0.5 * glm::length(high - low) : 1.0;
        if(!(radius > 0.0) || !std::isfinite(radius))
        {
            radius = 1.0;
        }
        double reach = 0.0;
        for(uint32_t i = 0; i < count; ++i)
        {
            if(world.GetColliderBounds(i).Infinite)
            {
                Vec3 position(0.0);
                Quat rotation(1.0, 0.0, 0.0, 0.0);
                world.GetColliderPose(i, position, rotation);
                const double distance = any ? glm::length(position - center) : 0.0;
                if(std::isfinite(distance))
                {
                    reach = std::max(reach, distance);
                }
            }
        }
        DebugLineOptions options;
        options.PlaneHalfSize = 2.0 * radius + reach;
        options.ContactMarkerHalfSize = radius / 20.0;
        options.ContactNormalLength = radius / 4.0;
        options.MaxLines = MaxColliderOverlayLines;
        return options;
    }

    std::unique_ptr<PhysicsWorld> buildWorldWithoutFaults(const Scene& scene, AssetRegistry* assets, std::vector<SceneIssue>& issues, uint32_t& skipped)
    {
        issues.clear();
        skipped = 0;
        std::unique_ptr<PhysicsWorld> world = PhysicsWorld::Create(scene, assets, PhysicsLimits(), issues);
        if(world != nullptr)
        {
            return world;
        }
        //the colliders the errors name, switched off in a copy of the scene
        std::unique_ptr<Scene> copy = scene.Clone();
        if(copy == nullptr)
        {
            return nullptr;
        }
        for(const SceneIssue& issue : issues)
        {
            if(issue.Severity != IssueSeverity::ERROR)
            {
                continue;
            }
            const Entity entity = issue.Entity.IsNil() ? NullEntity : copy->FindEntity(issue.Entity);
            ColliderComponent* collider = entity != NullEntity && issue.Component == "Collider" ? copy->TryGet<ColliderComponent>(entity) : nullptr;
            if(collider == nullptr)
            {
                //an error of the world as a whole (too many colliders): leaving colliders out does not help
                skipped = 0;
                return nullptr;
            }
            if(collider->Enabled)
            {
                collider->Enabled = false;
                ++skipped;
            }
        }
        if(skipped == 0 || skipped > MaxSkippedColliders)
        {
            skipped = 0;
            return nullptr;
        }
        std::vector<SceneIssue> second;
        world = PhysicsWorld::Create(*copy, assets, PhysicsLimits(), second);
        if(world == nullptr)
        {
            skipped = 0;
        }
        return world;
    }

    bool ColliderOverlay::IsCurrent(const BuiltWorld& built, const Scene& scene, const EditorSession& session) const
    {
        return built.Valid && built.Source == &scene && built.ModelSerial == session.GetUndoStack().GetModelSerial() && built.AssetGeneration == session.GetAssets().GetGeneration();
    }

    void ColliderOverlay::Build(BuiltWorld& built, const Scene& scene, EditorSession& session)
    {
        built.World = buildWorldWithoutFaults(scene, &session.GetAssets(), built.Issues, built.Skipped);
        built.Options = built.World != nullptr ? makeColliderLineOptions(*built.World) : DebugLineOptions();
        built.Source = &scene;
        built.ModelSerial = session.GetUndoStack().GetModelSerial();
        //read after the build: loading a mesh may have dropped idle entries
        built.AssetGeneration = session.GetAssets().GetGeneration();
        built.Valid = true;
        ++mBuildCount;
    }

    const std::vector<SceneIssue>& ColliderOverlay::GetDocumentIssues(EditorSession& session)
    {
        if(!IsCurrent(mDocument, session.GetScene(), session))
        {
            Build(mDocument, session.GetScene(), session);
        }
        return mDocument.Issues;
    }

    const ColliderOverlayData& ColliderOverlay::Get(EditorSession& session, bool colliders, bool contacts, const Scene* previewScene, uint64_t previewSerial)
    {
        SimRunner& runner = session.GetSimRunner();
        Scene* playbackScene = session.GetPlaybackScene();
        const bool playback = playbackScene != nullptr && session.GetPlayback().Active;
        const bool preview = !playback && previewScene != nullptr;
        const bool run = !playback && !preview && runner.GetScene() != nullptr;

        const PhysicsWorld* world = nullptr;
        BuiltWorld* built = nullptr;
        ColliderOverlaySource source = ColliderOverlaySource::NONE;
        bool rebuilt = false;
        if(run)
        {
            world = runner.GetPhysicsWorld();
            source = ColliderOverlaySource::RUN;
            if(world != nullptr && (world != mRunWorld || runner.GetStepCount() == 0))
            {
                mRunOptions = makeColliderLineOptions(*world);
                rebuilt = true;
            }
            mRunWorld = world;
        }
        else
        {
            const Scene& scene = playback ? *playbackScene : (preview ? *previewScene : session.GetScene());
            built = (playback || preview) ? &mPlayback : &mDocument;
            if(!IsCurrent(*built, scene, session))
            {
                Build(*built, scene, session);
                rebuilt = true;
            }
            world = built->World.get();
            source = playback ? ColliderOverlaySource::PLAYBACK : ColliderOverlaySource::DOCUMENT;
            if((playback || preview) && rebuilt)
            {
                //The sizes of the lines are those of the document's world, whose bodies stand where a run starts:
                //a playback or preview then draws the plane and the markers as the document does.
                if(!IsCurrent(mDocument, session.GetScene(), session))
                {
                    Build(mDocument, session.GetScene(), session);
                }
                if(mDocument.World != nullptr)
                {
                    built->Options = mDocument.Options;
                }
            }
        }

        uint64_t key = 14695981039346656037ull;
        hashValue(key, static_cast<uint8_t>(source));
        hashValue(key, world);
        hashValue(key, colliders);
        hashValue(key, contacts);
        hashValue(key, mBuildCount);
        if(run)
        {
            hashValue(key, runner.GetStepCount());
            hashValue(key, static_cast<uint32_t>(runner.GetState()));
            hashValue(key, session.GetResults().get());
        }
        if(playback)
        {
            hashValue(key, session.GetPlayback().Sample);
            hashValue(key, session.GetResults().get());
        }
        if(preview)
        {
            hashValue(key, previewScene);
            hashValue(key, previewSerial);
        }
        if(mHasData && key == mDataKey && !rebuilt)
        {
            return mData;
        }
        mDataKey = key;
        mHasData = true;
        ++mSerial;

        mData.Source = world != nullptr && world->GetColliderCount() > 0 ? source : ColliderOverlaySource::NONE;
        mData.Colliders = world != nullptr ? world->GetColliderCount() : 0;
        mData.Skipped = built != nullptr ? built->Skipped : 0;
        mData.Contacts = 0;
        mData.Options = run ? mRunOptions : (built != nullptr ? built->Options : DebugLineOptions());
        mData.ColliderLines.clear();
        mData.ContactLines.clear();
        mData.Truncated = false;
        mData.Issues.clear();
        mData.Message.clear();
        if(built != nullptr)
        {
            mData.Issues = built->Issues;
        }

        std::string contactFailure;
        if(world != nullptr && (playback || preview) && built != nullptr && built->World != nullptr)
        {
            //the bodies where the sample or preview shown has them, and (for playback) the pairs that touch there
            const Scene& posedSource = playback ? *playbackScene : *previewScene;
            PhysicsWorld& posed = *built->World;
            const uint32_t bodies = posed.GetBodyCount();
            for(uint32_t body = 0; body < bodies; ++body)
            {
                const Entity entity = posedSource.FindEntity(posed.GetBodyId(body));
                if(entity != NullEntity)
                {
                    const Mat4 matrix = posedSource.GetWorldMatrix(entity);
                    posed.SetBodyPose(body, Vec3(matrix[3]), rotationOf(matrix));
                }
            }
            if(playback && contacts)
            {
                posed.ResetContacts();
                const std::shared_ptr<SimRecording>& results = session.GetResults();
                const uint32_t sample = session.GetPlayback().Sample;
                const double time = results != nullptr && sample < results->GetSampleCount() ? results->GetTime(sample) : 0.0;
                if(!posed.Update(sample, time))
                {
                    contactFailure = posed.GetError();
                }
            }
        }

        if(world != nullptr && colliders)
        {
            mData.Truncated = !collectColliderLines(*world, mData.Options, mData.ColliderLines);
        }
        if(world != nullptr && contacts && source != ColliderOverlaySource::DOCUMENT)
        {
            mData.Contacts = static_cast<uint32_t>(world->GetContacts().size());
            DebugLineOptions options = mData.Options;
            //the contacts are few and are what one looks for: they are not cut by the wireframes' share
            options.MaxLines = MaxColliderOverlayLines;
            collectContactLines(*world, options, mData.ContactLines);
        }

        //one line for the viewport
        const uint32_t errors = countErrors(mData.Issues);
        if(built != nullptr && built->World == nullptr && errors > 0)
        {
            std::string first;
            for(const SceneIssue& issue : mData.Issues)
            {
                if(issue.Severity == IssueSeverity::ERROR)
                {
                    first = issue.Message.substr(0, MaxMessageText);
                    break;
                }
            }
            mData.Message = "colliders are not drawn: " + first;
        }
        else if(mData.Skipped > 0)
        {
            mData.Message = std::to_string(mData.Skipped) + " of " + std::to_string(mData.Skipped + mData.Colliders) + " colliders not drawn (see the inspector)";
        }
        else if(mData.Truncated)
        {
            mData.Message = "collider wireframes cut at " + std::to_string(MaxColliderOverlayLines) + " lines";
        }
        else if(!contactFailure.empty())
        {
            mData.Message = "contacts are not drawn: " + contactFailure.substr(0, MaxMessageText);
        }
        return mData;
    }

    uint64_t ColliderOverlay::GetSerial() const
    {
        return mSerial;
    }

    uint64_t ColliderOverlay::GetBuildCount() const
    {
        return mBuildCount;
    }

    void ColliderOverlay::Clear()
    {
        mDocument = BuiltWorld();
        mPlayback = BuiltWorld();
        mRunWorld = nullptr;
        mData = ColliderOverlayData();
        mHasData = false;
        ++mSerial;
    }
}
