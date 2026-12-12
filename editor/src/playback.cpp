#include "playback.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <system_error>

#include "mse/scene/components.h"

namespace mse::editor
{
    RecordingMatch matchRecording(const Scene& document, const SimRecording& recording)
    {
        RecordingMatch match;
        const SimModelInfo& info = recording.GetInfo();
        match.Bodies = static_cast<uint32_t>(info.Bodies.size());
        match.SameDimension = info.Dimension == document.GetSettings().Dimension;
        for(const SimBodyInfo& body : info.Bodies)
        {
            if(document.FindEntity(body.Id) == NullEntity)
            {
                match.Missing++;
                if(match.MissingNames.size() < 8)
                {
                    match.MissingNames.push_back(body.Name.substr(0, 64));
                }
            }
        }
        return match;
    }

    uint32_t poseScene(Scene& scene, const Scene& document, const SimRecording& recording, uint32_t sample)
    {
        if(sample >= recording.GetSampleCount())
        {
            return 0;
        }
        const SimModelInfo& info = recording.GetInfo();
        const SimFrameLayout& layout = recording.GetLayout();
        const std::span<const double> frame = recording.GetFrame(sample);
        const bool planar = info.Dimension == ModelDimension::PLANAR;
        uint32_t missing = 0;
        for(uint32_t body = 0; body < info.Bodies.size(); ++body)
        {
            const Entity entity = scene.FindEntity(info.Bodies[body].Id);
            if(entity == NullEntity)
            {
                missing++;
                continue;
            }
            //the ground does not move: it stays where the document has it
            if(body == 0)
            {
                continue;
            }
            const double* q = frame.data() + layout.Position + static_cast<uint64_t>(body) * layout.Positions;
            Vec3 position(q[0], q[1], 0.0);
            Quat rotation(1.0, 0.0, 0.0, 0.0);
            if(planar)
            {
                //the plane a planar body moves in is where the document has it
                const Entity original = document.FindEntity(info.Bodies[body].Id);
                position.z = original != NullEntity ? document.GetWorldMatrix(original)[3].z : 0.0;
                const double half = 0.5 * q[2];
                rotation = Quat(std::cos(half), 0.0, 0.0, std::sin(half));
            }
            else
            {
                position.z = q[2];
                rotation = glm::normalize(Quat(q[3], q[4], q[5], q[6]));
            }
            TransformComponent& transform = scene.Add<TransformComponent>(entity);
            const Entity parent = scene.GetParent(entity);
            if(parent == NullEntity)
            {
                transform.Position = position;
                transform.Rotation = rotation;
                continue;
            }
            //under a parent: the local transform that puts the body there. Parents come before their children
            //in the body order (scene order), so the parent's world matrix is already this sample's
            const Mat4 parentWorld = scene.GetWorldMatrix(parent);
            transform.Position = Vec3(glm::inverse(parentWorld) * Vec4(position, 1.0));
            glm::dmat3 axes(parentWorld);
            for(int32_t column = 0; column < 3; ++column)
            {
                const double length = glm::length(axes[column]);
                if(length > 0.0)
                {
                    axes[column] /= length;
                }
            }
            transform.Rotation = glm::normalize(glm::inverse(glm::quat_cast(axes)) * rotation);
        }
        return missing;
    }

    uint32_t sampleAtTime(const SimRecording& recording, double time)
    {
        const uint32_t count = recording.GetSampleCount();
        if(count == 0)
        {
            return 0;
        }
        const double tol = 1e-9 * std::max(recording.GetSamplePeriod(), 1e-12);
        if(time + tol < recording.GetTime(0))
        {
            return 0;
        }
        uint32_t lo = 0;
        uint32_t hi = count;
        while(lo < hi)
        {
            const uint32_t mid = lo + (hi - lo) / 2u;
            if(recording.GetTime(mid) <= time + tol)
            {
                lo = mid + 1u;
            }
            else
            {
                hi = mid;
            }
        }
        return lo == 0 ? 0 : lo - 1u;
    }

    bool parseJacobianSignal(std::string_view name, uint32_t& row, uint32_t& col)
    {
        constexpr std::string_view Prefix = "jacobian.";
        if(name.size() <= Prefix.size() || name.substr(0, Prefix.size()) != Prefix)
        {
            return false;
        }
        const std::string_view rest = name.substr(Prefix.size());
        const uint64_t dot = rest.find('.');
        if(dot == std::string_view::npos || dot == 0 || dot + 1 >= rest.size())
        {
            return false;
        }
        const std::string_view rowPart = rest.substr(0, dot);
        const std::string_view colPart = rest.substr(dot + 1);
        const auto parsePart = [](std::string_view part, uint32_t& out) -> bool
        {
            for(char ch : part)
            {
                if(ch < '0' || ch > '9')
                {
                    return false;
                }
            }
            uint32_t parsed = 0;
            const auto [ptr, ec] = std::from_chars(part.data(), part.data() + part.size(), parsed);
            if(ec != std::errc{} || ptr != part.data() + part.size())
            {
                return false;
            }
            out = parsed;
            return true;
        };
        uint32_t r = 0;
        uint32_t c = 0;
        if(!parsePart(rowPart, r) || !parsePart(colPart, c))
        {
            return false;
        }
        row = r;
        col = c;
        return true;
    }

    std::string makeJacobianSignal(uint32_t row, uint32_t col)
    {
        return "jacobian." + std::to_string(row) + "." + std::to_string(col);
    }

    std::string makeJacobianLabel(const SimJacobianModel& model, uint32_t row, uint32_t col)
    {
        if(row >= model.GetRowCount() || col >= model.GetColCount())
        {
            return makeJacobianSignal(row, col);
        }
        const SimJacobianRow& r = model.GetRows()[row];
        const SimJacobianCol& c = model.GetCols()[col];
        return "J[" + r.EntityName + "." + r.Label + ", " + c.EntityName + "." + c.Label + "]";
    }

    bool parseMatrixSignal(std::string_view name, SimMatrixKind& kind, uint32_t& row, uint32_t& col)
    {
        if(parseJacobianSignal(name, row, col))
        {
            kind = SimMatrixKind::JACOBIAN;
            return true;
        }
        constexpr std::string_view Prefix = "matrix.";
        if(name.size() <= Prefix.size() || name.substr(0, Prefix.size()) != Prefix)
        {
            return false;
        }
        const std::string_view rest = name.substr(Prefix.size());
        const uint64_t dot1 = rest.find('.');
        if(dot1 == std::string_view::npos || dot1 == 0 || dot1 + 1 >= rest.size())
        {
            return false;
        }
        const std::string_view kindPart = rest.substr(0, dot1);
        SimMatrixKind parsedKind = SimMatrixKind::JACOBIAN;
        if(!parseSimMatrixKind(kindPart, parsedKind))
        {
            return false;
        }
        const std::string_view afterKind = rest.substr(dot1 + 1);
        const uint64_t dot2 = afterKind.find('.');
        if(dot2 == std::string_view::npos || dot2 == 0 || dot2 + 1 >= afterKind.size())
        {
            return false;
        }
        const std::string_view rowPart = afterKind.substr(0, dot2);
        const std::string_view colPart = afterKind.substr(dot2 + 1);
        const auto parsePart = [](std::string_view part, uint32_t& out) -> bool
        {
            for(char ch : part)
            {
                if(ch < '0' || ch > '9')
                {
                    return false;
                }
            }
            uint32_t parsed = 0;
            const auto [ptr, ec] = std::from_chars(part.data(), part.data() + part.size(), parsed);
            if(ec != std::errc{} || ptr != part.data() + part.size())
            {
                return false;
            }
            out = parsed;
            return true;
        };
        uint32_t r = 0;
        uint32_t c = 0;
        if(!parsePart(rowPart, r) || !parsePart(colPart, c))
        {
            return false;
        }
        kind = parsedKind;
        row = r;
        col = c;
        return true;
    }

    std::string makeMatrixSignal(SimMatrixKind kind, uint32_t row, uint32_t col)
    {
        if(kind == SimMatrixKind::JACOBIAN)
        {
            return makeJacobianSignal(row, col);
        }
        return "matrix." + std::string(getSimMatrixKindName(kind)) + "." + std::to_string(row) + "." + std::to_string(col);
    }

    std::string makeMatrixLabel(const SimJacobianModel& model, SimMatrixKind kind, uint32_t row, uint32_t col)
    {
        if(kind == SimMatrixKind::JACOBIAN)
        {
            return makeJacobianLabel(model, row, col);
        }
        const auto& rows = model.GetMatrixRows(kind);
        const auto& cols = model.GetMatrixCols(kind);
        if(row >= rows.size() || col >= cols.size())
        {
            return makeMatrixSignal(kind, row, col);
        }
        const SimMatrixAxisEntry& r = rows[row];
        const SimMatrixAxisEntry& c = cols[col];
        if(c.IsQuantity)
        {
            return c.Label + "[" + r.EntityName + "." + r.Label + "]";
        }
        return std::string(getSimMatrixKindShortLabel(kind)) + "[" + r.EntityName + "." + r.Label + ", " + c.EntityName + "." + c.Label + "]";
    }

    void ResultsCache::Clear()
    {
        mSeries.clear();
        mErrors.clear();
        mPoints.clear();
        mCatalogue.reset();
        for(CachedJacobianSnapshot& slot : mSnapshotCache)
        {
            slot = CachedJacobianSnapshot();
        }
        ++mGeneration;
    }

    void ResultsCache::Update(const std::shared_ptr<SimRecording>& recording, const Scene* fallbackScene, uint64_t sceneSerial)
    {
        if(fallbackScene != mFallbackScene || sceneSerial != mFallbackSceneSerial)
        {
            mFallbackScene = fallbackScene;
            mFallbackSceneSerial = sceneSerial;
            if(mRecording != nullptr && mRecording->GetJacobianModel() == nullptr)
            {
                for(auto it = mSeries.begin(); it != mSeries.end();)
                {
                    if(it->first.rfind("s:jacobian.", 0) == 0 || it->first.rfind("s:matrix.", 0) == 0)
                    {
                        it = mSeries.erase(it);
                    }
                    else
                    {
                        ++it;
                    }
                }
                for(CachedJacobianSnapshot& slot : mSnapshotCache)
                {
                    slot.Valid = false;
                }
            }
        }
        const uint32_t samples = recording != nullptr ? recording->GetSampleCount() : 0;
        if(recording == mRecording && samples == mSamples && (recording == nullptr) == (mCatalogue == nullptr))
        {
            return;
        }
        const bool another = recording != mRecording;
        mRecording = recording;
        mSamples = samples;
        for(CachedJacobianSnapshot& slot : mSnapshotCache)
        {
            slot.Valid = false;
        }
        if(another || mCatalogue == nullptr)
        {
            Clear();
            if(mRecording != nullptr)
            {
                mCatalogue = std::make_unique<SignalCatalogue>(mRecording);
            }
            return;
        }
        //the same recording, longer: the list of signals stays, the values are read again. The catalogue keeps
        //the energies of the length it computed them for, so it is made anew as well.
        mSeries.clear();
        mErrors.clear();
        mPoints.clear();
        mCatalogue = std::make_unique<SignalCatalogue>(mRecording);
        ++mGeneration;
    }

    const SignalCatalogue* ResultsCache::GetCatalogue() const
    {
        return mCatalogue.get();
    }

    uint32_t ResultsCache::GetSampleCount() const
    {
        return mSamples;
    }

    bool ResultsCache::HasSignal(std::string_view name) const
    {
        if(mCatalogue == nullptr)
        {
            return false;
        }
        if(mCatalogue->Find(name) != nullptr)
        {
            return true;
        }
        SimMatrixKind kind = SimMatrixKind::JACOBIAN;
        uint32_t row = 0;
        uint32_t col = 0;
        if(!parseMatrixSignal(name, kind, row, col))
        {
            return false;
        }
        const std::shared_ptr<const SimJacobianModel> model = GetRecordingJacobianModel();
        return model != nullptr && row < model->GetMatrixRowCount(kind) && col < model->GetMatrixColCount(kind);
    }

    const std::vector<double>* ResultsCache::GetSeries(const std::string& name)
    {
        if(mCatalogue == nullptr)
        {
            return nullptr;
        }
        const std::string key = "s:" + name;
        if(const auto found = mSeries.find(key); found != mSeries.end())
        {
            return &found->second;
        }
        const SignalInfo* signal = mCatalogue->Find(name);
        if(signal == nullptr)
        {
            SimMatrixKind kind = SimMatrixKind::JACOBIAN;
            uint32_t row = 0;
            uint32_t col = 0;
            if(!parseMatrixSignal(name, kind, row, col))
            {
                return nullptr;
            }
            const std::shared_ptr<const SimJacobianModel> model = GetRecordingJacobianModel();
            if(model == nullptr || row >= model->GetMatrixRowCount(kind) || col >= model->GetMatrixColCount(kind))
            {
                return nullptr;
            }
            if(mSeries.size() >= MaxCachedSeries)
            {
                mSeries.clear();
                mErrors.clear();
                ++mGeneration;
            }
            ++mComputed;
            std::vector<double> values;
            if(!model->EvaluateMatrixCellSeries(kind, *mRecording, row, col, values))
            {
                return nullptr;
            }
            values.resize(mSamples, std::nan(""));
            return &(mSeries[key] = std::move(values));
        }
        if(mSeries.size() >= MaxCachedSeries)
        {
            mSeries.clear();
            mErrors.clear();
            ++mGeneration;
        }
        ++mComputed;
        std::vector<double> values = signal->Name == "time" ? mCatalogue->GetTimes() : mCatalogue->GetValues(*signal);
        //a run may have recorded a step between the count and the read: every series has the cache's length
        values.resize(mSamples, std::nan(""));
        return &(mSeries[key] = std::move(values));
    }

    std::shared_ptr<const SimJacobianModel> ResultsCache::GetJacobianModel(const Scene& scene, uint64_t sceneSerial, std::string& error) const
    {
        if(!mSceneJacobianBuilt || mSceneJacobianScene != &scene || mSceneJacobianSerial != sceneSerial)
        {
            mSceneJacobianScene = &scene;
            mSceneJacobianSerial = sceneSerial;
            mSceneJacobianError.clear();
            mSceneJacobian = SimJacobianModel::Create(scene, mSceneJacobianError);
            mSceneJacobianBuilt = true;
        }
        error = mSceneJacobianError;
        return mSceneJacobian;
    }

    std::shared_ptr<const SimJacobianModel> ResultsCache::GetRecordingJacobianModel(const Scene* scene, uint64_t sceneSerial) const
    {
        if(mRecording == nullptr)
        {
            return nullptr;
        }
        if(const std::shared_ptr<const SimJacobianModel>& attached = mRecording->GetJacobianModel(); attached != nullptr)
        {
            return attached->MatchesRecording(*mRecording) ? attached : nullptr;
        }
        const Scene* targetScene = scene != nullptr ? scene : mFallbackScene;
        const uint64_t targetSerial = scene != nullptr ? sceneSerial : mFallbackSceneSerial;
        if(targetScene == nullptr)
        {
            return nullptr;
        }
        std::string ignored;
        const std::shared_ptr<const SimJacobianModel> model = GetJacobianModel(*targetScene, targetSerial, ignored);
        if(model == nullptr || !model->MatchesRecording(*mRecording))
        {
            return nullptr;
        }
        return model;
    }

    bool ResultsCache::GetMatrixSnapshot(SimMatrixKind kind, const Scene& scene, uint64_t sceneSerial, const std::optional<uint32_t>& requestedSample, bool usePlayback, uint32_t playbackSample, JacobianSnapshot& out, std::string& error)
    {
        error.clear();
        std::shared_ptr<const SimJacobianModel> model;
        bool fromRecording = false;
        uint32_t sample = 0;

        if(requestedSample.has_value())
        {
            if(mRecording == nullptr || mSamples == 0)
            {
                error = "there are no simulation results";
                return false;
            }
            if(*requestedSample >= mSamples)
            {
                error = "sample " + std::to_string(*requestedSample) + " is out of range (0 to " + std::to_string(mSamples - 1) + ")";
                return false;
            }
            model = GetRecordingJacobianModel(&scene, sceneSerial);
            if(model == nullptr)
            {
                error = "the active recording does not match the current scene's matrix structure";
                return false;
            }
            fromRecording = true;
            sample = *requestedSample;
        }
        else if(mRecording != nullptr && mSamples > 0)
        {
            model = GetRecordingJacobianModel(&scene, sceneSerial);
            if(model != nullptr)
            {
                fromRecording = true;
                sample = usePlayback ? std::min(playbackSample, mSamples - 1) : (mSamples - 1);
            }
            else
            {
                model = GetJacobianModel(scene, sceneSerial, error);
                if(model == nullptr)
                {
                    return false;
                }
                fromRecording = false;
                sample = 0;
            }
        }
        else
        {
            model = GetJacobianModel(scene, sceneSerial, error);
            if(model == nullptr)
            {
                return false;
            }
            fromRecording = false;
            sample = 0;
        }

        CachedJacobianSnapshot& slot = mSnapshotCache[static_cast<uint32_t>(kind)];
        const SimRecording* recPtr = fromRecording ? mRecording.get() : nullptr;
        const uint32_t recSamples = fromRecording ? mSamples : 0;
        const Scene* scenePtr = fromRecording ? nullptr : &scene;
        const uint64_t serialKey = fromRecording ? 0 : sceneSerial;
        if(slot.Valid && slot.Model == model.get() && slot.Recording == recPtr
           && slot.SampleCount == recSamples && slot.Sample == sample
           && slot.FromRecording == fromRecording && slot.ScenePtr == scenePtr
           && slot.SceneSerial == serialKey)
        {
            out = slot.Snapshot;
            return true;
        }

        JacobianSnapshot snap;
        snap.Matrix = kind;
        snap.Model = model;
        snap.FromRecording = fromRecording;
        snap.Sample = sample;
        if(fromRecording)
        {
            if(!model->EvaluateMatrixSample(kind, *mRecording, sample, snap.Values))
            {
                error = "failed to evaluate " + std::string(getSimMatrixKindTitle(kind)) + " at sample " + std::to_string(sample);
                return false;
            }
            snap.Time = mRecording->GetTime(sample);
            if(sample > 0 && model->EvaluateMatrixSample(kind, *mRecording, sample - 1, snap.PreviousValues))
            {
                snap.HasPrevious = true;
                snap.DeltaTime = snap.Time - mRecording->GetTime(sample - 1);
            }
        }
        else
        {
            if(!model->EvaluateMatrixInitial(kind, snap.Values))
            {
                error = "failed to evaluate " + std::string(getSimMatrixKindTitle(kind)) + " at the initial pose";
                return false;
            }
            snap.Time = 0.0;
        }

        slot.Valid = true;
        slot.Model = model.get();
        slot.Recording = recPtr;
        slot.SampleCount = recSamples;
        slot.Sample = sample;
        slot.FromRecording = fromRecording;
        slot.ScenePtr = scenePtr;
        slot.SceneSerial = serialKey;
        slot.Snapshot = snap;
        out = std::move(snap);
        return true;
    }

    bool ResultsCache::GetJacobianSnapshot(const Scene& scene, uint64_t sceneSerial, const std::optional<uint32_t>& requestedSample, bool usePlayback, uint32_t playbackSample, JacobianSnapshot& out, std::string& error)
    {
        return GetMatrixSnapshot(SimMatrixKind::JACOBIAN, scene, sceneSerial, requestedSample, usePlayback, playbackSample, out, error);
    }

    const std::vector<double>* ResultsCache::GetDerived(const std::string& expression, const std::vector<std::pair<std::string, std::string>>& variables, std::string& error)
    {
        if(mCatalogue == nullptr)
        {
            error = "there are no results";
            return nullptr;
        }
        std::string key = "e:" + expression;
        for(const std::pair<std::string, std::string>& variable : variables)
        {
            key += "\n" + variable.first + "=" + variable.second;
        }
        if(const auto failed = mErrors.find(key); failed != mErrors.end())
        {
            error = failed->second;
            return nullptr;
        }
        if(const auto found = mSeries.find(key); found != mSeries.end())
        {
            return &found->second;
        }
        if(mSeries.size() + mErrors.size() >= MaxCachedSeries)
        {
            mSeries.clear();
            mErrors.clear();
            ++mGeneration;
        }
        ++mComputed;
        std::vector<double> values;
        if(!mCatalogue->EvaluateExpression(expression, variables, values, error))
        {
            mErrors[key] = error;
            return nullptr;
        }
        values.resize(mSamples, std::nan(""));
        return &(mSeries[key] = std::move(values));
    }

    const PointKinematics* ResultsCache::GetPoint(uint32_t index)
    {
        if(mRecording == nullptr || index >= mRecording->GetInfo().Points.size())
        {
            return nullptr;
        }
        if(const auto found = mPoints.find(index); found != mPoints.end())
        {
            return &found->second;
        }
        const SimPointInfo& point = mRecording->GetInfo().Points[index];
        PointKinematics kinematics;
        if(!evaluatePoint(*mRecording, point.Body, point.Position, kinematics))
        {
            return nullptr;
        }
        ++mComputed;
        return &(mPoints[index] = std::move(kinematics));
    }

    uint64_t ResultsCache::GetGeneration() const
    {
        return mGeneration;
    }

    uint64_t ResultsCache::GetComputedCount() const
    {
        return mComputed;
    }

    void collectTrail(ResultsCache& cache, uint32_t point, uint32_t last, uint32_t count, std::vector<Vec3>& trail, std::vector<uint32_t>& gaps)
    {
        trail.clear();
        gaps.clear();
        const PointKinematics* kinematics = cache.GetPoint(point);
        const uint32_t samples = cache.GetSampleCount();
        if(kinematics == nullptr || samples == 0 || count == 0 || kinematics->Position[0].size() < samples)
        {
            return;
        }
        const uint32_t end = std::min(last, samples - 1);
        const uint32_t length = std::min(count, end + 1);
        for(uint32_t sample = end + 1 - length; sample <= end; ++sample)
        {
            const Vec3 position(kinematics->Position[0][sample], kinematics->Position[1][sample], kinematics->Position[2][sample]);
            if(!std::isfinite(position.x) || !std::isfinite(position.y) || !std::isfinite(position.z))
            {
                gaps.push_back(static_cast<uint32_t>(trail.size()));
                continue;
            }
            trail.push_back(position);
        }
    }
}
