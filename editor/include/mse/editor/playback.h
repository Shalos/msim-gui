#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

#include "mse/analysis/signals.h"
#include "mse/scene/scene.h"
#include "mse/sim/jacobian.h"
#include "mse/sim/recording.h"

// Playback of a recording, and what is computed from a recording once and kept (the analysis library computes
// everything per request).
//
// Playback shows a copy of the document posed as one recorded sample. It never touches the document or the
// history. Between two samples it shows the earlier one: every picture is a state the solver computed (an
// interpolated pose would satisfy no constraint, and Euler parameters do not interpolate linearly).
namespace mse::editor
{
    struct PlaybackState
    {
        // Playback is what the viewport shows.
        bool Active = false;
        // The sample shown.
        uint32_t Sample = 0;
        // Advancing with the frames.
        bool Playing = false;
        // Model seconds per second of frames.
        double Speed = 1.0;
        // At the last sample go on with the first, instead of stopping.
        bool Loop = false;
        // The playback clock in model time since the first sample; the sample shown is the last one at or before it.
        double Time = 0.0;
        // Bodies of the recording that the document does not have (they are not shown).
        uint32_t MissingBodies = 0;
    };

    inline constexpr double MinPlaybackSpeed = 0.001;
    inline constexpr double MaxPlaybackSpeed = 1000.0;

    // How a recording fits a document: which of its bodies the document has, by identifier.
    struct RecordingMatch
    {
        uint32_t Bodies = 0;
        uint32_t Missing = 0;
        // Names of the first missing bodies (at most 8).
        std::vector<std::string> MissingNames;
        // The recording's model is planar where the document is, or spatial where it is.
        bool SameDimension = true;
    };

    // The ground (body 0) counts like every body.
    RecordingMatch matchRecording(const Scene& document, const SimRecording& recording);

    // Gives the entities of `scene` (a copy of `document`) the transforms of one recorded sample, as a simulation
    // run gives them to its copy: a root entity gets the recorded position and rotation as they are (a planar
    // body: x, y and the rotation by phi about Z; its z stays the document's), a child the local transform that
    // puts it there. Bodies the scene does not have are skipped; returns their number. Nothing happens for a
    // sample that does not exist.
    uint32_t poseScene(Scene& scene, const Scene& document, const SimRecording& recording, uint32_t sample);

    // The sample shown at a playback time: the last one at or before it (times are multiples of the sample period;
    // a time within 1e-9 periods below a sample counts as that sample, so that a clock that adds up frame times
    // does not lag by rounding).
    uint32_t sampleAtTime(const SimRecording& recording, double time);

    class ResultsCache;

    // The trail of a point of interest: its recorded positions (world frame) of the `count` samples that end with
    // sample `last`, oldest first; fewer at the start of the recording. Positions that are not finite are left
    // out of `trail` and reported in `gaps` as the index in `trail` before which the line is broken. Empty if the
    // point does not exist.
    void collectTrail(ResultsCache& cache, uint32_t point, uint32_t last, uint32_t count, std::vector<Vec3>& trail, std::vector<uint32_t>& gaps);

    // Virtual Jacobian signal names ("jacobian.<row>.<col>"): parsed strictly with std::from_chars (no signs, spaces,
    // trailing characters, or overflow).
    bool parseJacobianSignal(std::string_view name, uint32_t& row, uint32_t& col);
    std::string makeJacobianSignal(uint32_t row, uint32_t col);
    // Human-readable curve label for cell (row, col), e.g. "J[pin.x, crank.phi]".
    std::string makeJacobianLabel(const SimJacobianModel& model, uint32_t row, uint32_t col);

    // Virtual matrix signal names: accepts both "jacobian.<row>.<col>" and "matrix.<kind>.<row>.<col>".
    // makeMatrixSignal returns "jacobian.<row>.<col>" for SimMatrixKind::JACOBIAN and "matrix.<kind>.<row>.<col>"
    // for all other matrix kinds.
    bool parseMatrixSignal(std::string_view name, SimMatrixKind& kind, uint32_t& row, uint32_t& col);
    std::string makeMatrixSignal(SimMatrixKind kind, uint32_t row, uint32_t col);
    std::string makeMatrixLabel(const SimJacobianModel& model, SimMatrixKind kind, uint32_t row, uint32_t col);

    // One evaluated computational matrix snapshot (at a recorded sample or at the scene's initial pose), along with
    // the immediately preceding sample when available for delta computation.
    struct JacobianSnapshot
    {
        SimMatrixKind Matrix = SimMatrixKind::JACOBIAN;
        std::shared_ptr<const SimJacobianModel> Model;
        std::vector<double> Values;
        std::vector<double> PreviousValues;
        bool HasPrevious = false;
        bool FromRecording = false;
        uint32_t Sample = 0;
        double Time = 0.0;
        double DeltaTime = 0.0;
    };

    // What was computed from the session's recording: the catalogue of its signals, series by name, derived
    // series by expression, the kinematics of its points. Everything is dropped when the recording is another one
    // or has grown (a run that is being recorded), and when more than MaxCachedSeries series are held.
    class ResultsCache
    {
        public:
        static constexpr uint32_t MaxCachedSeries = 64;

        // Call before reading: makes the cache that of this recording in its present length (nullptr: empty).
        // `fallbackScene` and `sceneSerial` supply a cached Jacobian evaluator when a recording (e.g. loaded from a
        // .msimres file) has none attached.
        void Update(const std::shared_ptr<SimRecording>& recording, const Scene* fallbackScene = nullptr, uint64_t sceneSerial = 0);
        // nullptr without a recording.
        const SignalCatalogue* GetCatalogue() const;
        uint32_t GetSampleCount() const;
        // True if `name` exists in the recording's catalogue OR is a valid virtual "jacobian.<row>.<col>" signal
        // within the active recording's Jacobian dimensions.
        bool HasSignal(std::string_view name) const;
        // The values of a signal by name ("time" and virtual "jacobian.<row>.<col>" included), one per sample;
        // nullptr if there is no such signal.
        const std::vector<double>* GetSeries(const std::string& name);
        // An expression over signals (SignalCatalogue::EvaluateExpression). Returns nullptr and sets `error`.
        const std::vector<double>* GetDerived(const std::string& expression, const std::vector<std::pair<std::string, std::string>>& variables, std::string& error);
        // The kinematics of point `index` of the recording's points; nullptr if there is none.
        const PointKinematics* GetPoint(uint32_t index);
        // Cached Jacobian evaluator built from `scene` (keyed by pointer + sceneSerial). Returns nullptr and sets
        // `error` if structural prerequisites fail.
        std::shared_ptr<const SimJacobianModel> GetJacobianModel(const Scene& scene, uint64_t sceneSerial, std::string& error) const;
        // Jacobian evaluator for the active recording: prefers recording->GetJacobianModel(), otherwise uses the
        // cached scene fallback if it matches the recording. Returns nullptr if none matches.
        std::shared_ptr<const SimJacobianModel> GetRecordingJacobianModel(const Scene* scene = nullptr, uint64_t sceneSerial = 0) const;
        // Evaluates (or retrieves from a per-matrix cache) the matrix snapshot for `kind` at `requestedSample`,
        // playback sample, latest recorded sample, or initial pose. Returns false and sets `error` on failure.
        bool GetMatrixSnapshot(SimMatrixKind kind, const Scene& scene, uint64_t sceneSerial, const std::optional<uint32_t>& requestedSample, bool usePlayback, uint32_t playbackSample, JacobianSnapshot& out, std::string& error);
        // Convenience alias for GetMatrixSnapshot(SimMatrixKind::JACOBIAN, ...).
        bool GetJacobianSnapshot(const Scene& scene, uint64_t sceneSerial, const std::optional<uint32_t>& requestedSample, bool usePlayback, uint32_t playbackSample, JacobianSnapshot& out, std::string& error);
        // A number that changes whenever the content was dropped: a reader that keeps pointers compares it.
        uint64_t GetGeneration() const;
        // Number of series computed since the start (a test watches that drawing computes nothing again).
        uint64_t GetComputedCount() const;

        private:
        struct CachedJacobianSnapshot
        {
            bool Valid = false;
            const SimJacobianModel* Model = nullptr;
            const SimRecording* Recording = nullptr;
            uint32_t SampleCount = 0;
            uint32_t Sample = 0;
            bool FromRecording = false;
            const Scene* ScenePtr = nullptr;
            uint64_t SceneSerial = 0;
            JacobianSnapshot Snapshot;
        };

        void Clear();

        std::shared_ptr<SimRecording> mRecording;
        uint32_t mSamples = 0;
        std::unique_ptr<SignalCatalogue> mCatalogue;
        std::unordered_map<std::string, std::vector<double>> mSeries;  // bounded by MaxCachedSeries
        std::unordered_map<std::string, std::string> mErrors;  // of derived series; bounded with mSeries
        std::unordered_map<uint32_t, PointKinematics> mPoints;  // bounded by the recording's points
        const Scene* mFallbackScene = nullptr;
        uint64_t mFallbackSceneSerial = 0;
        mutable const Scene* mSceneJacobianScene = nullptr;
        mutable uint64_t mSceneJacobianSerial = 0;
        mutable bool mSceneJacobianBuilt = false;
        mutable std::shared_ptr<const SimJacobianModel> mSceneJacobian;
        mutable std::string mSceneJacobianError;
        std::array<CachedJacobianSnapshot, SimMatrixKindCount> mSnapshotCache;
        uint64_t mGeneration = 0;
        uint64_t mComputed = 0;
    };
}
