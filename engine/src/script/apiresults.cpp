#include <string>

#include "mse/analysis/signals.h"
#include "mse/sim/recording.h"

#include "binding.h"
#include "luastate.h"
#include "runstate.h"

// The results group of the script API: the recording of the environment - in a run the run's recording so far, in
// the editor context the session's results - read through the signal catalogue, which the host keeps per recording.
namespace mse
{
    namespace
    {
        using T = ScriptValueType;

        bool getRecording(ScriptCall& call, std::shared_ptr<SimRecording>& recording)
        {
            recording = call.GetEnvironment().Results;
            if(recording == nullptr)
            {
                return call.Fail("{}: there are no results", call.GetFunction().Name);
            }
            return true;
        }

        // The signal of the name argument 0, with a catalogue that is current for it. False after Fail.
        bool findSignal(ScriptCall& call, const std::shared_ptr<SimRecording>& recording, const SignalCatalogue*& catalogue, const SignalInfo*& signal)
        {
            catalogue = &getScriptCatalogue(call.GetHost(), recording, false);
            signal = catalogue->Find(call.GetString(0));
            if(signal != nullptr && signal->Source == SignalSource::ENERGY)
            {
                // the energy is computed once per catalogue: one of the recording as it is now
                catalogue = &getScriptCatalogue(call.GetHost(), recording, true);
                signal = catalogue->Find(call.GetString(0));
            }
            if(signal == nullptr)
            {
                return call.Fail("{}: there is no signal '{}'; results.names lists them", call.GetFunction().Name, call.GetString(0).substr(0, 128));
            }
            return true;
        }

        bool runResultsCount(ScriptCall& call)
        {
            std::shared_ptr<SimRecording> recording;
            if(!getRecording(call, recording))
            {
                return false;
            }
            call.ReturnInteger(recording->GetSampleCount());
            return true;
        }

        bool runResultsNames(ScriptCall& call)
        {
            std::shared_ptr<SimRecording> recording;
            if(!getRecording(call, recording))
            {
                return false;
            }
            const std::vector<SignalInfo>& signals = getScriptCatalogue(call.GetHost(), recording, false).GetSignals();
            if(signals.size() > MaxScriptListValues)
            {
                return call.Fail("results.names: more than {} signals", MaxScriptListValues);
            }
            chargeScriptInstructions(call.GetHost(), signals.size());
            std::vector<std::string>& names = call.ReturnStringArray();
            names.reserve(signals.size());
            for(const SignalInfo& signal : signals)
            {
                names.push_back(signal.Name);
            }
            return true;
        }

        bool runResultsTimes(ScriptCall& call)
        {
            std::shared_ptr<SimRecording> recording;
            if(!getRecording(call, recording))
            {
                return false;
            }
            const uint32_t count = recording->GetSampleCount();
            if(count > MaxScriptSeriesValues)
            {
                return call.Fail("results.times: the results have {} samples, more than the {} one array holds; read single values with results.value(\"time\", sample)", count, MaxScriptSeriesValues);
            }
            chargeScriptInstructions(call.GetHost(), count);
            std::vector<double>& times = call.ReturnNumberArray();
            times.reserve(count);
            for(uint32_t sample = 0; sample < count; sample++)
            {
                times.push_back(recording->GetTime(sample));
            }
            return true;
        }

        bool runResultsSignal(ScriptCall& call)
        {
            std::shared_ptr<SimRecording> recording;
            const SignalCatalogue* catalogue = nullptr;
            const SignalInfo* signal = nullptr;
            if(!getRecording(call, recording) || !findSignal(call, recording, catalogue, signal))
            {
                return false;
            }
            const uint32_t count = recording->GetSampleCount();
            if(count > MaxScriptSeriesValues)
            {
                return call.Fail("results.signal: the results have {} samples, more than the {} one array holds; read single values with results.value", count, MaxScriptSeriesValues);
            }
            chargeScriptInstructions(call.GetHost(), count);
            call.ReturnNumberArray() = catalogue->GetValues(*signal);
            return true;
        }

        bool runResultsValue(ScriptCall& call)
        {
            std::shared_ptr<SimRecording> recording;
            const SignalCatalogue* catalogue = nullptr;
            const SignalInfo* signal = nullptr;
            if(!getRecording(call, recording) || !findSignal(call, recording, catalogue, signal))
            {
                return false;
            }
            const uint32_t count = recording->GetSampleCount();
            const int64_t sample = call.GetInteger(1);
            if(sample < 1 || sample > count)
            {
                return call.Fail("results.value: sample {} does not exist (the results have samples 1 ... {})", sample, count);
            }
            const uint32_t index = static_cast<uint32_t>(sample - 1);
            if(signal->Source == SignalSource::FRAME || signal->Source == SignalSource::NEGATED_FRAME)
            {
                const double value = recording->GetValue(index, signal->Index);
                call.ReturnNumber(signal->Source == SignalSource::NEGATED_FRAME ? -value : value);
                return true;
            }
            // a computed signal: its whole series, kept until another signal or a longer recording is asked for
            ScriptResultsCache& cache = getScriptResultsCache(call.GetHost());
            if(cache.SeriesName != signal->Name || cache.SeriesSamples != count || cache.Series.size() != count)
            {
                chargeScriptInstructions(call.GetHost(), count);
                cache.Series = catalogue->GetValues(*signal);
                cache.SeriesName = signal->Name;
                cache.SeriesSamples = count;
            }
            if(index >= cache.Series.size())
            {
                return call.Fail("results.value: the signal has no sample {}", sample);
            }
            call.ReturnNumber(cache.Series[index]);
            return true;
        }

        bool runResultsContacts(ScriptCall& call)
        {
            std::shared_ptr<SimRecording> recording;
            if(!getRecording(call, recording))
            {
                return false;
            }
            const ContactLog& log = recording->GetContactLog();
            const std::span<const ContactEvent> events = log.GetEvents();
            const std::span<const ContactLogCollider> colliders = log.GetColliders();
            if(events.size() > MaxScriptListValues)
            {
                return call.Fail("results.contacts: the results have {} contact events, more than the {} one list holds", events.size(), MaxScriptListValues);
            }
            chargeScriptInstructions(call.GetHost(), events.size() * 4);
            constexpr uint32_t FieldsPerEvent = 10;
            std::vector<ScriptRecordField>& fields = call.ReturnRecordList(FieldsPerEvent);
            fields.reserve(events.size() * FieldsPerEvent);
            for(const ContactEvent& event : events)
            {
                fields.push_back(scriptRecordText("phase", event.Phase == ContactPhase::BEGIN ? "begin" : (event.Phase == ContactPhase::END ? "end" : "persist")));
                fields.push_back(scriptRecordEntity("a", event.ColliderA < colliders.size() ? colliders[event.ColliderA].Entity : Uuid()));
                fields.push_back(scriptRecordEntity("b", event.ColliderB < colliders.size() ? colliders[event.ColliderB].Entity : Uuid()));
                fields.push_back(scriptRecordNumber("time", event.Time));
                fields.push_back(scriptRecordInteger("step", static_cast<int64_t>(event.Step)));
                fields.push_back(scriptRecordVec3("position", event.Position));
                fields.push_back(scriptRecordVec3("normal", event.Normal));
                fields.push_back(scriptRecordNumber("depth", event.Depth));
                fields.push_back(scriptRecordNumber("max_depth", event.MaxDepth));
                fields.push_back(scriptRecordNumber("approach_speed", event.ApproachSpeed));
            }
            return true;
        }
    }

    void registerScriptResultsApi(std::vector<ScriptApiFunction>& api)
    {
        api.push_back({.Name = "results.count",
                       .Doc = "The number of recorded samples. In a run the results are the run's recording so far: during the callbacks of a state that state is not yet recorded, so at step n of a run that records every step there are n samples. In the editor context they are the session's results. Every function of `results` raises `there are no results` without them.",
                       .Params = {},
                       .Returns = {{"count", T::INTEGER, "samples"}},
                       .Example = "print(results.count(), \"samples\")",
                       .Contexts = ScriptEverywhere,
                       .Run = runResultsCount});
        api.push_back({.Name = "results.names",
                       .Doc = "The names of all signals of the results, in model order (docs/results-format.md describes them).",
                       .Params = {},
                       .Returns = {{"names", T::TABLE, "an array of strings"}},
                       .Example = "for _, name in ipairs(results.names()) do\n    if name:find(\"energy\", 1, true) then print(name) end\nend",
                       .Contexts = ScriptEverywhere,
                       .Run = runResultsNames});
        api.push_back({.Name = "results.times",
                       .Doc = "The times of the samples. At most 1000000 values: longer results are an error (read single values with `results.value(\"time\", sample)`).",
                       .Params = {},
                       .Returns = {{"times", T::TABLE, "an array of numbers"}},
                       .Example = "local times = results.times()\nprint(times[1], times[#times])",
                       .Contexts = ScriptEverywhere,
                       .Run = runResultsTimes});
        api.push_back({.Name = "results.signal",
                       .Doc = "All values of a signal, one per sample; a sample whose results could not be evaluated is nan. At most 1000000 values: for longer results use `results.value`. An object may be named by its identifier where its name is not unique.",
                       .Params = {{"name", T::STRING, "the signal's name"}},
                       .Returns = {{"values", T::TABLE, "an array of numbers"}},
                       .Example = "local kinetic = results.signal(\"system.energy.kinetic\")\nprint(#kinetic)",
                       .Contexts = ScriptEverywhere,
                       .Run = runResultsSignal});
        api.push_back({.Name = "results.value",
                       .Doc = "One value of a signal. Sample 1 is the start state.",
                       .Params = {{"name", T::STRING, "the signal's name"}, {"sample", T::INTEGER, "1 ... `results.count()`"}},
                       .Returns = {{"value", T::NUMBER, "the value"}},
                       .Example = "print(results.value(\"time\", results.count()))",
                       .Contexts = ScriptEverywhere,
                       .Run = runResultsValue});
        api.push_back({.Name = "results.contacts",
                       .Doc = "The contact events of the results: the begin and the end of every contact, in the order of the steps. Each is a table with `phase` (`\"begin\"` or `\"end\"`), `a` and `b` (the entities of the two colliders), `time`, `step`, `position` and `normal` (Vec3; the normal points from a to b), `depth`, `max_depth` and `approach_speed`. At most 100000 events: more are an error.",
                       .Params = {},
                       .Returns = {{"events", T::TABLE, "an array of tables"}},
                       .Example = "for _, event in ipairs(results.contacts()) do\n    print(event.phase, event.a:name(), event.b:name(), event.time)\nend",
                       .Contexts = ScriptEverywhere,
                       .Run = runResultsContacts});
    }
}
