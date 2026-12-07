#include "commandsets.h"

#include <algorithm>
#include <cmath>
#include <optional>

#include "mse/editor/playback.h"

// The commands of playback (playback.*): the session's results shown sample by sample on a copy of the document.
// None of them changes the document or its history. docs/architecture.md has the table of the states (idle,
// paused, running, finished, failed, playback) and what each command does in each.
namespace mse::editor
{
    namespace
    {
        Json example(std::string_view text)
        {
            std::string error;
            std::optional<Json> json = parseJson(text, error);
            return json ? *json : Json(nullptr);
        }

        void writeStatus(const EditorSession& session, Json& result)
        {
            const PlaybackState& playback = session.GetPlayback();
            const std::shared_ptr<SimRecording>& results = session.GetResults();
            const uint32_t samples = results != nullptr ? results->GetSampleCount() : 0;
            const SimState run = session.GetSimRunner().GetState();
            result["state"] = playback.Active ? std::string("playback") : std::string(getSimStateName(run));
            result["active"] = playback.Active;
            result["playing"] = playback.Playing;
            result["sample"] = playback.Sample;
            result["samples"] = samples;
            result["time"] = playback.Active && playback.Sample < samples ? Json(results->GetTime(playback.Sample)) : Json(nullptr);
            result["sample_period"] = results != nullptr ? Json(results->GetSamplePeriod()) : Json(nullptr);
            result["speed"] = playback.Speed;
            result["loop"] = playback.Loop;
            result["missing_bodies"] = playback.MissingBodies;
            result["stale"] = session.AreResultsStale();
            result["from_file"] = session.AreResultsFromFile();
        }

        // Shows a sample: poses the playback's copy of the document, which is made if playback was not active.
        // Fails if there is nothing to play or a run is in progress.
        bool showSample(CommandContext& context, uint32_t sample, bool setClock)
        {
            EditorSession& session = context.GetSession();
            const std::shared_ptr<SimRecording>& results = session.GetResults();
            if(results == nullptr || results->GetSampleCount() == 0)
            {
                return context.FailCode(ErrorNoResults, "there are no results to play back: run a simulation (sim.start, sim.run) or load results (results.load)");
            }
            const SimState run = session.GetSimRunner().GetState();
            if(run == SimState::RUNNING || run == SimState::PAUSED)
            {
                return context.Fail("a run is in progress and the viewport shows it: let it finish or sim.stop before playing back");
            }
            PlaybackState& playback = session.GetPlayback();
            if(!playback.Active || session.GetPlaybackScene() == nullptr)
            {
                const RecordingMatch match = matchRecording(session.GetScene(), *results);
                if(match.Missing == match.Bodies || !match.SameDimension)
                {
                    return context.Fail(!match.SameDimension ? "the results do not belong to this document: one model is planar, the other spatial" : "the results do not belong to this document: none of their " + std::to_string(match.Bodies) + " bodies is an entity of it");
                }
                session.SetPlaybackScene(session.GetScene().Clone());
                playback.Active = true;
                playback.Playing = false;
            }
            playback.Sample = std::min(sample, results->GetSampleCount() - 1);
            if(setClock)
            {
                playback.Time = results->GetTime(playback.Sample) - results->GetTime(0);
            }
            playback.MissingBodies = poseScene(*session.GetPlaybackScene(), session.GetScene(), *results, playback.Sample);
            session.GetUi().States.PreviewInViewport = false;
            session.NoteChange();
            return true;
        }

        // The sample a command names by "sample" or by "time" (the last sample at or before it); `fallback` if
        // neither is given.
        bool readSample(CommandContext& context, uint32_t fallback, uint32_t& sample)
        {
            const std::shared_ptr<SimRecording>& results = context.GetSession().GetResults();
            sample = fallback;
            if(context.Find("sample") != nullptr)
            {
                const int64_t given = context.GetInteger("sample");
                if(given < 0 || (results != nullptr && given >= static_cast<int64_t>(results->GetSampleCount())))
                {
                    return context.FailParam("sample", "there is no such sample: the results have " + std::to_string(results != nullptr ? results->GetSampleCount() : 0));
                }
                sample = static_cast<uint32_t>(given);
            }
            else if(context.Find("time") != nullptr)
            {
                const double time = context.GetNumber("time");
                if(!std::isfinite(time))
                {
                    return context.FailParam("time", "expected a time");
                }
                sample = results != nullptr && results->GetSampleCount() > 0 ? sampleAtTime(*results, time - results->GetTime(0)) : 0;
            }
            return true;
        }

        bool playbackStart(CommandContext& context)
        {
            uint32_t sample = 0;
            if(!readSample(context, context.GetSession().GetPlayback().Active ? context.GetSession().GetPlayback().Sample : 0, sample) || !showSample(context, sample, true))
            {
                return false;
            }
            writeStatus(context.GetSession(), context.Result());
            return true;
        }

        bool playbackSeek(CommandContext& context)
        {
            if(context.Find("sample") == nullptr && context.Find("time") == nullptr)
            {
                return context.FailParam("sample", "give the sample or the time");
            }
            uint32_t sample = 0;
            if(!readSample(context, 0, sample) || !showSample(context, sample, true))
            {
                return false;
            }
            writeStatus(context.GetSession(), context.Result());
            return true;
        }

        bool playbackStep(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            const int64_t by = context.GetInteger("samples", 1);
            const std::shared_ptr<SimRecording>& results = session.GetResults();
            const int64_t count = results != nullptr ? static_cast<int64_t>(results->GetSampleCount()) : 0;
            const int64_t from = session.GetPlayback().Active ? static_cast<int64_t>(session.GetPlayback().Sample) : 0;
            //a step ends at the first or the last sample; stepping pauses
            const int64_t target = std::clamp(from + std::clamp<int64_t>(by, -count, count), int64_t(0), std::max<int64_t>(count - 1, 0));
            if(!showSample(context, static_cast<uint32_t>(target), true))
            {
                return false;
            }
            session.GetPlayback().Playing = false;
            writeStatus(session, context.Result());
            return true;
        }

        bool readSettings(CommandContext& context, PlaybackState& playback)
        {
            if(context.Find("speed") != nullptr)
            {
                const double speed = context.GetNumber("speed");
                if(!(speed >= MinPlaybackSpeed) || !(speed <= MaxPlaybackSpeed))
                {
                    return context.FailParam("speed", "expected a number from 0.001 to 1000");
                }
                playback.Speed = speed;
            }
            if(const Json* loop = context.Find("loop"))
            {
                jsonToBool(*loop, playback.Loop);
            }
            return true;
        }

        bool playbackPlay(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            PlaybackState settings = session.GetPlayback();
            if(!readSettings(context, settings))
            {
                return false;
            }
            const std::shared_ptr<SimRecording>& results = session.GetResults();
            uint32_t sample = session.GetPlayback().Active ? session.GetPlayback().Sample : 0;
            //at the end, play starts over
            if(results != nullptr && results->GetSampleCount() > 0 && sample >= results->GetSampleCount() - 1)
            {
                sample = 0;
            }
            if(!showSample(context, sample, true))
            {
                return false;
            }
            PlaybackState& playback = session.GetPlayback();
            playback.Speed = settings.Speed;
            playback.Loop = settings.Loop;
            //a recording of one sample has nothing to play
            playback.Playing = results->GetSampleCount() > 1;
            writeStatus(session, context.Result());
            return true;
        }

        bool requirePlayback(CommandContext& context)
        {
            if(!context.GetSession().GetPlayback().Active)
            {
                return context.Fail("no playback is active: playback.start, playback.seek or playback.play begins one");
            }
            return true;
        }

        bool playbackPause(CommandContext& context)
        {
            if(!requirePlayback(context))
            {
                return false;
            }
            context.GetSession().GetPlayback().Playing = false;
            writeStatus(context.GetSession(), context.Result());
            return true;
        }

        bool playbackSet(CommandContext& context)
        {
            PlaybackState settings = context.GetSession().GetPlayback();
            if(!readSettings(context, settings))
            {
                return false;
            }
            context.GetSession().GetPlayback().Speed = settings.Speed;
            context.GetSession().GetPlayback().Loop = settings.Loop;
            writeStatus(context.GetSession(), context.Result());
            return true;
        }

        bool playbackAdvance(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            if(!requirePlayback(context))
            {
                return false;
            }
            const double seconds = context.GetNumber("seconds");
            if(!(seconds >= 0.0) || !(seconds <= 3600.0))
            {
                return context.FailParam("seconds", "expected a time from 0 to 3600 seconds");
            }
            PlaybackState& playback = session.GetPlayback();
            const std::shared_ptr<SimRecording>& results = session.GetResults();
            if(playback.Playing && results != nullptr && results->GetSampleCount() > 1)
            {
                const uint32_t count = results->GetSampleCount();
                const double period = results->GetSamplePeriod();
                //the whole recording takes count periods when it loops: the last sample shows for one period too
                const double cycle = period * static_cast<double>(count);
                double time = playback.Time + seconds * playback.Speed;
                if(playback.Loop && cycle > 0.0)
                {
                    time = std::fmod(time, cycle);
                }
                else if(time >= period * static_cast<double>(count - 1))
                {
                    time = period * static_cast<double>(count - 1);
                    playback.Playing = false;
                }
                playback.Time = time;
                const uint32_t sample = sampleAtTime(*results, time);
                if(sample != playback.Sample)
                {
                    const bool playing = playback.Playing;
                    if(!showSample(context, sample, false))
                    {
                        return false;
                    }
                    playback.Playing = playing;
                }
            }
            writeStatus(session, context.Result());
            return true;
        }

        bool playbackStop(CommandContext& context)
        {
            EditorSession& session = context.GetSession();
            context.Result()["stopped"] = session.GetPlayback().Active;
            if(session.GetPlayback().Active)
            {
                session.EndPlayback();
                session.NoteChange();
            }
            return true;
        }

        bool playbackStatus(CommandContext& context)
        {
            writeStatus(context.GetSession(), context.Result());
            return true;
        }
    }

    void registerPlaybackCommands(CommandRegistry& registry)
    {
        const Json status = objectSchema({{"state", enumSchema({"idle", "paused", "running", "finished", "failed", "playback"}, "What the session's simulation is doing: the run's state, or playback while one is active.")},
                                          {"active", booleanSchema("Whether the viewport shows a playback.")},
                                          {"playing", booleanSchema("Whether the playback advances with the frames.")},
                                          {"sample", integerSchema("The sample shown (0 while no playback is active).")},
                                          {"samples", integerSchema("Number of samples of the results.")},
                                          {"time", anySchema("The time of the sample shown; null while no playback is active.")},
                                          {"sample_period", anySchema("Time between two samples; null without results.")},
                                          {"speed", numberSchema("Model seconds per second of frames.")},
                                          {"loop", booleanSchema("Whether playing goes on with the first sample after the last.")},
                                          {"missing_bodies", integerSchema("Bodies of the results that the document does not have; they are not shown.")},
                                          {"stale", booleanSchema("True if the document was changed after the run that recorded the results started.")},
                                          {"from_file", booleanSchema("True if the results were loaded from a file.")}});
        const Json sampleParam = integerSchema("The sample, from 0.");
        const Json timeParam = numberSchema("A time: the last sample at or before it is meant.");
        const Json speedParam = numberSchema("Model seconds per second of frames, from 0.001 to 1000.");
        const Json loopParam = booleanSchema("Go on with the first sample after the last.");
        registry.Register({"playback.start",
                           "Begins a playback of the results: the viewport shows a copy of the document posed as a recorded sample (the first unless one is given), never the document itself. Refused without results, while a run is running or paused, and for results of which no body is an entity of the document.",
                           objectSchema({{"sample", sampleParam, false}, {"time", timeParam, false}}),
                           status,
                           CommandEffect::SESSION,
                           example("{}"),
                           playbackStart});
        registry.Register({"playback.seek",
                           "Shows a sample of the results, given by its index or by a time; begins a playback if none is active. The transforms shown are exactly the recorded ones.",
                           objectSchema({{"sample", sampleParam, false}, {"time", timeParam, false}}),
                           status,
                           CommandEffect::SESSION,
                           example(R"({"sample": 200})"),
                           playbackSeek});
        registry.Register({"playback.step",
                           "Goes a number of samples forward or back (it stops at the first and the last) and pauses; begins a playback if none is active.",
                           objectSchema({{"samples", integerSchema("How many samples: positive forward, negative back; 1 if not given."), false}}),
                           status,
                           CommandEffect::SESSION,
                           example(R"({"samples": 5})"),
                           playbackStep});
        registry.Register({"playback.play",
                           "Plays the results: with every frame the playback clock advances by the frame's time times the speed, and the last sample at or before it is shown. At the last sample it stops, or goes on with the first if it loops. From the last sample it starts over. Begins a playback if none is active.",
                           objectSchema({{"speed", speedParam, false}, {"loop", loopParam, false}}),
                           status,
                           CommandEffect::SESSION,
                           example(R"({"speed": 2.0, "loop": true})"),
                           playbackPlay});
        registry.Register({"playback.pause", "Stops the playback's clock; the sample stays shown.", objectSchema({}), status, CommandEffect::SESSION, example("{}"), playbackPause});
        registry.Register({"playback.set", "Sets the speed and whether the playback loops, without starting or stopping anything.", objectSchema({{"speed", speedParam, false}, {"loop", loopParam, false}}), status, CommandEffect::SESSION, example(R"({"speed": 0.5})"), playbackSet});
        registry.Register({"playback.advance",
                           "Advances a playing playback by a time of frames (the user interface executes it once per frame, with 1/60 s in a headless program).",
                           objectSchema({{"seconds", numberSchema("Frame time in seconds.")}}),
                           status,
                           CommandEffect::SESSION,
                           example(R"({"seconds": 0.05})"),
                           playbackAdvance});
        registry.Register({"playback.stop", "Ends the playback: the viewport shows the document again (or the run's last state, if a finished run is still there).", objectSchema({}), objectSchema({{"stopped", booleanSchema("False if no playback was active.")}}), CommandEffect::SESSION, example("{}"), playbackStop});
        registry.Register({"playback.status", "Returns the state of the playback and of the results it plays.", objectSchema({}), status, CommandEffect::READ_ONLY, example("{}"), playbackStatus});
    }
}
