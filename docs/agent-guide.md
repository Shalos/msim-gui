# Guide for agents that drive the editor

This is the reference behind the skill `skills/mse-build-simulation`: how a program or a language model talks to
`msim-editor`, what it can rely on and what it is held to. The editor serves this text itself
(`msimctl docs docs/agent-guide`, command `agent.read_document`, resource `msim://docs/agent-guide`).

Everything the editor does is a command (`docs/commands.md`; `agent.describe_commands` is the compact index). The
transports below carry the same commands to the same registry; the user interface and Lua scripts use it too.

## Transports

| Start | Protocol | Ends when |
|---|---|---|
| `msim-editor --headless --stdio` | JSON-RPC 2.0, one message per line, on standard input and output | the input ends, or `app.quit` |
| `msim-editor --headless --listen PATH` (`msimctl serve`) | the same on a Unix domain socket; up to 8 clients | `app.quit` (`msimctl stop`), SIGINT, SIGTERM |
| `msim-editor --headless --mcp` | Model Context Protocol 2025-06-18 on standard input and output | the input ends, or `app.quit` |
| any of them without `--headless` | the same, with the window open; requests run between its frames | the window is closed, or `app.quit` |

`--listen` can be combined with `--stdio` or `--mcp`. The log goes to standard error, never to standard output.
`--uuid-seed N` makes entity identifiers, and so saved files, repeatable. `--sandbox-dir DIR` refuses every file a
command names outside `DIR`, and every file a scene names (see the last section); no transport implies it, `--mcp`
included.

A request is `{"jsonrpc": "2.0", "id": 1, "method": "<command>", "params": {...}}`; the response has the same `id`
and either `"result"` or `"error"`. A request without `id` is a notification: executed, never answered. A JSON array
of up to 1000 requests is a batch, executed in order and answered with one array. A line may be 16 MiB long; a longer
one is answered with `message_too_large` and not executed.

**The socket.** `PATH` is a file with mode 0600 in a directory that must belong to you and must not be writable by
group or others (0700 or 0755); `default` is `$XDG_RUNTIME_DIR/msim-editor/editor.sock`, in a directory of mode 0700.
There is no network listener. What a client can
rely on: its requests are executed in the order it sent them; requests of all clients are executed one at a time, in
the order the editor read them complete, and a batch as a whole; all clients work on the one document - there is no
isolation between them; a request that was sent in full is executed even if the client leaves before the answer.
The socket takes at most 8 clients at a time: a ninth gets one error line (-32001, `data.code`
`too_many_clients`) and is closed; `msimctl` prints that error and ends with status 1, also when its request could
no longer be sent. While the editor executes a command it accepts no connection, so a new client waits in the
socket's queue until the command is done. A socket client that does not read its answers is dropped once more than
64 MiB of them wait for it.

**The standard streams** (`--stdio`, `--mcp`) are one client that cannot be dropped: while more than 64 MiB of its
answers wait unread (`TransportLimits::MaxOutputBytes`, `editor/include/mse/editor/transport.h`, applied in
`editor/src/transport.cpp`), the editor reads no further request from it and executes none of its waiting ones -
the client is not answered beyond that bound until it reads. Clients of the socket are served meanwhile. Read the
answers as they come.

**`msimctl`** is the client for shells and scripts: `call`, `list`, `describe`, `batch`, `describe-scene`,
`describe-results`, `screenshot`, `wait-for-run`, `events`, `docs`, `serve`, `wait-ready`, `stop`
(`msimctl --help`). Exit status 0 ok, 1 the editor answered with an error, 2 wrong command line, 3 no connection,
4 timeout. `--timeout SECONDS` (default 60) is counted from the program's start and bounds everything it waits
for: the connect - an editor busy with another client's command does not accept, and msimctl waits at most until
the timeout, then prints `the editor on the socket '<path>' accepted no connection within <s> s` and ends with
status 4 -, the answer, `wait-for-run`, `wait-ready` and `events --follow`.

**Model Context Protocol.** `initialize`, `ping`, `tools/list`, `tools/call`, `resources/list`, `resources/read`.
The tools are a compact set: `list_commands`, `describe_command`, `call` (any command), `batch` (up to 200 commands
in one call), `describe_scene`, `describe_results`, `screenshot` (returns image content), `run_script`, and the
most used commands under their own names (`template_new`, `entity_create`, `entity_destroy`, `field_set`,
`settings_set`, `sim_validate`, `sim_run`, `file_open`, `file_save`, `events_poll`). `--mcp-all-tools` lists every
command as a tool instead. A command that fails is a tool result with `isError: true` whose `structuredContent`
has `code`, `path`, `expected`, `given` and `message`. Resources: `msim://scene` (the model file's text as it would
be saved now) and the documents this program serves (`msim://docs/commands`, `msim://docs/components`,
`msim://docs/lua-api`, `msim://docs/agent-guide`, `msim://skills/mse-build-simulation/SKILL.md` and its examples).

## Commands made for agents

| Command | Use |
|---|---|
| `agent.describe_scene` | the model in one bounded answer, as text and JSON: read it instead of listing entities one by one |
| `agent.describe_commands` | the index of commands by group; one group with parameters; one command in full |
| `agent.describe_results` | per signal start, end, minimum, maximum with their times; energy and its drift; the run's state |
| `agent.screenshot` | a picture as a file or inside the answer (base64 PNG, at most 4 MiB), smaller on request |
| `agent.read_document` | the documents the program serves |
| `events.poll` | what happened since an event number: log lines, run state changes, script errors, document changes |
| `sim.wait` | a bounded wait until the run stands still |

Answers are bounded. Lists are cut at a stated number (`max_items`, `max_signals`, `max_points`, `max`) and say so
(`truncated`, `counts`, `stride`, `more`); ask for a part rather than for everything.

## Waiting

Nothing waits without a bound. `sim.run` takes at most `max_steps` steps and `max_seconds` of computing and reports
`budget_reached`; send it again to continue. `sim.wait` waits until the run is finished, failed or paused, at most
`max_seconds` (60): without a window it moves the run itself, with a window it lets frames pass while the run
plays. `ui.frames` draws a stated number of frames. (What the user interface shows is no model state: `ui.inspect`
chooses Properties' page - the settings, the solver, the parameters or one parameter - and `ui.get` reports it as
`inspected`; the next selecting command returns Properties to the selected entities.) `msimctl wait-for-run --timeout N` repeats `sim.wait` until the
run has finished or N seconds have passed.

## Events

The editor keeps the newest 4096 events, numbered from 1, and sends nothing on its own. `events.poll {"after": n}`
returns the events above `n` (at most `max`), `next` to pass as `after` the next time, `more` if events are left,
and `dropped` - how many events above `n` were already gone. Kinds: `log` (`level`, `category`, `message` - also
what a script prints), `run` (`state`, `previous`, `time`, `steps`, `failure`), `script_error` (`source`,
`error_kind`, `script`, `entity_name`, `function`, `file`, `line`, `message`), `document` (`path`, `modified`,
`entities`, `content_changed`, `file_changed`). Events are observed after each command: a state that came and went
inside one command shows as its outcome.

## Errors

Every error has `data.code` from a fixed table (`docs/commands.md`, "Errors"), `data.command`, and for a parameter
at fault `data.path`, `data.expected` and `data.given`. A failed command changes nothing. Act on the code, show the
message.

## Pictures

`agent.screenshot` (`msimctl screenshot <target> <file>`) with target `frame`, `viewport`, `plot1` ... `plot4` or
an item's name. Pictures need a graphics device; a software rasterizer is enough, and a headless editor creates
the device only when the first picture is asked for. Pictures are for seeing whether a model looks as intended.
Numbers come from `agent.describe_results`, `analysis.signal`, `plot.data`, `results.export_csv`.

## What an agent can do to the machine

An agent on a transport acts with the rights of the user who started the editor, through the commands only:

- **write files**: `file.save`, `file.compile`, `results.save`, `results.export_csv`, `plot.export_csv`,
  `plot.export_png`, `points.export_csv`, `ui.screenshot`, `render.screenshot`, `agent.screenshot`, `export.pack`,
  `export.runtime` (a program file of mode 0755, which no command starts); the preferences directory if the editor
  has one (`ui.save_preferences`). A file is written to a new temporary file beside it and then renamed over it;
- **read files**: `file.open`, `results.load`, `asset.import`, `export.inspect`, `script.run` and `script.validate`
  with a path, and what a model refers to (meshes, textures, environments, collider meshes, scripts and the
  modules they `require`);
- **run Lua**: `script.run` and `Script` components, in a sandbox without `io`, `os`, `package` and `debug`, with
  limits on memory, instructions and time; a script reaches the editor only through `editor.exec`, that is,
  through the same commands; `require` loads only from the document's directory;
- **nothing else**: no command starts a program, opens a network connection or reads the environment.

With `--sandbox-dir DIR` (not implied by `--mcp` or any other option):

- every file parameter of every command (type *file* in `docs/commands.md`) must lie inside `DIR`, symbolic links
  resolved; anything else is refused with `outside_sandbox` before the command runs. A parameter that is a list of
  files - `include` of `export.pack` and `export.runtime` - is checked item by item, and `data.path` names the item
  (`include[2]`). A path whose part that does not exist yet holds `..` is refused, since the directories made for
  it could be links that lead out;
- what a scene's fields name - meshes, textures, panoramas, collider meshes, script files and the modules they
  `require` - is read, checked, run and exported from inside `DIR` only, whatever the field holds: `..`, an
  absolute path or a link that leads out is refused like a missing file, with the line `'<name>' is outside the
  sandbox directory '<DIR>'`;
- a write's temporary file lies beside its target, inside `DIR`.

The code is `CommandRegistry::Execute` (`editor/src/commandregistry.cpp`: the parameters and the items of lists),
`EditorSession::SetSandboxDirectory` (`editor/src/session.cpp`: the fence of the asset registry and the script
cache) and the fenced file sources of runs, scripts and the export (`simcommands.cpp`, `scriptcommands.cpp`,
`exportcommands.cpp`; `DirectoryFileSource` in `engine/include/mse/core/filesource.h`). Not covered: the preferences
directory. The check and the use of a path are two steps: a directory that another process changes in between is
not defended against. Use the sandbox for agents; give each agent its own directory and its own socket.
