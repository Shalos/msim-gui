---
name: mse-build-simulation
description: Build a multibody model in a running msim editor (bodies, joints, drivers, spring-dampers, colliders), simulate it and analyse the results as an agent - through msimctl on the editor's socket, the Model Context Protocol, or JSON-RPC lines. Use when asked to model a mechanism (a pendulum, a linkage, a slider-crank, a body that falls and hits something), to run it and to report numbers, files or pictures.
---

# Build, run and analyse a simulation in the msim editor

You drive a program, you do not edit its code. Two programs are involved: `msim-editor` (the editor; here it runs
without a window) and `msimctl` (a small client that sends it one command at a time). Everything the editor can do is
a **command** with JSON parameters and a JSON result. Nothing in this text needs any file of a source repository:
the editor serves its own documentation (section 9).

The fenced blocks marked `sh tested` and the example files are executed by the editor's test suite: they work as
written.

## 1. Start the editor and reach it

```sh tested
mkdir -p model && cd model            # the files you name in commands are written here
msimctl serve --sandbox-dir "$PWD" 2> editor.log &
msimctl wait-ready --timeout 30
```

- `msimctl serve` starts `msim-editor --headless --listen default` and stays in the foreground: the `&` puts it in
  the background. `--sandbox-dir` makes the editor refuse every file outside that directory.
- The editor listens on a socket file of your user (`$XDG_RUNTIME_DIR/msim-editor/editor.sock`). If another editor
  already uses it (`another program listens`), give yours its own: `export MSIMCTL_SOCKET="$PWD/editor.sock"`
  before both lines - the directory must then be yours alone (`chmod 700 .`).
- Every `msimctl` call ends within `--timeout` seconds (default 60). Exit status: 0 ok, 1 the editor answered with
  an error, 2 wrong command line, 3 no editor reachable, 4 timeout.
- Without `msimctl`: the same commands are JSON-RPC 2.0 lines on the socket or on standard input
  (`msim-editor --headless --stdio`), and tools under the Model Context Protocol (`msim-editor --headless --mcp`).
  The guide (`msimctl docs docs/agent-guide`) says how; the commands and their parameters are the same everywhere.

## 2. The working loop

**describe → build → validate → run → read the results → look at a picture if it helps → save.** Never skip
"validate" and never judge a run from a picture.

```sh tested
msimctl call template.new dimension=planar analysis=dynamic
msimctl call entity.rename entity=Ground name=ground
msimctl call settings.set field=step_size value=0.001
msimctl call settings.set field=end_time value=2.0
msimctl call entity.create name=bob 'components.Transform.position=[0.5, 0, 0]' components.Body.mass=2.0 'components.Body.inertia=[1, 1, 0.1667]'
msimctl call entity.create '{"name": "pivot", "components": {"Joint": {"type": "revolute", "body_i": "ground", "body_j": "bob", "pi": [0, 0, 0], "pj": [-0.5, 0, 0]}}}'
msimctl describe-scene
msimctl call sim.validate
msimctl call sim.run
msimctl --timeout 120 wait-for-run
msimctl describe-results bob
msimctl call file.save path=pendulum.msim
msimctl call results.save path=pendulum.msimres
```

That is a complete session: a rod of length 1 and mass 2 (inertia m·L²/12 about its middle), pinned to the ground at
one end, released from the horizontal, run for 2 s, described in numbers, saved.

- `msimctl call <command> key=value ...`: a value is JSON if it parses as JSON (`2.0`, `true`, `[0, 0, 0]`),
  otherwise a string; `a.b=1` nests. Or give all parameters as one JSON object in quotes.
- `msimctl list` shows every command in one line; `msimctl list sim` a group with its parameters;
  `msimctl describe field.set` one command in full with an example. Use these instead of guessing a name.
- `msimctl batch file.jsonl` executes a file of requests, one per line: `{"method": "...", "params": {...}}`; lines
  that start with `#` are comments. It stops at the first error and prints one result line per request. This is the
  convenient way to build a whole model: write the file, run it, read the error, fix the line, start over with
  `template.new` (which needs `"discard": true` once the document has unsaved changes).
- `msimctl describe-scene` is your view of the model: read it after building and before running.
- `sim.run` returns after at most 100000 steps or 10 s of computing. If its answer says `"finished": true` the run
  is done; if it says `"budget_reached": true`, `msimctl wait-for-run` goes on until the run has finished (status
  0), failed (status 1) or the timeout passed (status 4). Calling it after a finished run does no harm.
- After a change of the model the old run and its results are *stale* (`describe-results` then says "of an older
  state of the document"). `sim.run` alone does **not** start over while a run exists - it answers with the old,
  finished one, and says so: its result (like that of `sim.step` and `sim.play`) then has `"stale": true` and a
  `warning`. Run again with `msimctl call sim.start` followed by `msimctl call sim.run`.
- `list`, `describe`, `docs` and every other subcommand but `serve` and `wait-ready` ask the running editor: start
  it first. `serve` and the later calls may come from different shells.

## 3. The model, in the words of the commands

A model is a list of **entities**; an entity has a name and **components**. `entity.create` takes
`{"name": ..., "components": {"<Component>": {<field>: <value>, ...}}}`; `field.set` changes one field
(`entity`, `component`, `field`, `value`); `entity.destroy` removes an entity; `edit.undo` takes a step back.
Entities are named by their name while it is unique. `msimctl docs docs/components` lists every field.

**Settings** (`settings.set field=... value=...`): `dimension` and `analysis` come from `template.new`;
`step_size`, `end_time` (the run goes from 0 to `end_time` in steps of `step_size`; 1e-3 is a good first step for
mechanisms of about a metre and a second), `gravity` (a vector, default `[0, -9.81, 0]`), `parameters` (an object
of named numbers that expressions can use: `{"omega": 6.28}`).

**Units and axes.** Numbers have no units attached: use one consistent set (the default labels are m, kg, s, N,
rad). **Y is up**, gravity pulls along -Y. A **planar** model moves in the XY plane and turns about Z: positions are
`[x, y, 0]`, an angle is counted from the X axis towards the Y axis (counter-clockwise), in radians. A **spatial**
model has rotations as quaternions `[w, x, y, z]`. A direction given "θ from the downward vertical, on the +X side"
is the angle θ - pi/2 here; "θ above the horizontal" is θ.

**The ground.** `template.new` creates one entity, `Ground`, whose Body has `ground: true`. It does not move. Every
mechanism hangs on it. There is exactly one.

**Bodies.** An entity with `Transform` (where the body is at the start) and `Body`:

- `Transform.position` is where the body's own origin is. Put the origin at the **centre of mass**: `mass` and
  `inertia` are taken about it, and gravity acts there.
- `Body.mass`; `Body.inertia` = `[Ixx, Iyy, Izz]` about the body's own axes. A planar model uses only `Izz`
  (give `[1, 1, Izz]`). A uniform rod of length L: m·L²/12; a disc of radius r: m·r²/2; a point mass on a
  massless arm: put the origin at the mass and give a small `Izz`.
- A planar body that starts turned: `msimctl call body.set_angle entity=<name> angle=<radians>` after creating it.
  The body's own X axis then points along that angle. (Do not write quaternions for planar bodies.)
- Start velocities: `Body.linear_velocity` (of the origin), `Body.angular_velocity` (planar: `[0, 0, w]`). They
  must fit the joints, or `sim.validate` warns.
- `Body.force`, `Body.torque`: constant loads. `Body.gravity: false` switches the weight off for one body.

**Joints.** An entity with a `Joint`: `type`, `body_i`, `body_j`, and points **in the coordinates of their own
body** (relative to that body's origin, along that body's axes - not world coordinates):

- `revolute` (a pin): point `pi` of body i and point `pj` of body j stay together. For a rod of length L whose
  origin is its middle and whose X axis lies along it, the ends are `[-L/2, 0, 0]` and `[L/2, 0, 0]`.
- `prismatic` (a slider), planar: body j's point `pj` slides along the line on body i through `pi` and `qi`, and
  the two bodies do not turn against each other. `pi` and `qi` must be two different points; put `qi` where `pj` is
  at the start, and `pi` anywhere else on the line. For a cart that starts at the origin on a horizontal rail:
  `body_i: ground`, `pi: [-1,0,0]`, `qi: [0,0,0]`, `body_j: cart`, `pj: [0,0,0]`. A planar prismatic joint does
  not use `qj`. Expect the sliding body to leave its line by a little: the simulation library takes the line's
  normal 8e-4 rad off a right angle, so a cart on a horizontal rail shows a `position.y` of about 8e-4 times its
  travel and the rail a small force along itself. That is a known property of the library, not a fault of your
  model.
- `fixed`: holds body i where it is; body j must be the ground.
- Spatial models also have `spherical`, `cylindrical`, `universal` (axes from `pi`→`qi` and `pj`→`qj`) and
  `distance` (`length`).

The model must **start assembled**: compute where each joint point is in the world for both bodies
(origin + the point turned by the body's angle) and make them equal. `sim.validate` tells you if they are not.

**Drivers.** An entity with a `Driver`: `body`, `coordinate` (`x`, `y`, `phi` in a planar model) and `expression`,
a formula of the time `t`: `"omega*t"`, `"0.1*sin(2*pi*t)"`. Functions: sin, cos, tan, asin, acos, atan, atan2,
sinh, cosh, tanh, exp, log, log10, sqrt, abs, pow, min, max, step; constants `pi`, `e`; your `parameters`.
A driver removes one degree of freedom. `msimctl call expression.evaluate expression='omega*t'` checks a formula.

**Spring-dampers.** `SpringDamper`: `body_i`, `body_j`, `pi`, `pj` (body coordinates), `free_length`,
`stiffness`, `damping`, `actuator_force`. The force acts along the line between the two points. In the results
`<name>.spring_damper.force` is positive when the element pushes its points apart (a spring shorter than its
free length) and negative when it pulls.

**Points of interest.** `PointOfInterest`: `body`, `position` (body coordinates). The results then hold that
point's position, velocity and acceleration in the world: the way to get the speed of a tip or the path of a
coupler point.

**Colliders and contacts.** `Collider`: `shape` (`sphere`, `box`, `capsule`, `cylinder`, `plane`, ...), `size`,
`offset`. A `plane` on an entity without a Body is a floor through that entity's position, facing +Y. Contacts are
*reported* (`physics.events`), and with `response: "penalty"` they also push back; with the default `none` bodies
pass through each other. Bodies connected by a joint are not tested against each other unless both colliders say
`collide_connected: true`. Collision detection is spatial geometry also in a planar model.

**Kinematic or dynamic.** `sim.validate` counts the **degrees of freedom**: coordinates (3 per planar body, 6 per
spatial body, the ground included) minus constraint equations (the ground 3 or 6, a planar revolute or prismatic
joint 2, a driver 1). A **kinematic** analysis needs exactly 0: joints and drivers fix the motion, and only planar
models have it. A **dynamic** analysis moves the remaining degrees of freedom under gravity, forces and springs
(a double pendulum has 2); with 0 it computes the forces a driven motion needs. Fewer than 0 is an error: a
constraint repeats or contradicts another.

## 4. Errors: read them, they say what to change

A command that fails changes nothing. `msimctl` prints, and exits with status 1:

```
msimctl: field.set: error (invalid_params): parameter 'value': the value -1.0 is below the range: it must be greater than 0.0
  parameter: value
  given: -1
```

The word in brackets is a stable code (`msimctl docs docs/commands`, section "Errors", has the table):
`invalid_params` (the named parameter is wrong: fix it and send again), `unknown_command` (look at `msimctl list`),
`unsaved_changes` (save, or add `discard=true`), `no_run`, `no_results`, `run_failed`, `needs_frames`,
`file_error`, `outside_sandbox`, `command_failed` (read the sentence). With `--json` the error object is printed
with `data.path`, `data.expected`, `data.given`.

When **validation** fails or warns, `sim.validate` lists issues with the entity, the field and a sentence:
"does not start assembled" (a joint's points do not meet: recompute the body positions or the points - the number
is the distance), "the start velocities do not fit", "more constraint equations than coordinates" (remove a joint
or driver). When a **run fails** (`state: failed`), `failure` says at which step; the usual causes are a mechanism
at a dead point or contradictory constraints - or a step size too large for stiff springs.

## 5. Results: numbers first

```sh tested
msimctl describe-results bob
msimctl --json describe-results bob
msimctl call analysis.signal name=bob.position.phi max_points=5
msimctl call analysis.derive expression='sqrt(vx^2 + vy^2)' 'variables={"vx": "bob.velocity.x", "vy": "bob.velocity.y"}' max_points=1
msimctl call results.export_csv path=pendulum.csv 'signals=["bob.position.phi", "bob.velocity.phi"]'
```

- Signals are named `<entity>.<property>.<variable>`: `bob.position.x|y|phi`, `bob.velocity.x|y|phi`,
  `bob.acceleration...`, `bob.constraint_force.fx|fy|tz`; for a point of interest `tip.point_position.x|y`,
  `tip.point_velocity.x|y`, `tip.point_acceleration.x|y`; for a spring-damper `spring.spring_damper.length|force`;
  `system.energy.kinetic|potential|elastic|mechanical|balance`. Angles are in radians and count turns (they are
  not wrapped). `msimctl call analysis.signals` lists them all.
- `msimctl describe-results [entity]` gives for each signal the start and end value and the minimum and maximum
  with their times - the end angle of a link, the largest speed - as text with six digits. For the numbers with
  all their digits add `--json`: `signals` is a list of `{"name", "unit", "start", "end", "min", "max", "t_min",
  "t_max", "mean"}`. With or without an entity the answer also has the whole run's **energy**: without
  damping, drivers and contacts the mechanical energy must stay constant, and `relative_drift` (the largest change
  of the energy balance over the largest energy that was exchanged) says how well it did. 1e-6 is a good run;
  above 1e-2 halve `step_size` and run again. (`dissipated` and `external_work` of the size of the drift are
  round-off, not physics.)
- `analysis.signal` returns a signal's values thinned to `max_points` (every n-th sample from the first: the last
  sample is usually *not* among them) and, computed over all samples, `min`, `max` with their times `t_min`,
  `t_max`, `mean`, and `first` and `last` - the end value. `analysis.derive` does the same for an expression of
  signals (the functions and constants of driver expressions, section 3, and `^`): the largest speed of a point
  is the `max` of `sqrt(vx^2 + vy^2)`, reached at `t_max`. `analysis.fft` gives a spectrum.
- `results.export_csv` writes signals with all their digits; `results.save` the whole recording (`.msimres`).
- `--json` on any `msimctl` call prints one line of JSON for a program to read.

## 6. Pictures: for looking, not for measuring

```sh tested
msimctl screenshot viewport pendulum.png || echo "no picture: this machine has no graphics device"
```

`viewport` is the scene, `frame` the whole editor, `plot1` a plot (make one with `plot.create` and
`plot.add_curve`), any panel by name. A picture needs a graphics device (a software one is enough); without one
the command fails with `needs_frames` and everything else still works. The first picture takes some seconds (the
graphics device is started for it). After a run the viewport shows the model where the run ended, framed
automatically. A body without a mesh is drawn as a lit shape between the points its joints use and its origin - a
rod shows from its pin to its middle -, joints by type at their points (a revolute one a cylinder or, planar, a
disc), a spring as a coil, a point of interest as a small ball; `view.set_overlays` with `mechanism` `wires` draws
the same as lines and glyphs. Look at the picture to see whether the mechanism is assembled the way you meant it;
take every number from the commands of section 5.

## 7. When commands are not enough: Lua

`msimctl call script.run text='return 1 + 1'` runs a Lua script inside the editor; `editor.exec("entity.create",
{...})` executes a command from it, so a loop can build fifty bodies or sweep a parameter. A `Script` component
(a `.lua` file next to the saved model) runs *during* a simulation: a controller, or a callback when a contact
begins. `msimctl docs docs/lua-api` has every function; the falling-ball example below shows a contact callback.

## 8. What not to do

- Do not wait without a bound: no loop around `sim.status` without a count, no `sleep` until something happens.
  `wait-for-run --timeout N` and `sim.wait` are the bounded waits.
- Do not read numbers off pictures, and do not report a number you did not get from a command.
- Do not guess command or field names: `msimctl list`, `msimctl describe <command>`, `msimctl docs docs/components`.
- Do not go on after an error as if the command had worked: it changed nothing.
- Do not run a model that `sim.validate` calls invalid, and read its warnings.
- Do not write files outside your working directory; do not leave the editor running: end with `msimctl stop`.

## 9. What the editor serves, and worked examples

`msimctl docs` lists the documents; `msimctl docs <name>` prints one:

| Name | What |
|---|---|
| `docs/agent-guide` | transports (socket, standard input, Model Context Protocol), events, limits, what an agent may do |
| `docs/commands` | every command with parameters, result and example (large: prefer `msimctl describe`) |
| `docs/components` | every component and field of a model |
| `docs/lua-api` | every function of the Lua script API |
| `skills/mse-build-simulation/examples/...` | the worked examples below |

Three complete sessions, each a file of requests for `msimctl batch`:

```sh tested
msimctl docs skills/mse-build-simulation/examples/four_bar.jsonl > four_bar.jsonl
msimctl call file.new discard=true
msimctl batch four_bar.jsonl > four_bar.out
msimctl docs skills/mse-build-simulation/examples/slider_crank.jsonl > slider_crank.jsonl
msimctl call file.new discard=true
msimctl batch slider_crank.jsonl > slider_crank.out
msimctl docs skills/mse-build-simulation/examples/bounce_counter.lua > bounce_counter.lua
msimctl docs skills/mse-build-simulation/examples/falling_ball.jsonl > falling_ball.jsonl
msimctl call file.new discard=true
msimctl batch falling_ball.jsonl > falling_ball.out
```

- **`four_bar.jsonl`** - a planar *kinematic* linkage: three links placed at the middle of each, turned with
  `body.set_angle`, four pins, a driver on the crank (`pi/2 + omega*t`), a point of interest on the coupler, a
  plot of the rocker's angle over the crank's. The pattern for any closed chain:

```jsonl file=examples/four_bar.jsonl
{"method": "entity.create", "params": {"name": "coupler", "components": {"Transform": {"position": [1.5, 1.5, 0.0]}, "Body": {"mass": 3.0, "inertia": [1.0, 1.0, 2.5]}}}}
{"method": "body.set_angle", "params": {"entity": "coupler", "angle": 0.3217505543966422}}
{"method": "entity.create", "params": {"name": "pin_b", "components": {"Joint": {"type": "revolute", "body_i": "crank", "body_j": "coupler", "pi": [0.5, 0.0, 0.0], "pj": [-1.5811388300841898, 0.0, 0.0]}}}}
{"method": "entity.create", "params": {"name": "crank_driver", "components": {"Driver": {"body": "crank", "coordinate": "phi", "expression": "pi/2 + omega*t"}}}}
```

- **`slider_crank.jsonl`** - a planar *dynamic* model with a driven crank, a prismatic joint and a spring: the
  slider's motion, a spectrum, a CSV file.

```jsonl file=examples/slider_crank.jsonl
{"method": "entity.create", "params": {"name": "slide", "components": {"Joint": {"type": "prismatic", "body_i": "ground", "body_j": "slider", "pi": [0.0, 0.0, 0.0], "qi": [0.4, 0.0, 0.0], "pj": [0.0, 0.0, 0.0]}}}}
{"method": "entity.create", "params": {"name": "return_spring", "components": {"SpringDamper": {"body_i": "slider", "body_j": "ground", "pi": [0.0, 0.0, 0.0], "pj": [0.8, 0.0, 0.0], "free_length": 0.4, "stiffness": 500.0, "damping": 5.0}}}}
```

- **`falling_ball.jsonl`** with **`bounce_counter.lua`** - a spatial model: a ball with a sphere collider falls on
  a plane; the Script component on the ball is called when the contact begins; the contact is read back with
  `physics.events` and the script's line with `events.poll`. The script file must lie next to the saved model, so
  the model is saved before the component is added:

```jsonl file=examples/falling_ball.jsonl
{"method": "entity.create", "params": {"name": "floor", "components": {"Collider": {"shape": "plane"}}}}
{"method": "file.save", "params": {"path": "falling_ball.msim"}}
{"method": "component.add", "params": {"entity": "ball", "component": "Script", "fields": {"asset": "bounce_counter.lua", "fields": {"parameter": "bounces"}}}}
{"method": "physics.events", "params": {"source": "recording", "entity": "ball", "phase": "begin"}}
```

## 10. Exporting: the model as a program of its own

A model can leave the editor as one program file that plays it without the editor - for someone who has no
editor, or as the proof that a result can be reproduced elsewhere. The file holds the model and every file it
refers to (meshes, textures, scripts).

```sh tested
msimctl call sim.start
msimctl call sim.run
msimctl --timeout 120 wait-for-run
msimctl call results.checksum > checksum.out
msimctl call export.runtime path=falling_ball_program > export.out
./falling_ball_program --verify > verify.out
grep "results_sha256: $(grep -o '[0-9a-f]\{64\}' checksum.out)" verify.out
msimctl call export.inspect path=falling_ball_program
```

- `export.runtime` writes the program, `<path>.manifest.json` (what the file is: versions, sizes, the SHA-256 of
  its contents) and `<path>.NOTICES.txt` (license notices; pass them on with the program). It needs the program
  `msim-runtime` beside `msim-editor`, refuses a model that `sim.validate` calls invalid, and refuses a file that
  exists unless given `overwrite=true`. `export.pack` writes only the model's pack (`.msimpak`), which the plain
  `msim-runtime` plays.
- Read its answer: `entries` is what was packed; `dropped` what the program does not need (plot definitions, node
  positions); `left_out` references that could not be packed (only with `allow_missing=true`; otherwise the
  export fails and names the entity and the field); `dynamic_requires` the `require` calls of scripts whose module
  name is computed - name those files with `include='["lib/extra.lua"]'` or they are missing when the program
  runs; `warnings`. The falling ball has no `Mesh`, and the answer has no warning: the program draws a body
  without a mesh as the editor's viewport does - its mechanism in lit shapes, with the bodies' axes and the
  drivers' glyphs (`mechanism=auto`, the default; `shapes`, `wires` or `both` draw it over meshes too; the key M
  steps through shapes, wires, both and off). With `mechanism=off` the export warns `the scene has no Mesh`: the window would show
  the status window alone. The run is the same either way.
- **Verify an export by its numbers, not by starting its window**: `<program> --verify` runs the simulation to
  its end without graphics and prints `results_sha256`; it must be the `sha256` that `results.checksum` returns
  for the run in the editor (the same model, run to its end). Then the exported run is the editor's run bit for
  bit. `<program> --verify --save-results file.msimres` writes the results file, byte for byte the one
  `results.save` writes. `export.inspect` checks every checksum inside the file without running it.
- `<program> --headless --frames 3 --screenshot picture.png` writes a picture without a display (it needs a
  graphics device like the pictures of section 6); `--help` lists the rest. Exit status: 0 ok, 1 the run failed,
  2 wrong arguments, 3 to 9 something is wrong with the file (the line on standard error names it).

## 11. Finish

```sh tested
msimctl call file.save
msimctl stop
```

Report what the commands returned: the numbers with their signal names and times, the validation's degrees of
freedom, the energy drift if energy should be conserved, the files you wrote, and anything that failed.
