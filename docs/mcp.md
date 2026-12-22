# SolidCraft and AI agents (MCP)

SolidCraft speaks the [Model Context Protocol](https://modelcontextprotocol.io) over stdio
(JSON-RPC 2.0, one message per line; protocol revisions 2025-06-18, 2025-03-26 and 2024-11-05).
An agent models exactly like a person does: every tool runs engine commands, the same ones the
toolbar, palette, scripts and control channel use, and never opens a dialog.

Persistent headless and bridged sessions expose asynchronous product images through the
ordinary `execute` tool: `render.preflight`, `render.start`, `render.status`,
`render.cancel` and `render.export`. Keep the complete returned job ID; image bytes remain
in the session until explicit PNG export. See [render jobs](render-jobs.md).

For sandboxed plugins and parametric timeline
features that also use `run(command, args)`, see [RFC 0002](rfcs/0002-plugins.md). Desktop MCP in this
document remains the reference implementation today.

## Choosing a mode

If you only want an interactive chat docked inside the desktop window—with viewport selection pills,
per-message undo, and built-in **Ask / Edits / All** approvals—use the in-app
[Agent chat](agent-chat.md) panel instead of configuring an external MCP client.

Use `solidcraft-cli mcp` (or `uvx solidcraft mcp`) directly when you want an external coding agent
(Claude Code, Codex, Cursor, Claude Desktop, OpenCode, VS Code, Zed, etc.) or your own program to
drive SolidCraft:

| Mode | Command | When to use |
|---|---|---|
| **Auto (default)** | `uvx solidcraft mcp` or `solidcraft-cli mcp` | Everyday use with an external coding agent. Bridges to the running desktop app if **Preferences → Assistant → Agents through MCP → Let AI agents connect** is on; otherwise starts a headless session and upgrades to the app on the next call as long as no design work has happened yet. |
| **Bridged (explicit)** | `solidcraft-cli mcp --connect 127.0.0.1:7878` | Watch an agent model live in a specific desktop window (`solidcraft --control 7878`), or start the MCP server before launching SolidCraft without falling back to headless. Supports window screenshots, selection context, and desktop app management tools. |
| **Headless** | `solidcraft-cli mcp --headless` (or `--in part.sc`) | Deterministic automation, CI, multi-part batch generation, or machines without a desktop window. Runs in-process with no GUI; add `--structured` for programmatic clients and `--render-gpu` when headless GPU render jobs are needed. |

## Start it

With [uv](https://docs.astral.sh/uv/) there is nothing to install first: `uvx solidcraft mcp` runs
the MCP server over stdio from the `solidcraft` package on PyPI, whose wheel carries
`solidcraft-cli` on Linux (x86_64, aarch64), macOS and Windows (elsewhere the package finds an
installed `solidcraft-cli` on `PATH` or through `SOLIDCRAFT_CLI`) (`pip install solidcraft` installs the same `solidcraft`
command). Any MCP client takes it as command `uvx`, args `["solidcraft", "mcp"]`:

```json
{
  "mcpServers": {
    "solidcraft": { "command": "uvx", "args": ["solidcraft", "mcp"] }
  }
}
```

`uvx solidcraft <args>` is `solidcraft-cli <args>`, so every flag below works the same way.
Claude Code: `claude mcp add solidcraft -- uvx solidcraft mcp`.

```sh
# Headless: an in-process design session, no window (screenshots are drawn on the GPU).
solidcraft-cli mcp

# Headless, starting from a design file or a command script.
solidcraft-cli mcp --in part.sc

# Bridged to the running app, so you can watch the agent model. Turn on the app's control
# channel first (see below); then no flag is needed on either side:
solidcraft &
solidcraft-cli mcp          # finds the running app; headless when none runs (--headless forces that)

# A fixed port, or a second app: name it.
solidcraft --control 7878 &
solidcraft-cli mcp --connect 127.0.0.1:7878

# Local Streamable HTTP server: multiple local clients share one warm headless session
# (for example a large .sc assembly kept hot in RAM, optionally with --render-gpu).
solidcraft-cli mcp --http 127.0.0.1:8765 --http-info-file ~/.cache/solidcraft-mcp.json --in assembly.sc --render-gpu
```

### Streamable HTTP (`--http`)

`solidcraft-cli mcp --http <addr>` serves the standard MCP Streamable HTTP transport on `/mcp` so
multiple local MCP clients (Claude Code sessions, Codex, Python scripts) can share **one**
persistent warm SolidCraft session in RAM without reloading a large `.sc` assembly per client:

```sh
# Fixed loopback port + generated bearer token written to an info file
# (stderr logs the ready URL and info-file path; generated tokens are never printed to stderr).
solidcraft-cli mcp --http 127.0.0.1:8765 --http-info-file ~/.cache/solidcraft-mcp.json --in assembly.sc --render-gpu

# Ephemeral loopback port + connection metadata file:
# writes {"url": "http://127.0.0.1:<port>/mcp", "token": "...", "pid": ...}.
solidcraft-cli mcp --http 127.0.0.1:0 --http-info-file ~/.cache/solidcraft-mcp.json --in assembly.sc

# Explicit bearer token from a file or environment variable (no --http-info-file required;
# preferred over command-line arguments).
solidcraft-cli mcp --http 127.0.0.1:8765 --http-token-file ~/.config/solidcraft/mcp.token --in assembly.sc
SOLIDCRAFT_MCP_TOKEN="..." solidcraft-cli mcp --http 127.0.0.1:8765 --in assembly.sc
```

Security model:

- **Loopback only:** `--http` accepts only loopback bind addresses (`127.0.0.1:PORT`,
  `127.0.0.1:0`, `[::1]:PORT`, or `localhost:PORT`). Non-loopback addresses (`0.0.0.0`, `[::]`,
  LAN IPs) are refused at startup.
- **Mandatory Bearer authentication:** every HTTP request must carry `Authorization: Bearer <token>`
  (verified in constant time; missing or wrong tokens receive `401 Unauthorized`). Pass
  `--http-token-file` or `SOLIDCRAFT_MCP_TOKEN` to supply a token explicitly; otherwise the server
  generates a random 32-byte hex token from OS entropy and requires `--http-info-file` to write
  `url`, `token` and `pid`. Generated tokens are never printed to stderr (MCP clients often record a
  server's stderr in log files); stderr prints only the ready URL and the info-file path. On Unix
  the info file is created with owner-only permissions (`0600`); on Windows it does not get an
  owner-only ACL (it inherits its parent directory's permissions), so on shared Windows machines
  place `--http-info-file` inside a user-private directory (for example under `%LOCALAPPDATA%` or
  `%USERPROFILE%`).
- **DNS rebinding protection:** requests with a non-loopback `Host` or `Origin` header are refused
  with `403 Forbidden`.
- **File scope:** `--allow-path`, `--require-allow-path` and `--allow-any-path` apply identically
  to stdio mode.

Endpoints and multi-client serialization:

- `POST /mcp` accepts JSON-RPC requests and notifications (up to 16 MiB). `initialize` creates a
  new per-client `Mcp-Session-Id` returned in the response header; subsequent requests must send
  that `Mcp-Session-Id`. Requests return `200 OK` (`application/json`, or `text/event-stream` when
  `Accept` requests SSE only); notifications return `202 Accepted`.
- `DELETE /mcp` with `Mcp-Session-Id` closes that client's MCP session (`204 No Content`) without
  shutting down the shared SolidCraft server or disrupting other connected clients.
- `GET /mcp` returns `405 Method Not Allowed` (`Allow: POST, DELETE`) because this server does not
  push unsolicited server-initiated SSE streams.
- **Serialized shared session & atomic `batch` guidance:** all connected clients share the same
  in-memory design session, and concurrent HTTP requests are dispatched serially in strict FIFO
  order so the session is never corrupted. When multiple clients edit the same design, wrap
  multi-step edits (such as sketch creation, geometry, `sketch.finish` and `solid.extrude`) in a
  single atomic `batch` (default `rollback: true`) so another client's request cannot interleave
  mid-sequence, and check `document.revision` when coordinating reads and writes across clients.

`execute` `view.pick` with `rays: [{origin, dir}…]` answers in every session, headless too:
for each world ray, the body, face index, world `point`, outward `normal` and `depth` where it
first meets the design's shown bodies, decided on their exact faces (`null` where it meets
nothing; `all: true` lists every body it meets, nearest first). With `--headless`, or when
automatic discovery starts a headless session, the engine answers; connected, the app does.
`bodies: [names]` picks among those bodies only, headless and connected alike (a name that is no
body is refused; `[]` meets none).
Picking screenshot `pixels` requires a connection to the running SolidCraft app; `frame:
"model"` chooses the pixels of a rendered model image and does not enable headless pixel picks.
See `ui.pick` in the [control protocol](control-protocol.md) for pixel and ray parameters.

### Reuse a headless session from another program

For a program that makes many parts, keep one `solidcraft-cli mcp --headless`
process running and use its stdio connection for successive tool calls. The
server holds one active design, including its parameters and history, until
the process exits. Use `new_design` or `open` between independent jobs,
and save each result before replacing the active design. Use separate server
processes for independent concurrent jobs; do not interleave edits to different
designs on one connection.

For example, install the Python MCP SDK (`pip install mcp==2.3.0` for this example) in your application's
environment and run this script with the CLI on your PATH. It creates two
independent parts, measures them, and saves a design and STEP file for each:

```python
import asyncio
import json
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


async def main():
    output = Path("headless-parts").resolve()
    output.mkdir()  # A fresh directory: do not overwrite an earlier job.
    server = StdioServerParameters(
        command="solidcraft-cli",
        args=["mcp", "--headless", "--allow-path", str(output),
              "--require-allow-path"],
    )
    async with stdio_client(server) as (read, write):
        async with ClientSession(read, write) as session:
            info = await session.initialize()
            print("SolidCraft version:", info.server_info.version)

            async def call(name, arguments):
                result = await session.call_tool(name, arguments)
                if result.is_error:
                    raise RuntimeError(result.content)
                return result

            # Both parts use the same server process and connection.
            for length in (10, 20):
                name = f"Part-{length}"
                await call("new_design", {"name": name})
                await call("execute", {
                    "command": "solid.box",
                    "params": {"length": length, "width": 5, "height": 2},
                })
                measured = await call("measure", {})
                print(json.loads(measured.content[0].text)["total"]["volume_mm3"])
                await call("save", {"path": str(output / f"{name}.sc")})
                await call("export", {"path": str(output / f"{name}.step")})


asyncio.run(main())
```

Expected volumes are 100 and 200 mm³. The output directory is explicitly
allowed; see [file access rules](#which-files-the-agent-can-reach).
For sheet-metal jobs, call the flat-pattern and bend-table commands through
`execute`, using `describe_command` to discover their inputs.

The MCP protocol revision is negotiated at initialization. For production
integrations, record the server version, pin the SolidCraft release used for
your jobs, and test your command inputs and result handling before upgrading.
Use `tools/list`, `list_commands` and `describe_command` to discover the
available tools and command contracts. Check tool errors before proceeding.
A negotiated MCP revision does not pin SolidCraft's command schemas or CAD
results across releases. This example uses the process interface; it does not
require Python bindings to the Rust engine.

### The app listens when turned on

The desktop app opens its control channel on `127.0.0.1:27878` (or the next free port when that
one is taken) when Preferences > Assistant > Agents through MCP > "Let AI agents connect" is on. It is
off for a new install; the setting and its port take effect at once. It is reachable from this
computer only, and every connection must show the token made fresh for that launch, readable only
by your user account ([control-protocol.md](control-protocol.md#token)). The app writes the port to
`control/current.port` in the same folder as its token file; `solidcraft-cli mcp` with no
arguments reads it. `--control PORT` and `SOLIDCRAFT_CONTROL_PORT` still choose the port and apply
even when the setting is off. With the setting off and no flag, the app listens on nothing.

Bridged, the server finds the app's control token in the token file the app wrote for that port
([control-protocol.md](control-protocol.md#token)); `--token T` or `SOLIDCRAFT_CONTROL_TOKEN` give
it explicitly when the app runs in a sandbox whose data folder the server can't see (prefer the
variable: command-line arguments are visible to other users in the process list).

A bridged server starts even when no app listens on that port yet, so an MCP client that
launches it before the app (or after the app was closed) keeps its tools. The server's
instructions then say the app was not running, and every tool call answers with an error that
starts `no SolidCraft app is listening at HOST:PORT` and says how to start it
(`solidcraft --control PORT`). The first call after the app starts connects to it, reading that
launch's token. When the app quits or crashes mid-session, the next call says the same; a call
that was running when it went away says the app did not answer and may have quit or crashed,
after running the call or not, so inspect the design before sending a change again.
A `batch` that could not be sent says the app is not running, so it is safe to send again.
The app serves 16 connections at once, and every bridged server, CLI run or script connected to
it holds one; a call past that says the app refused it without running it, so it is safe to send
again once one of them has ended.

stdout carries only protocol messages; errors go to stderr. Bridged screenshots are written to a
temporary file by the app and read back by the server, so both must run on the same machine.

### Parameter checking

Commands with a typed parameter contract (every new command, and more of the older ones as they
are converted; `describe_command` shows a command's schemas) can be checked as they are called.
`--param-check off|warn|strict` sets the level for a headless session, including a script or
recipe given with `--in`, and for calls bridged to the app; the default is `off`, which changes
nothing. `warn` runs the call and adds `param_warnings` to its result, such as ``unknown key
`operaton`; did you mean `operation`?`` (a starting script's warnings go to stderr). `strict`
refuses the call, and the design is left as it was. Bridged, the server asks the app once per
connection whether it checks a request's own level (`control.capabilities` and `param_check` in
[control-protocol.md](control-protocol.md)). If it does, every call and `batch` is sent with the
level and the app checks it against its own commands, so a newer app's keys are not refused. At
`strict`, a reply that doesn't say the app checked the call at that level is an error (it may
have run unchecked: inspect the design), and the server checks the next calls itself.
An older app is checked here instead, against the server's own commands' contracts, before
anything is sent: `strict` sends nothing that breaks one, and a command the server has no
contract for goes to the app unchecked. With such an app, use the server from the same release:
an app newer than the server may take keys the server's contracts don't know yet, and `strict`
would refuse them.

### Which files the agent can reach

Tool calls read, write and delete files only inside the server's folders:

- the folder of the open design (the `--in` design, the design open in the app, or whatever
  the agent last opened or saved), when it lies strictly inside your home folder (or the temporary
  folder) and not in a hidden folder, or on Windows at least two folders below the root of another
  local drive (neither your home drive nor the system drive) outside system and hidden folders.
  Home itself, a folder above it (`/`, `/home`, `/Users`, a drive's root), a top-level folder on
  another drive, Windows system folders, hidden folders such as `~/.config`, and folders elsewhere
  don't count. Hidden files and folders inside the design's folder (`.env`, `.git`, `AppData`) are
  out of reach too;
- on the same terms, every folder the agent opened or saved a design file in during this
  server's run (`open`, `save`, or `doc.open`, `file.save` and `file.save_as` through `execute`
  or `batch`, with the path given in full) and, headless, every folder a design was open in,
  until the server stops (the 16 most recent). So after a new design, an opened STEP file or a
  save-as elsewhere, the agent can still save beside the design it worked on. Such a call
  succeeded only because its folder was already one of the agent's, so no folder joins just
  because the agent names it;
- SolidCraft's own recovery folder, so `doc.recovery_list`, `doc.recover` and
  `doc.recovery_discard` work out of the box (discarding deletes only real recovery entries);
- the server's own scratch folder (a new private `solidcraft-mcp-*` folder in the temporary
  folder), where `screenshot` without a `path` goes;
- every `--allow-path DIR` (repeat it for more). A folder named here is reached in full,
  hidden files included. A folder that does not exist (or can't be resolved) is left out and
  stderr says so (`allow-path DIR ignored: it doesn't exist`); the server still starts. In a
  server that decides paths itself (not bridged to the app with `--connect`), a refused path
  under it names that `--allow-path` in the error. A folder that does not exist yet is not
  accepted: create it, then name it. `--require-allow-path` makes the server refuse to start
  when every `--allow-path` is unusable.

The CLI removes its own scratch folder if it is empty when the MCP command returns, including
after a startup error. A nonempty scratch folder is kept, so saved files are not deleted.

The working folder the server was started in does not count by itself, so `~/.ssh`, `~/.aws`,
`~/.bashrc` and other dotfiles are never in reach by default. stderr lists the folders at
start-up and says when the `--in` design's folder was left out; `--allow-path` adds it back.

Paths are resolved before they are compared, so `..` and symlinks that lead out are refused
(saving through a link writes the file it points to, so the link's target is what counts), and
a new file must go into a folder that exists (a missing folder inside an allowed one is reported as missing; it is not created and does not call for a wider `--allow-path`). On Windows a path must be on a local drive
(`C:\…` or `\\?\C:\…`): UNC, device and NT paths in any spelling (`\\server\share`,
`//server/share`, `\\?\UNC\…`, `\??\…`, `\\.\…`), drive-relative paths (`C:file`), a `:` in a
file name (alternate data streams), reserved device names with any extension (`NUL`, `CON`,
`COM1.txt`, …) and short 8.3 names (`PROGRA~1`) are refused before any file system call, and the
resolved path is checked again, so a link or junction that leads to a share is refused too. This
includes a `sketch.text` font given as a file path and the font file a design's text names when
the design is opened; installed fonts named by family still work.
The server spells its own folders (scratch, recovery) with long names, so they work when the
temporary folder's path has a short name (`…\NAME~1.XYZ\AppData\Local\Temp`, as Windows often
gives when the user folder's name is long).
A refused path is a tool error saying why.

A KiCad board's component models are read from the board's folder (in reach, because the agent
opened the board there) and from KiCad's own 3D model library on this machine: the installed
`3dmodels` folder, and the folders the shell's and KiCad's own `KICAD<n>_3DMODEL_DIR` and
`KISYS3DMOD` variables name. Nothing else outside the agent's folders opens that way: only model
files (`.wrl`, `.wrz`, `.step`, `.stp`, `.stpz`) inside those folders, with links and `..` resolved
first. A model in any other folder is refused with the folder named in the board's `warnings`;
add it with `--allow-path`.

A hard link inside an allowed folder can't be told apart from an ordinary file, so a hard link
to a file elsewhere is reachable through it; don't keep such links in a folder you allow.

```sh
solidcraft-cli mcp --allow-path ~/designs --allow-path ~/exports
solidcraft-cli mcp --allow-any-path   # no limit (the behaviour before this option existed)
```

When a `save` (or any other call) is refused with `… outside the folders this agent may use …`,
add the folder to the server's `args` in your MCP client's configuration (the `mcpServers`
entries below, or what `solidcraft-cli mcp setup` wrote), for example
`"args": ["mcp", "--allow-path", "/Users/NAME/Documents/Designs"]`, and restart the client.
An agent should ask you to do that rather than save through the app's control port, which
knows nothing of these folders.

Bridged, the server sends its folders with every request (`allow_paths`, and the folders the
agent opened or saved a design in as `design_folders`, see
[control-protocol.md](control-protocol.md)) and the app adds its own recovery folder and the
folder of the design open in it, under the same rules, so give absolute paths: a relative one
resolves against the app's working folder, not the server's. The app's own
file dialogs are never limited.

### Compact output

Compact output is for agents that pay for every byte. It is off by default, and then every tool
behaves as described below. Any one of these turns it on:

- **Preferences › AI › Agents through MCP › Compact output** in the app, for every server bridged
  to it (`--connect`, and the agents its chat starts). The server asks the app (`mcp.options` on
  the [control channel](control-protocol.md)) when the agent first lists or calls a tool, and
  keeps the answer for the session, so the tools it listed keep their shape: a change applies to
  agent sessions started after it. An app that is not running yet is asked again on the next call.
- `solidcraft-cli mcp --compact`.
- The environment variable `SOLIDCRAFT_MCP_COMPACT=1` (`true`, `yes` and `on` work too; `0`,
  `false`, `no`, `off` or empty leave it off; any other value is an error at start-up).

The command line can only turn it on: with the preference on, a server started without
`--compact` is compact too. With it on:

- `inspect_design` summarises each sketch (`id`, `name`, `plane`, the number of `points`,
  `curves`, `constraints` and `profiles`, `dof`, `status`, `visible`) instead of returning its
  contents: a sketch of 720 points is some 4 KB in the summary and over 80 KB in full. `sketches`
  takes a list of sketch names or ids to return in full (as `execute` `sketch.inspect` gives
  them), `true` for all of them, or `false` / `"summary"` (the default). `bodies` (a list of
  names) keeps only those bodies and measures only them; `"names"` and `false` work as without
  compact output. An unknown sketch or body name is an error that lists the names there are.
- Tool results that are JSON are compact, not pretty-printed.

```sh
solidcraft-cli mcp --connect 127.0.0.1:7878 --compact
SOLIDCRAFT_MCP_COMPACT=1 solidcraft-cli mcp --connect 127.0.0.1:7878
```

### Core tools

`solidcraft-cli mcp` lists eight tools: `find_commands` and `call_command`, which reach every
command, and `batch`, `measure`, `inspect_design`, `body_topology`, `skill_reference` and
`pending`. Every other tool (`execute`, `list_commands`, `save`, `screenshot`, ...) still answers
when a client calls it by name, and `--all-tools` (or `SOLIDCRAFT_MCP_ALL_TOOLS=1`) lists them all,
with the instructions that speak of them. An agent pays for the tool list and the instructions on
every request, and most of the tools it never calls. Measured with Claude Sonnet 5.5 in Claude Code,
the core listing and its instructions cost about 6,800 tokens against 18,900 for the full one.

```sh
solidcraft-cli mcp --all-tools
```

- `find_commands {query, limit?, detail?}` ranks the commands by the query's words (in the id
  most, then the label, the toolbar tab and panel, the parameter notes) and gives the best five
  (`limit`, at most 25): `{matches: [{id, label, planned?, input, types, doc}], total}`. `input` is
  the command's parameters as a signature read from its schema, such as
  `{height: LengthExpr, length: LengthExpr, width: LengthExpr, corner?: PointExpr3, ...}` (`?` is
  optional, `a|b` the choices, `T[]` a list), and `types` spells out each named type once
  (`"LengthExpr": "num | str"`). `doc` is the first 400 characters of the parameter notes, all of
  them with `detail: true`.
- `call_command {id, params?}` checks `params` against the command's schema, as
  `--param-check strict` does, and refuses a mismatch naming the field, without running anything.
  Otherwise it runs the command as `execute` does with `verbose: false`. It is a `batch` step too
  (`{"command": "call_command", "params": {"id", "params"}}`). It goes through the same path as
  `execute`: the same folders, the same in-app permission prompts.

### Structured results

`solidcraft-cli mcp --structured` is for programs that call the tools, such as a Python client,
rather than for chat clients. Every tool result then also carries its reply as data, in MCP's
`structuredContent`:

```json
{"result": <the reply as JSON, or its text when the reply is a message>, "notes": ["<a notice>", "<the selection>"]}
```

`result` is read from the first text block, the one the tool itself returns; `notes` holds the
text blocks the server adds after it and is left out when there are none. An image result keeps
its image block, and its text block is the `result`. An error keeps `isError: true`, and keys an
error already carries (`panel_error`, `plugin_error`) stay. The text blocks are unchanged, so the
same tools, current and future, reach a program and an agent alike.

It is off by default, and only the command line turns it on: some chat clients show the model both
the text and the structured copy, which would double what it reads.

### Desktop app management

External MCP clients connected to the desktop app can also use:

- `documents {}` lists tabs. `action: "switch"` selects `index`; `"close"` closes it
  (the active tab if omitted); `"new"` opens an empty design.
- `quit_app {}` exits cleanly, avoiding crash recovery on the next launch.
- `preferences {}` reads the display and unit preferences: `default_units`, `theme`, `language`, `up_axis`, `ui_scale`, `zoom_to_cursor`, `smooth_wheel_zoom` and `show_frame_rate`. Named keys set them and return the updated values.
- `agent_cursor {}` reads cursor settings; `show`, `speed` (1–5 or `"instant"`), and `follow_camera` change them.

Closing or quitting with unsaved changes is refused and names the designs unless `force: true`
explicitly discards them, including their recovery copies. These calls never open dialogs.
`preferences` refuses every other key before changing any settings, so an AI client cannot change plugin access, graphics, file limits, signing or file paths, or use the interactive `open`, `button` and `stand_up` actions.
Headless servers return an error
saying they need the desktop app. Confined clients cannot start persistent `theme_follow` reads; use inline `theme_import` instead. These tools cannot be used as `batch` steps or wrapped in
`execute`. The in-app Assistant does not offer them: its permission gate excludes app management.

### Delegating to the per-tab Assistant

A harness can hand small local CAD work to the desktop app's built-in Assistant (one conversation
per design tab) and read back what it did. Six tools, for external clients connected to the
desktop app only:

- `assistant_list {}` lists the tabs this client may use, each with `document` (the design's id),
  `tab_id`, `title`, `path`, `active`, `connected`, `running`, `queued`, `waiting_approvals_count`,
  `revision` and `shared_session`. A tab whose design lies outside the server's folders
  (`--allow-path`) is not listed.
- `assistant_read {document?, since?, limit?, summary_only?, include_model_summary?}` returns the
  tab's state, a page of its transcript (`items` with their monotonic `index`; `next` is the
  `since` of the next page; `truncated` is true when items ahead of `since` were evicted from the
  transcript buffer; without `since` the newest `limit`), `changes` (the summary of each turn's
  changes), `waiting_approvals`, `failures` (failed tool calls and error notices, with `command`,
  `params`, `error`, `document_id` and `revision`) and `feature_errors` (the features that fail to
  build now). Pass `summary_only: true` to return only the latest assistant reply, error notices
  and pending approvals in `items` (skipping intermediate tool-call noise). Pass
  `include_model_summary: true` to include a compact `model` snapshot (`document_revision`,
  `bodies_count`, `features_count`, `failed_features`). `document` is a document id, tab id, path
  or title; the active tab when left out.
- `assistant_send {prompt, document?}` sends a prompt as if it had been typed in that tab's
  Assistant: it starts at once when the Assistant is ready, queues behind a running turn, and starts
  the agent first when it is not running. It returns at once with a `status`; wait for completion
  with `assistant_wait` or read the outcome with `assistant_read`. A lost reply is never sent again
  by the server, so read the conversation before sending twice.
- `assistant_stop {document?}` stops the running turn, as the Stop button does. A lost reply is
  never sent again by the server so a stale stop cannot cancel a later turn.
- `assistant_reset {document?, agent?}` stops any running turn, declines pending approvals and
  clears the tab's conversation to a fresh zero-context session (leaving the person's unsent
  composer draft and the design geometry/undo history untouched), and optionally switches the tab's
  agent profile by id or display name (refusing unknown names with the available list). A lost
  reply is never sent again by the server.
- `assistant_wait {document?, documents?, since?, timeout_ms?, limit?, summary_only?, include_model_summary?}`
  waits without polling until the watched Assistant tab(s) settle (idle, failed, exited, sign-in
  required, or paused awaiting approval), emit items past `since`, close, or `timeout_ms` elapses
  (0 to 120000 ms, default 30000). Single-tab returns the `assistant_read` snapshot (automatically
  including `model` when settled, or whenever `include_model_summary: true`) plus `timed_out`,
  `closed` and `awaiting_approval`; multi-tab (`documents`, 1 to 64 tabs, mutually exclusive with
  `document` and `since`) returns `{timed_out, shared_session, tabs}` as soon as any watched tab
  settles, asks for approval or closes.

`assistant_read` returns the conversation as the Assistant had it, including its tool inputs and
outputs, which may name files the Assistant reached with its own permissions rather than this
client's folders; only tabs outside the client's folders are filtered, not what a visible tab's
history says.

Approvals stay with the person: there is no tool to answer an Assistant's question, and what the
Assistant's permission mode (Ask, Edits or All, or the organization's policy) asks about waits in
the window. Sending leaves the person's message box, picks and attachments alone, and is refused
while they have messages waiting in that Assistant, while it needs a sign-in, and for a tab other
than the active one when Preferences › Keep one chat across design tabs is on. The tools are not
offered to the in-app Assistant, which cannot prompt itself, and are not `batch` steps.
Headless servers return an error saying they need the desktop app.

### Tool annotations

Each tool says what it may do, for clients that ask before running tools (or auto-approve on
these hints). `list_commands`, `describe_command`, `find_commands`, `inspect_design`, `measure`, `body_topology`,
`skill_reference`, `crash_reports`, `assistant_list`, `assistant_read`, `assistant_wait`, `pending` and `running` are read-only. `assistant_send`, `assistant_stop` and `assistant_reset`
change the app (not read-only, not destructive). `set_parameter`, `undo` and `redo`
change the design undoably, and so does `check_parameters` (it changes the design and puts it back:
not read-only, not destructive). `new_design` replaces it (destructive). `documents` and `quit_app` are also destructive because forced closes can discard unsaved work.
`preferences` and `agent_cursor` change app settings (not read-only, not destructive). `execute`, `call_command`, `batch`, `open`, `save`, `export`,
`screenshot` (whose `path` writes a file) and `compare_picture` (which reads the reference picture) can read,
write, overwrite or delete files: they are
not read-only, `destructiveHint` and `openWorldHint` are true.

`cancel` changes the design only by keeping a change from landing; it touches no files.

### Client configuration

`solidcraft-cli` is on `PATH` after every package install: the Windows installer adds its folder, the deb, rpm and FreeBSD packages install it in `/usr/bin`, the Homebrew cask links it, the AppImage writes a small `solidcraft-cli` launcher into `~/.local/bin` on its first run, and the macOS app links it into `/opt/homebrew/bin` or `/usr/local/bin` when it starts (Help > Install solidcraft-cli command does it with an administrator prompt when those are not writable). Two packages keep it out of `PATH` by design: Snap exposes it as `solidcraft.cli`, and Flatpak runs it as `flatpak run --command=solidcraft-cli io.tangencylabs.solidcraft`; use those as the client's `command` (with `mcp` as the arguments).

The quickest way: **Help > Connect AI assistants…** in the app, or

```sh
solidcraft-cli mcp setup            # every client found on this computer
solidcraft-cli mcp setup --dry-run  # show what it would write, change nothing
solidcraft-cli mcp setup --client opencode --live
```

(`mcp install` is the same.) It adds a `solidcraft` server, using the full path of the
`solidcraft-cli` that runs it, so nothing has to be on `PATH`. A client counts as installed when its
configuration folder exists, and no client program is started. Supported:

| `--client` | Configuration file |
| --- | --- |
| `opencode` | `~/.config/opencode/opencode.json` (or `.jsonc`) |
| `claude-desktop` | `%APPDATA%\Claude\claude_desktop_config.json`, `~/Library/Application Support/Claude/`, `~/.config/Claude/`, and the Microsoft Store package's folders (`%LOCALAPPDATA%\Packages\Claude_…\LocalCache\Roaming\Claude` and `%LOCALAPPDATA%\Claude-Data\claude_…`) |
| `claude-code` | `~/.claude.json` (user scope `mcpServers`) |
| `cursor` | `~/.cursor/mcp.json` |
| `codex` | `$CODEX_HOME` or `~/.codex`, `config.toml` (CLI, IDE extension and desktop app) |
| `gemini` | `~/.gemini/settings.json` |
| `copilot` | `~/.copilot/mcp-config.json` (GitHub Copilot CLI) |
| `windsurf` | `~/.codeium/windsurf/mcp_config.json` |
| `zed` | Zed's `settings.json` (`context_servers`) |
| `vscode` | VS Code's user `mcp.json` |

Only the `solidcraft` entries change; everything else in the file (other servers, comments, order)
stays as it was. Updates replace the file atomically and keep the previous version as `<name>.bak`.
A failed write leaves the configuration intact. A file that does not parse is left alone.
Setup also checks for changes since it read the file and refuses a stale edit. This check narrows
the race with another program writing its settings; it cannot exclude a write after the check.
After an update moves the program, running setup again only refreshes the path of an entry it wrote.
An entry you changed (extra arguments, another program) is left as you have it. `--live` also adds `solidcraft-live`, which bridges to the open app (port
7878, see below). Restart the client afterwards.

SolidCraft also does this by itself: when the app starts it adds the `solidcraft` entry to each
installed client (and refreshes its path after an update), and says once which clients it
connected. It never touches an entry you changed. **Settings > Assistant > Make SolidCraft
available to AI apps on this computer** turns it off, which removes the entries it added. Runs
with `--control` or `SOLIDCRAFT_CONTROL_PORT` (automation) leave your clients alone.

To configure a client by hand instead, these are the entries. OpenCode (`opencode.json`):

```json
{
  "mcp": {
    "solidcraft": { "type": "local", "command": ["/path/to/solidcraft-cli", "mcp"], "enabled": true }
  }
}
```

Claude Code (project `.mcp.json`, or `claude mcp add solidcraft -- solidcraft-cli mcp`; a setup
added under the previous name keeps working, see the [compatibility notes](https://github.com/bherbruck/solidcraft/blob/main/docs/compatibility.md#mcp)):

```json
{
  "mcpServers": {
    "solidcraft": { "command": "solidcraft-cli", "args": ["mcp"] }
  }
}
```

If a terminal doesn't find `solidcraft-cli` (older Windows installers don't put its folder on
`PATH`; see below for where it is), give its full path (by default
`C:\Program Files\SolidCraft\solidcraft-cli.exe`):
`claude mcp add solidcraft -- "C:\Program Files\SolidCraft\solidcraft-cli.exe" mcp`.

Claude Desktop (`claude_desktop_config.json`), bridged to a running app:

```json
{
  "mcpServers": {
    "solidcraft": { "command": "/path/to/solidcraft-cli", "args": ["mcp", "--connect", "127.0.0.1:7878"] }
  }
}
```

On Windows the installer puts `solidcraft-cli.exe` next to `solidcraft.exe` in
`C:\Program Files\SolidCraft` (the portable zip has both too). Give the full path, with each
backslash doubled in JSON. This configuration declares two servers: `solidcraft` models
headless (no window; steadier for timings), `solidcraft-live` drives the app you have open, so
you can watch the agent model. `--allow-path` names a folder where the agent may save and
export; it must already exist.

```json
{
  "mcpServers": {
    "solidcraft": {
      "command": "C:\\Program Files\\SolidCraft\\solidcraft-cli.exe",
      "args": ["mcp", "--allow-path", "C:\\Users\\NAME\\SolidCraft-Agent"]
    },
    "solidcraft-live": {
      "command": "C:\\Program Files\\SolidCraft\\solidcraft-cli.exe",
      "args": ["mcp", "--connect", "127.0.0.1:7878", "--allow-path", "C:\\Users\\NAME\\SolidCraft-Agent"]
    }
  }
}
```

Start the app with its control channel for `solidcraft-live`, from PowerShell:
`& "C:\Program Files\SolidCraft\solidcraft.exe" --control 7878`, or once for every launch:
`setx SOLIDCRAFT_CONTROL_PORT 7878`.

Open `claude_desktop_config.json` with Claude Desktop's **Settings > Developer > Edit Config**
rather than by its path: the Microsoft Store (MSIX) build of Claude Desktop can keep its data in
its own folders (`%LOCALAPPDATA%\Claude-Data\claude_…`, or in older versions
`%LOCALAPPDATA%\Packages\…\LocalCache\Roaming\Claude`) instead of `%APPDATA%\Claude`, and Edit
Config opens the file the app actually reads. `mcp setup` writes to each of these that exists.
Quit Claude Desktop completely (from the notification area) and start it again to load the servers.

### Agent skills

[`skills/`](https://github.com/bherbruck/solidcraft/tree/main/skills) holds six [Agent Skills](https://agentskills.io) for agents that model through this server:
- `solidcraft-modeling` covers building a new part.
- `solidcraft-sheetmetal` covers sheet-metal parts: base, edge and contour flanges, segments, hems, fold/unfold, flat patterns, DXF export, and bend tables.
- `solidcraft-editing` covers changing an existing design.
- `solidcraft-checking` adds checks for errors SolidCraft does not report, regression tests and porting, next to the other two.
- `solidcraft-mechanisms` covers assemblies: joints placed by world coordinates, motion links, closed loops such as actuators, contact sets and motion studies, checked against analytic values.
- `solidcraft-reporting` turns a problem the user hit into a bug report: it reproduces it in a fresh design, shrinks it to a minimal command script, checks the numbers with `measure` and a screenshot, and searches existing issues first.

They cover the workflow, the command shapes, how to verify with `measure`, and the known traps. With them an agent builds a part in a few `batch` calls and reads far less output. To install them for Claude Code, copy the folders into `~/.claude/skills/`; [skills/README.md](https://github.com/bherbruck/solidcraft/blob/main/skills/README.md) has the details.

The `skill_reference` tool returns all six skills from the copies built into SolidCraft, so an agent without file access can follow them: `{"skill": "solidcraft-modeling"}` returns its `reference.md` (or `SKILL.md` for skills without `reference.md`). `solidcraft-modeling`, `solidcraft-mechanisms`, and `solidcraft-sheetmetal` include `reference.md`, `solidcraft-checking` includes `reference/porting.md`, `solidcraft-reporting` includes `reference/report-template.md`, and every skill includes `SKILL.md` (editing uses modeling's reference). It never reads a path from disk, and an unknown skill or file is refused with the available choices. SolidCraft's own chat turns the agent's file tools off, so this is how its agent reads the skills there. The instructions the server sends at `initialize` point agents at `skill_reference` first, then say how to plan the numbers, build in a few `batch` calls and verify each stage with `measure`; the same pointer is in the system note SolidCraft's own chat gives its agent.

## Tools

| Tool | Arguments | What it does |
|---|---|---|
| `version` | none | The SolidCraft build answering the call: `{version, commit, mode}`. Connected sessions report the app's version and commit with `mode: "app"`; headless sessions report their own build with `mode: "headless"`. `commit` is `"unknown"` when unavailable, including builds without Git. This reads metadata without opening Help or returning diagnostics. Call it on its own, outside a batch. |
| `list_commands` | `filter?`, `prefix?`, `panel?`, `compact?`, `fields?`, `limit?`, `offset?` | The command catalog: id, label, tab/panel, shortcut, parameter docs, enabled now. `filter` matches id, label, tab and panel. `prefix` keeps the ids that start with it (`"sketch."`) and `panel` the commands of one whole toolbar panel or tab (`"Modify"`), both ignoring case. `compact: true` keeps only `id` and `label` of each entry, about an eighth of the size; `fields` keeps the keys it lists instead. `limit` and `offset` page the matches, and the reply becomes `{commands, total, offset, next_offset}` (`next_offset` is null on the last page). With none of these the reply is the whole catalog, about 350 KB. |
| `describe_command` | `id` | One command's parameter docs (`params`) and, for commands with a typed contract (every new command, and more of the older ones as they are converted), the JSON Schemas (2020-12) of its parameters (`input`) and of a successful result (`output`); `null` for the others. The same as `execute` `engine.describe {command}`. |
| `find_commands` | `query`, `limit?` (default 5, at most 25), `detail?` | The commands that best match the query's words, each with its parameters as a short signature (see [Core tools](#core-tools)). |
| `call_command` | `id`, `params?` | Run any command, its params checked against its schema first; a mismatch is refused naming the field and nothing runs. |
| `execute` | `command`, `params?`, `verbose?` (default true), `expect?` | Run any command with JSON parameters (`list_commands` shows them). Failures leave the design unchanged. A feature command replies with the feature (`feature`, `name`), every body (`bodies`) and the bodies it created, changed and removed (`created_bodies`, `changed_bodies`, `removed_bodies`). `verbose: false` uses the same compact reply as `batch`. `expect` checks the design after the command, as it does for `batch` (see below). |
| `batch` | `commands: [{command, params}]` or `path` (a script file, see below), `rollback?` (default true), `dry_run?` (default false), `report?` (default false), `verbose?` (default true), `timings?`, `profile?`, `coalesce_parameters?` (default false), `expect?` | Run steps in order, stop at the first error and undo the completed steps. The reply names the failing step (`failed.index`, `failed.command`, `failed.error`), every result before it, `rolled_back` (true only when a rollback was asked for and the design is where the batch started: its completed steps were undone, or nothing ran; false when `rollback: false` or when the design could not go back), `undone`, `applied` (the indices of the steps whose changes are in the design) and `not_run` (the steps never sent). Steps can all go through and still leave a feature failing: a `parameters.change` that makes an earlier feature fail goes through and lists the feature only in its own `errors` (#24349). The reply then adds `failing` ([{id, name, type, error, new_feature}]: the features that fail after the batch and did not fail before it, or did not exist), and the tool result is flagged `isError: true` with a first text block that names them, as an unmet `expect` is. The design stays as built (a dry run is rolled back as ever). An app that runs the whole batch in one request names them itself (an app from before this change does not); step by step, the server reads every feature's error (`document.inspect`, nothing measured) before the first step and after the last. A batch with a step that can open, start or switch to another design (`open`, `new_design`, `file.import`, `doc.recover`, a tab change), or a command this server does not know (a newer app's, sent step by step with `rollback: false`), reports no `failing`: the features at its end may belong to another design. With `dry_run: true`, every step runs normally (so `measure`, `inspect.clearance`, `inspect.interference` and other inspection steps see the simulated edits, and `expect` checks the simulated result before rollback) and then all document, model and undo/redo history changes are unconditionally rolled back via `edit.checkpoint` / `edit.restore_checkpoint`, leaving zero undo entry behind and adding `dry_run: true` and `rolled_back: true` to the reply (works both headless and bridged to the desktop app). Disk-writing and external commands (`save`, `export`, `file.save*`, `file.export*`, `file.send_to_slicer`, `file.open_in_easyprint`, `render.start`/`render.export`, `plugin.*`, `parameters.export`/`timeline.export_script`/`assembly.bom` with a `path`, and similar), application layout commands (`panel.*`/`layout.*`), `edit.restore_checkpoint` and `rollback: false` are refused before any step runs. If the checkpoint cannot be restored after a dry run, the call fails loudly with `dry_run: true`, `rolled_back: false` and `restore_error`. A step may name a tool instead of a command, with that tool's arguments as `params`: `set_parameter` (runs `parameters.change`; `value` or `expression`), `list_commands` (`engine.commands`, narrowed by its arguments as the tool narrows it), `describe_command` (`engine.describe`), `execute` (`{command, params}`), `measure` (`summary: true` summarised as the tool summarises it), `compare_picture` (`inspect.compare_picture`, numbers only: no overlay PNG), `inspect_design` (`document.inspect` with its `measure`, `timeline` and `bodies`: each sketch as its counts, not its full contents, and no joints), `undo`, `redo`, `export`, `save`, `open`, `new_design` and `crash_reports`. `screenshot`, `body_topology` (use `model.edges` and `model.faces`), `batch`, `check_parameters`, `pending`, `running` and `skill_reference` can't be steps, nor can `component.edit_in_place` and `component.finish_edit`, however a step names them. Run those two commands on their own. A desktop rollback batch stays within one design tab. It refuses `document.activate`, `view.next_tab`, `view.previous_tab`, `file.import`, `doc.open` (including the `open` tool with or without `new_tab: true`), and `file.new` with `new_tab: true` (including the `new_design` tool) before any steps run. Run these commands separately or use `rollback: false` to keep completed steps. A headless session or an app that receives the whole batch checks for missing or unknown command IDs before the first step (#5853). The MCP server also checks IDs before sending desktop steps one by one with rollback enabled. With `rollback: false` on that path, a command the app does not recognize stops the batch at its turn, and earlier steps stay applied. With `--param-check strict`, parameters that break a command's contract also fail preflight. A bridged server checks those contracts before it sends the batch. `verbose: false` keeps the reply small in large designs: feature steps leave out the full body list (`created_bodies`, `changed_bodies`, `removed_bodies` stay) and sketch steps the ids they repeat outside `created`. Bridged to an app that has `engine.batch`, the whole batch is one control request (one frame of the app). Older apps, and apps showing the agent cursor, get the steps one by one. `timings: true` adds `timings: [{index, command, ms}]` for every step run, the failing one included, and `total_ms`. `profile: true` also adds each step's `profile: {boolean_ms, tessellate_ms, other_ms}`, its time in kernel booleans, in tessellation and the rest. Steps are timed where they run: in the app when bridged. An app without `engine.batch` is timed step by step, without `profile`. `coalesce_parameters: true` sets each run of consecutive plain parameter edits (`parameters.change` or `set_parameter` with a name and a value, or `changes`) together, so the design rebuilds once per run instead of once per edit. Steps between runs see the design up to date. Each step keeps its own result (`coalesced`: the run's length), and the run is one undo step. The run skips the states between its edits, so an edit refused on its own can go through with the run's later ones. A refused run goes step by step, naming the refused step. `report: true` adds `report` to a reply that went through (with `dry_run: true` too: it is built from the simulated design before the rollback): `bodies` {`before`, `after`, `added`, `removed`, `renamed` ([{from, to, via: feature\|geometry}]), `changed`} where each changed body lists only the figures that moved, as {before, after, delta}: `volume_mm3`, `mass_g`, `area_mm2`, `center_of_mass` (with `distance_mm`), `bbox`, `faces`; `turned_or_mirrored: true` marks a body whose volume, area and face count are unchanged and whose inertia tensor about its centre of mass (`component.properties` of the root) keeps its invariants (trace, sum of principal 2 x 2 minors, determinant; relative 1e-6, the tensor comes from the mesh) while the tensor moved clearly (an entry by at least 1e-4 of the trace) or the centre of mass seen from the box's middle changed in the way a turn or mirror of the box onto itself changes it (same box sizes, same offset sizes). Second moments cannot tell a mirror from a turn, and a body symmetric under the turn or mirror is not caught; material moved inside a body (a hole a parameter shifts) is not flagged unless it happens to look like a turn or mirror of the box; a mirrored curved body may tessellate differently, so a flip can be missed, never falsely flagged; a placed copy, whose name is shared, is left unflagged. A name made by another feature is reported as one body removed and one added, not as changed. `features` and `joints` each give `newly_in_error` ([{id, name, type, error, new_feature}] for features, [{kind: conflict\|error, joint, name, why}] for joints), `no_longer_in_error` and `reason_changed` ([{.., before, after}], still in error for another reason); `tolerance`; `changed` (any difference); `unavailable` names a part that could not be read (a missing app stops the reads at the first). Placed copies share the feature ids of the bodies they show, so a rename found `via: feature` can pair a copy with the wrong body, and `via: geometry` may be a body deleted and an identical one created. Volumes, masses and areas are equal within a relative 1e-9 (absolute floor 1e-9), lengths within 1e-9 of the body's largest coordinate. It costs one measure and one `component.properties` of every body before the steps and one after (the second pass is skipped when `document.inspect`'s `revision` did not move), and nothing when `report` is false or absent: the reply is then unchanged. |

**Plugin tools.** After the built-in tools, `tools/list` lists every installed, enabled plugin's
entries as tools named `<plugin>.<entry>`, read afresh at each listing: a command entry with its
declared inputs as arguments, and an importer as "Open .ext files with Plugin name" with `path`
and `options`. Each has a `plugin` field (`{id, name, version, entry, kind, effect}`), and the
plugin's own description reaches the agent between `<plugin-text>` markers, as plugin text. A
call runs without the plugin's dialogs, under its existing grants, as one undo step; arguments are
checked as strictly as a command's; a missing grant or a `read` entry's refused import is an error
naming it, also as `structuredContent.plugin_error`. For revision-aware edits, use
`execute` with the namespaced command's `expected_design` precondition
([design revisions](plugins.md#design-revisions-and-notifications)). See [Plugins as tools for
agents](plugins.md#plugins-as-tools-for-agents).

Ordinary tool calls do not query plugin tools. A bridge queries `plugin.tools` only when the
app advertises `plugin_tools: true` in `control.capabilities`; older apps keep their built-in
tools without a plugin query. Plugin listings and plugin calls read the entries afresh.

**The selection** goes with every tool reply (but `running` and `pending`, which only report on an earlier request, and a reply that says a request is still running): when the user has something selected, the reply ends with one more text block, `[Selected in SolidCraft right now: N item(s). ...]`, in the format the chat's Attach selection sends (faces and edges with the names and indices the tools take, features and bodies by name, at most 64 items and the rest counted). Nothing is added when nothing is selected. The server reads it with the app's `document.selection`; an app from before it adds nothing.

**`expect`** on `batch` and `execute` turns the verify step into part of the build. An agent
computes the volume, body count or bounding box a stage should produce before building it;
instead of a `measure` call and a comparison by hand after every stage, it gives them to the
call: `"expect": {"volume_mm3": 59824.9, "tol": 0.002, "bodies": 1, "bbox": {"min": [0, 0, 0],
"max": [140, 90, 30]}}`. Every key is optional (at least one of `volume_mm3`, `bodies` and `bbox`);
`tol` is relative to the expected volume (default 0.002, so 0.2 %), and each bounding-box
coordinate must lie within 0.05 mm. Once the call has gone through, the server measures the
design the way `measure` does (the total volume of the closed bodies, the body count and the
box round every body) and the reply gains
`"expectation": {"ok": bool, "measured": {"volume_mm3", "bodies", "bbox"}, "expected": {...}, "mismatch": ["volume: measured 59680, expected 59824.9 (-0.24 %)", ...]}`.
On a mismatch the tool result is flagged `isError: true`, with the mismatch text as its first
content block and the reply as the second, so the model notices; the design is kept as built
(undoably, as ever), and the agent decides whether to undo, edit a feature (`timeline.edit`) or
carry on. A batch that fails is not measured, and an `expect` the tool cannot use (an unknown key,
a value of the wrong type, a negative `tol`, a `bbox` without three coordinates a side) is
refused before anything runs. `expect` is an argument of the tool, not a key of a step: a step
carrying one is treated as any step with a key the batch does not know. Volume and body count
say nothing about which kernel built the design, which is the point: the check holds whatever
builds it.
| `inspect_design` | `measure?` (default true), `sketches?` (default true), `joints?` (`true`: the default, every joint; `"summary"`: every joint but the rigid joints holding an imported assembly's contents, which `joint_summary` counts; `false`: no joints), `timeline?` (`true`: the default; `"summary"`: each feature as `id`, `name` and `type`, with `error`, `warning`, `suppressed` and `rolled_back` only when it has them; `false`: no timeline), `bodies?` (`true`: the default; `"names"`: only the body names, nothing measured; `false`: no bodies); with [compact output](#compact-output) `sketches?` (names or ids, `true`, or `false` / `"summary"`: the default) and `bodies?` also takes a list of names | On a design of hundreds of features and bodies, `timeline: "summary"` and `bodies: "names"` (or `false`) keep the reply small enough for an agent's tool output. Design properties (`metadata`: project, author… and other tools' keys; set them with `execute` `document.metadata.set`), parameters, timeline (type, suppressed, rolled back, error, warning, timing), bodies (volume, area, centre of mass, bbox, face/edge/vertex counts, visible; `removed_later: true` while a sketch is being edited on a rolled-back timeline and a later feature deletes the body, which is then not shown), sketches (curves, points, constraints, profiles, DOF, solve status, visible), joints when the design has any (as `joint.inspect` gives them: each origin's occurrence, component and path, the snap as saved, the feature, face, edge or sketch curve (`sketch: {id, name, curve}`) its persistent names refer to, `resolves` and the `error` when it is lost; kind, offset, angle, flip, values, limits, expressions, motion links; `execute` `joint.inspect {joint}` gives one joint; with `joints: "summary"` the rigid joints that hold an imported assembly's contents together, one per placement, are left out, and `joint_summary` (`joints`, `by_type`, `suppressed`, `rigid_groups: [{component, name, joints, members}]`, the 20 largest, and `more_rigid_groups: {groups, joints}` counting the rest) counts them instead, or, when it can't be had, is `{omitted, error}`: what was left out and why: `execute` `joint.list` with `exclude_rigid_groups`, `moving_only`, `kinds`, `occurrences` or `dof_free_only` narrows the full list the same way), selection, undo depth. Hide helper sketches, bodies or construction planes with `execute` `browser.visibility` (`{items, visible}` or `{folder, visible}`), and joint glyphs with `{joints: [id or name], visible}` or `{folder: "joints", visible}` (a hidden joint still constrains and drives; `joint.list` reports each joint's `visible`). |
| `measure` | `body?` or `items?`, `summary?` (default false), `within?`: {min, max}, `mode?`: intersects (default) or inside | Area (mm²), bbox, topology counts and `closed` per body. Volume (mm³), volume centre of mass, density and mass are reported only for closed, consistently oriented bodies (null or omitted for open surfaces). Volume/mass totals skip open bodies; `total.open_bodies_skipped` gives their count. Area and topology totals include all bodies. With `items` (one or two selections as `execute` takes them: `face`, `edge`, `vertex`, `sketch_curve`, `profile`; or 3 to 64 round edges or cylinder faces, for their spacing), the picked geometry instead: faces and edges need only `type`, `body` and either `point` or `index` (from `model.faces` / `model.edges`). See below. `summary: true` keeps one short object per body (`name`, `volume_mm3`, `bbox: {min, max}`, `faces`, `closed`; a body that could not be measured keeps its `error`), `body_count` and `total.volume_mm3`, nothing else: what a stage check against computed numbers needs, at a fraction of the size. It applies to the bodies reply, not to `items`. With `within`, measure only bodies whose world-coordinate bounding boxes overlap or touch the specified box (mm); `mode: "inside"` requires complete containment. Totals cover only matching bodies. |
| `body_topology` | `body`, `faces?` (`all`, `cylinders`; default `all`) | Edges (index, midpoint, length, ends) and faces (index, name, area, centroid, normal, `point`, and for a cylindrical face its `cylinder`: `origin`, `axis`, `radius`; `surface_type`: `plane`, `cylinder`, `cone`, `sphere`, `torus`, `spline` or `other`, as the kernel recognises the face; for a cone, sphere or torus face its `cone`: `apex`, `axis`, `half_angle_deg`, its `sphere`: `center`, `radius`, or its `torus`: `center`, `axis`, `major`, `minor`). An edge midpoint is the `[x,y,z]` that picks that edge for fillet and chamfer. A face's `point` lies on it and picks it (its centroid may not: that of a face with a hole is in the hole); a face's `name` picks it for the commands that take faces (`face.delete`, `solid.shell`, `solid.draft`, `solid.offset_face`, `solid.split_face`, `solid.replace_face`, and `face` of `sheet.convert`). `faces: "cylinders"` replies `cylinders` instead of `edges` and `faces`: one entry per cylinder, `{radius, origin, axis, extent, names}`, the halves the kernel splits a cylinder into merged (same radius, same axis line; `origin` and `axis` as the first half's `cylinder` gives them), `extent` the `[min, max]` distance along `axis` from `origin` that the body's points on the cylinder span (the faces' `point`s and the ends of the edges lying on it; left out when none were found), and `names` the merged faces' names, any of which picks the face. Enough to check where every hole and boss is, in a few lines instead of the whole topology. |
| `set_parameter` | `name`, `value` or `expression` (number or expression), `unit?`, `comment?` | Create or change a user parameter and recompute. `expression` is another name for `value` (the one `parameters.change` uses): give one of them, or both only when they agree; neither, or two that differ, is an error. Reports `recomputed` (features rebuilt), `restored` (features whose earlier result for the same inputs was reused, e.g. a value set back) and features that now fail. An expression `new_name = expression` renames the parameter as it sets it; in any other tool's expression parameter it adds the user parameter `new_name` and the input uses it (`defined`, `definitions` in the reply). |
| `check_parameters` | `set: {name: value}` (a number or an expression each, as `set_parameter`'s `value`), `report?` (`measure`, `cylinders`, `errors`; default all three), `bodies?` (a list of body names: only those are measured and their cylinders listed; default all), `summary?` (`measure` as the `measure` tool's `summary: true`; default false) | Try parameter values without keeping them: one `edit.checkpoint`, every value set in one `parameters.change {changes}` (one rebuild; an app without `changes` gets one change per name), the reports read, then `edit.restore_checkpoint`, so the design, its parameters and its undo history are exactly as before. The reply has `values` (each parameter's value with the tried expressions in), `recomputed`, `measure` (volume, bbox, bodies and faces per body, as the `measure` tool reports them), `errors` and `warnings` (the features that fail or warn: `{feature, name, error}`) with `parameter_errors` (the parameters that don't evaluate), `cylinders` (every cylindrical face of every body as `{body, radius, origin, axis, faces, name, area}`; the halves a kernel splits one cylinder into are one entry, `origin` is the axis point closest to the world origin and `axis` points so that its first non-zero component is positive) and `restored: true`. On a large design, `bodies` with the bodies a change touches and `summary: true` keep the reply small. A name the design has no parameter of, a value that is not a number or a string, an expression that does not evaluate, an unknown report item or a `bodies` that is not a list of names is an error, and nothing changes; a body name the design does not have after the change is an error after the design is put back. If the checkpoint cannot be restored the call is an error with `restored: false`, `restore_error` and a note that the tried values are still in the design: set them back before saving. Replaces the loop `set_parameter`, `measure`, `body_topology`, `set_parameter` back, which cost every agent session three to five calls and up to 16 s of rebuilds. Not a `batch` step. |
| `screenshot` | `view?` (iso, top, front, back, bottom, left, right, home, fit, or a named view saved with `view.save`), `camera?` (`{target, yaw, pitch, distance, fov?}`, as `view.apply`), `path?`, `width?`, `height?`, `source?` (window, model), `grid?`, `axes?` | A PNG image content block. Headless: a render with the viewport's pipelines on a headless GPU device (see `solidcraft-cli gpu`; with no adapter, the CPU rasterizer, without analysis colours), fitted to the model, or from the named view or camera; the reply's `renderer` says which (`gpu`, `gpu-software`, `cpu`, with a `warning` for `cpu`). Bridged: the app window (default) or a model render with the app's camera; a named view or camera moves the app's viewport there first (`execute` `view.apply` does the same without a screenshot). `grid: false` and `axes: false` leave the ground grid (it lies on Z 0 and cuts through a part that straddles it) and the origin's axes out of a model render; axes hidden with `browser.visibility` stay out whatever `axes` says. Bridged, a screenshot that gives `grid` or `axes` is a model render, which follows the app's Grid and Origin switches for what it does not give; `source: "window"` with either is an error. A window that is minimised or on another macOS Space presents no frame: with no `source` the reply is a model render and says so (`fallback`); `source: "window"` is an error saying why, at once. Agents that don't need the app's chrome can ask for `source: "model"`. |
| `compare_picture` | `reference`, `view?`, `camera?`, `bodies?`, `crop_px?`, `crop_fraction?`, `part_fills_crop?`, `fit?` (width, height, both; default width), `rows?` | Compare the model's outline with the part in a reference picture (a PNG or JPEG inside the server's folders, read through the same path rules as `screenshot`). A JPEG's EXIF orientation is applied, so a phone photo is measured as every viewer shows it (#19138). The compare is outline only: holes are not compared — both the picture's and the model's holes are filled. The model's outline is `inspect.silhouette` seen from `view` (default front) or `camera`; the picture's part is found by growing the background in from the border through small colour steps, filling holes and keeping the largest piece, so a backdrop's shading stays background and labels on a board drop out; a part touching the border, a white part on a light grey backdrop, and a part on a transparent background all separate. `crop_px` (`[x, y, w, h]` in pixels) or `crop_fraction` (the same as fractions 0..1) takes one view off a board; with `part_fills_crop: true` the crop box is the part itself and no background search runs, for a crop that tightly frames the part; `fit` names the dimension the one uniform scale comes from, never stretched per axis (`both` scales by width and reports `aspect_mismatch`). Returns an image content block (the overlay PNG: model red, picture blue) and text: `overlap` (0..1) and the model's top, bottom, left and right edges against the picture's in mm at nine stations, positive where the model reaches past the picture, null where a station misses one of the two. As a `batch` step it runs `inspect.compare_picture` without the overlay. |
| `export` | `path`, `format?` (step, stp, iges, igs, 3mf, 3mf-tagged, stl, stla, obj, glb, usd, usda, usdc, usdz, 3dm, urdf, mjcf, sdf), `bodies?`, `quality?` (standard, fine, finest; default standard), `chord?` (mm, 0.001–1000; instead of quality), `writer?` (STEP and IGES: solidcraft, the default, or cadmpeg), `lay_on_print_faces?` (STL, ASCII STL and 3MF, default false), `mesh_prefix?`, `place_meshes?`, `effort?`, `velocity?`, `hierarchy?`, `mimic?`, `physics?` (OpenUSD, default false), `render_setup?` (OpenUSD, default none), `images?` (URDF and OpenUSD, default false), `purpose?` (OpenUSD: interchange, the default, or distribution), `exact_brep?` (OpenUSD, default from `purpose`) | STEP, IGES, 3MF or mesh export; GLB writes binary glTF in metres with Y up, with each body's colours, metallic, roughness and opacity (alpha blended when not opaque) and the Glass a render setup gives it (glTF transmission, IOR and volume), and each occurrence a named node holding its part's bodies (`hierarchy: false`: every body flat in world coordinates, as 0.40 did); URDF writes the whole assembly with its meshes next to it, or where `mesh_prefix` points with `place_meshes` (`docs/urdf.md`), and MJCF (`format: mjcf`) the same assembly as a MuJoCo model (`docs/mjcf.md`); OpenUSD writes each body's exact shape beside its mesh, the assembly as prims; Rhino (`3dm`, Rhino 8) writes each body where the design shows it, as its exact shape when every face is planar and every edge straight, else as its mesh, with warnings for what the file leaves out. OpenUSD's `physics: true` also writes the joints, grounded parts and each component's mass as physics, for a simulator. `render_setup` names the saved render setup whose image textures a `.usdz` package holds. `images: true` also writes the pictures shown on the model (OpenUSD: in a `.usdz` package only). OpenUSD's `purpose: distribution` writes meshes only, with the pictures shown on the model (`images` then defaults to true and `exact_brep` to false); a given `images` or `exact_brep` overrides the purpose. `writer: cadmpeg` writes STEP and IGES through cadmpeg instead of SolidCraft's own writers. `lay_on_print_faces: true` writes each body that has a print face (`body.print_face`) laid on it, as a slicer export lays it, and the reply's `print_faces` names the bodies laid; other formats refuse it. |
| `undo`, `redo` | — | Undo / redo one change. |
| `pending` | `id?`, `ack?` | Bridged: the result of a request that was still running when its call returned (an error starting `still running:`), waiting up to 60 s for it; `done: false` while it runs (call again), `pending: null` when nothing runs. A reply the app kept after the request finished (there for 15 min under its request id) is returned too, also after this server lost the request's record. Given `id` (the one the `still running:` error or `running` named), it reads that kept reply from the app itself, from any server: the request's own result, or its error as this call's error; with `ack: true` the app forgets it. See [Long-running requests](#long-running-requests). |
| `crash_reports` | `id?`, `limit?` | The crash reports on this computer, newest first; with `id`, the whole report (backtrace, command, recent commands, `design_path`/`replay_path`). See [crash-reports.md](crash-reports.md). |
| `skill_reference` | `skill`, `file?` (default `reference.md`, or `SKILL.md` if absent) | Read a bundled skill document. Skills: `solidcraft-modeling`, `solidcraft-sheetmetal`, `solidcraft-mechanisms`, `solidcraft-editing`, `solidcraft-checking`, `solidcraft-reporting`. |
| `running` | - | What the app is running or has queued, for every client (`control.running`, see [control-protocol.md](control-protocol.md#limits)): each request's connection and id, method, command id or a batch's step count, `running_s` and `queued`, never its parameters. Answers at once while the app is busy, also while another call from this client, such as a long `batch`, is still waiting for its reply: bridged, it is then asked on a connection of its own (its `self` marks no request) and its reply comes before that call's. Ask it when a call timed out before sending a change again. Headless: always `{"running": []}`. |
| `new_design` | `name?`, `new_tab?` | Start an empty design. With `new_tab: true` in the desktop app it opens in a tab of its own and becomes the active design, and the design that was open stays open; the reply names it (`document_id`). Every later call acts on the active design. `execute` `document.list` lists the open designs and which is active, and `execute` `document.activate {document_id}` shows one ([design tabs](control-protocol.md#design-tabs-and-the-active-design)). When `document.list` says `start_page: true`, the File / Start page covers the design: `document.activate` with the active design's id brings it into view before you tell the user it is on screen. |
| `cancel` | — | Bridged: cancel this server's request that was still running in the app when its call returned (`control.cancel`, see [Cancelling a request](#cancelling-a-request)). Headless: an error, as nothing is ever left running. Not a `batch` step. |
| `open` | `path`, `new_tab?`, `up?`, `names?`, `geometry?`, and for a KiCad board `thickness?`, `components?`, `copper?`, `silkscreen?`, `color?`, `representation?` | Open a `.sc` design (or a `.solidcraft` one from an earlier release), a STEP file (`.step`/`.stp`) as a new design holding its bodies (an Import base feature), a 3MF/STL file as mesh bodies, or a KiCad board (`.kicad_pcb`, or the project's `.kicad_pro`) with its copper, silkscreen and component models; the KiCad options are `doc.open`'s own, the same as `execute` with `doc.open` takes, and the reply's `warnings` name each component model that could not be read, and why. With `new_tab: true` in the desktop app the file opens in a tab of its own and the design that was open stays open. Unlike `new_design`, its reply does not name the design: `execute` `document.revision` gives the id of the design that is active, `document.list` shows which design is active (a person busy in a dialog or tool at the window gets the new tab behind the active one), and `execute` `document.activate {document_id}` shows it before you edit. |
| `save` | `path?`, `format?` (container, json), `overwrite?` (default false) | Save the design (to its current file without `path`). A save over a design file that another program or computer changed since it was opened or saved is refused; `overwrite: true` replaces it. |

The `export` tool and an `export` step in `batch` take the same mesh options:

- `quality` chooses `standard`, `fine` or `finest` (default `standard`). The chord tolerance is
  2e-4, 5e-5 or 1e-5 of each body's bounding-box diagonal, with a minimum of 0.001 mm.
- `chord` sets one chord tolerance for every body, in mm, from 0.001 to 1000 inclusive.
  A coarser tolerance gives fewer triangles. For example,
  `export {"path":"robot.urdf","chord":0.05}` requests a 0.05 mm tolerance for the link meshes.

These options control meshes for STL, ASCII STL, OBJ, 3MF, 3MF-tagged, GLB, OpenUSD, Rhino,
URDF and SDF. Set either `quality` or `chord`; setting both is refused. Omit the unused key.
Exporter plugins do not take these options. See [URDF export](urdf.md) for link meshes and
computed physical properties.

`measure` with `items` reports each item under `items` (`length_mm`, `area_mm2` or `position`).
A circle, arc, hole or other cylindrical face also gives `diameter`, `radius`, `center` and
`axis`, with `circumference` when it goes all the way round, or `arc_length` and `angle_deg`
for an arc; `round` says which (`circle`, `arc`, `cylinder`). A slot (a sketch profile of two
half circles and two lines, or one half-cylinder end of a slot in a solid) gives `slot`:
`width`, `center_distance` and `overall_length`. With one item these fields are repeated at
the top level. With two items:

- `min` (also `distance_mm`, with `from`, `to` and `delta`): the closest distance;
- `max` (with `max_from`, `max_to`): the farthest distance;
- `center_distance` (with `center_from`, `center_to`): when an item is round, from its centre
  or axis: axis to axis for parallel axes, the closest distance between the axes otherwise,
  and axis to plane, line or point;
- `measure`: the distance the Measure panel shows first (`center` where there is one, else `min`);
- `angle_deg` between two planar faces or straight edges.

With three or more items, all round (circle or arc edges, cylinder faces) and with parallel
axes, as holes along a row or round a bolt circle, the reply has `spacing` instead, measured
centre to centre in the plane through the first item's centre square to its axis:

- `pattern`: `line` (the centres are on one line), `circle` (on one circle) or `none`;
- `order`: the items (indices into `items`) in order along the row, from the end item given
  first, or round the circle about the first item's axis, from the first item; for `none`, as given;
- `gaps` (with `gap_points`, each gap's two centres): the distance between each neighbouring
  pair in `order`; a circle has one more, from the last back to the first;
- `span`: from the first centre in `order` to the last;
- `even`, `pitch` and `odd_gaps`: whether every gap is the same; the gap when they are, else
  the gap most of the others share (absent when no two are the same); and the gaps (indices
  into `gaps`) that differ from it, as where a hole is left out of a row;
- for a circle: `pcd` (the pitch-circle diameter), `pcd_center`, `angle_deg` (the angle at the
  centre for each gap) and, when the gaps are even, `angle_pitch_deg`.

Items that are not all round, axes that are not parallel and two items on one centre are refused.

Earlier fields are unchanged, so older scripts keep working.

To select geometry in the view, use `execute` `select.set` with
`{"items":[{"type":"face","body":"Body1","point":[5,5,10]}]}` (or `"type":"edge"`).
The point is in world millimetres and uses the same proximity tolerance as Measure. An
`index` can replace the point; the command then supplies a point on that face or edge,
including curved faces and placed components. Existing selections with both fields keep
their index and point. Missing geometry or an invalid partial pick leaves the entire
selection unchanged, including with `"add":true`. `inspect_design` reports the completed
selections with both fields.

To change a feature after it is made, read its definition with `execute` `timeline.inspect`
(`{feature}`: id or name) and change fields with `timeline.edit` (`{feature, set}`; e.g.
`{"extent": {"distance": "30"}}`). The fields per feature type are listed in the book's
*Solid features* chapter.

To observe changes without reading the whole design again, `execute`
`document.revision` answers `{document_id, revision}`. Its numeric observation revision
also follows visibility and uncaptured positions. The document identity belongs to the
open document's session; opening or importing a design creates a fresh identity,
including when reopening the same file. Revision-aware plugin edits use the session's
design-state token, whose revision is an opaque string. Saving preserves that token;
each committed edit, undo and redo creates a fresh one. Neither token field is saved
in authored document content or undo snapshots; see
[design revisions](plugins.md#design-revisions-and-notifications).
See [control-protocol.md](control-protocol.md#following-the-design).

To compare design proposals with several parameter edits each, call `execute` with
`inspect.parameter_variants`. It rebuilds a separate copy for each candidate. A direct call
connected to the desktop window can run on a worker, like a long measurement. Use the
baseline and each result's `metrics` to compare
volume, mass and body count; check `ok` and `diagnostics` before applying any candidate.

```json
{"command": "inspect.parameter_variants", "params": {"variants": [
  {"name": "Lighter", "set": {"width": "45 mm", "thickness": "4 mm"}},
  {"name": "Wider", "set": {"width": "75 mm", "thickness": "6 mm"}}
]}}
```

Apply the selected values separately with `parameters.change {changes}` if you intend to
edit the design. Use `describe_command` for the input and output schemas.

### Resources, subscriptions, prompts, and completions

In addition to tools, the MCP server exposes read-only resources, resource templates, subscriptions, workflow prompts, and argument completions:

- **Static resources** (`resources/list`):
  - `solidcraft://design` (`application/json`) — full `document.inspect` JSON with measurements.
  - `solidcraft://commands` (`application/json`) — the complete engine command catalog as JSON.
- **Resource templates** (`resources/templates/list`) for targeted reads without dumping the whole design:
  - `solidcraft://body/{name}` — geometry, physical properties, and component of one body.
  - `solidcraft://sketch/{name}` — plane, DOF, curves, points, constraints, and profiles of one sketch (by name or feature id).
  - `solidcraft://feature/{id}` — definition, inputs, and error/warning state of one timeline feature (by numeric id or name).
  - `solidcraft://command/{id}` — parameter docs and input/output JSON Schemas for one command.
  - `solidcraft://skill/{skill}/{file}` — any bundled skill Markdown document (for example `solidcraft://skill/solidcraft-modeling/reference.md`).
- **Workflow prompts** (`prompts/list`, `prompts/get`) grounded in the bundled skills:
  - `model-part` (`part?`, `material?`) — plan, build in staged batches, and verify a new parametric part.
  - `edit-design` (`goal?`, `target?`) — map an open design and apply parametric in-place edits.
  - `check-parameters` (`parameters?`, `ranges?`) — sweep driving parameters without mutating the saved design.
  - `diagnose-feature` (`feature?`) — inspect failing or warning timeline features and apply a minimal fix.
  - `assembly-clearance` (`occurrences?`, `joint?`) — verify grounding, static clearances, and motion interference.
- **Autocompletion** (`completion/complete`): completes template variables (body names, sketch names, feature ids/names, command ids, skill names and files) and prompt arguments (including prioritizing failing or warning features first for `diagnose-feature`).

#### Resource subscriptions

The server advertises `"resources": {"subscribe": true, "listChanged": true}` in its `initialize` capabilities so clients can follow changes with `resources/subscribe` and `resources/unsubscribe`:

- **`resources/subscribe`** (`{"uri": "solidcraft://design"}`) registers the URI for the current
  session and returns `{}`. Re-subscribing an already subscribed URI is idempotent. Missing or
  non-string/empty `uri` values fail with JSON-RPC `-32602` (`Invalid params`); unknown URIs fail
  with `-32002` (`Resource not found`). Each session allows at most 256 concurrent subscriptions
  (exceeding the limit returns `-32602`).
- **`resources/unsubscribe`** (`{"uri": "solidcraft://design"}`) removes the URI from the session's
  subscriptions and returns `{}` (idempotent for known URIs that are not currently subscribed;
  `-32602` for missing/invalid `uri`, `-32002` for unknown URIs).
- **`notifications/resources/list_changed`** (`{"jsonrpc":"2.0","method":"notifications/resources/list_changed"}`)
  is emitted when the active design identity changes (`new_design`, `open`, or switching tabs) or
  when the set of bodies, sketches, or features changes (for example after `execute`, `batch`,
  `undo`, or `redo`).
- **`notifications/resources/updated`** (`{"jsonrpc":"2.0","method":"notifications/resources/updated","params":{"uri":"solidcraft://design"}}`)
  is emitted for each subscribed design resource affected by a revision change (including parameter
  edits that keep the same bodies and features). Static resources unaffected by design edits, such
  as `solidcraft://commands`, do not receive spurious `updated` notifications on design edits.
- **No spurious notifications:** read-only calls (`inspect_design`, `measure`, `body_topology`,
  `list_commands`, `describe_command`, `version`, `running`, `pending`, `skill_reference`,
  `crash_reports`), failed edits, rolled-back batches, and `check_parameters` leave the design
  revision unchanged and emit neither notification.
- **Live desktop changes (`--connect`):** once initialized or subscribed, `solidcraft-cli mcp`
  also observes `document.revision` on the connected desktop app while idle, so edits made directly
  in the SolidCraft window or by the built-in Assistant emit `notifications/resources/list_changed`
  and `notifications/resources/updated` without waiting for the next MCP tool call.

```text
→ {"jsonrpc":"2.0","id":1,"method":"resources/subscribe","params":{"uri":"solidcraft://design"}}
← {"jsonrpc":"2.0","id":1,"result":{}}
→ {"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"execute","arguments":{"command":"solid.box","params":{"length":10,"width":10,"height":10}}}}
← {"jsonrpc":"2.0","id":2,"result":{"content":[{"type":"text","text":"..."}]}}
← {"jsonrpc":"2.0","method":"notifications/resources/list_changed"}
← {"jsonrpc":"2.0","method":"notifications/resources/updated","params":{"uri":"solidcraft://design"}}
→ {"jsonrpc":"2.0","id":3,"method":"resources/unsubscribe","params":{"uri":"solidcraft://design"}}
← {"jsonrpc":"2.0","id":3,"result":{}}
```

Errors: an unknown tool or arguments that don't match the tool's schema are JSON-RPC
`-32602` errors (an unknown argument's error lists the tool's arguments); an engine failure
(bad command parameters, a feature that fails) is a tool result with `isError: true` and the
engine's message, which the model can read and correct.

### Long-running requests

The app answers a control request that runs longer than 60 seconds (a big fillet, say) with
"still running" ([control-protocol.md](control-protocol.md#limits)); it has not failed, and was
not cancelled. The bridged server then keeps the connection, where the reply will come, and
asks the app (`control.pending`) every half second for up to 240 seconds more, saying on stderr
how long it waits; when a client supplies `_meta.progressToken` (string or integer) on a `tools/call`
request, the server also emits standard MCP `notifications/progress` notifications during `control.pending`
waits and per-step `batch` runs (when `_meta.progressToken` is absent, no progress notifications are
sent). When the request finishes, the tool call returns its real result. If it still
runs after that, the tool call fails with an error starting `still running:` that names the
request and says what it still does: it will still apply when it finishes, or will still write
the file (an export or a save: the design does not change), or only reads (nothing changes). Don't
send it again: call the `pending` tool, which waits up to 60 seconds for its result each time, or
`cancel` it ([Cancelling a request](#cancelling-a-request)). Any other tool call first waits up to 60 seconds for it too, and is not sent while it still runs
(so nothing is queued to apply unseen behind it); a request that finishes in that wait keeps its
result for `pending`. A finished request's reply is also kept **in the app** for 15 minutes under
its request id, so `pending` still answers after the bridge's own record of it has gone, and the
`still running:` error names that id (`control.result {"id": 7}`, [control-protocol.md](control-protocol.md#limits)).
`pending {id}` reads that reply directly, from any bridge (a freshly started server too): it
answers with the request's own result, or its error as the call's error, and `pending {id, ack:
true}` forgets it.
If the connection to the app is lost meanwhile, the result is lost with it unless the app kept it
(kept under the request id for 15 minutes: `pending {id}` from a new server reads it back);
`pending` says so when it is gone: inspect the design before sending a change again.

So a single tool call may block for up to 300 seconds (the app's 60 s wait plus 240 s of polling)
before it returns `still running:`, and a call made while an earlier request still runs for up to
60 seconds more. An MCP client needs a per-call timeout above that (say 330 s) to see that error;
a client that gives up sooner only sees its own timeout, though the request goes on running in the
app: then call `pending` (or `inspect_design`) before sending anything again.

A `batch` step that is still running stops the batch like a failure. Its rollback first waits for
the step (as above), so a restored checkpoint takes the step back too; if it still runs, the
reply says `rolled_back: false`, marks the step `still_running` and lists it in `applied`, as it
will apply when it finishes.

`batch` rollback goes back to an engine checkpoint (`edit.checkpoint`) taken before the first
step. It restores the design (including drawings), the active sketch, the open drawing and the
undo history. A checkpoint that a step takes stays after a successful batch. A rollback uses it
up. An older app without checkpoints undoes as many steps as the batch added to its undo history.

Connected to the desktop app, rollback applies within one design tab. With rollback enabled,
the server refuses `open` (`doc.open`), `file.import`, `document.activate`, `view.next_tab`,
`view.previous_tab`, and `file.new` (or `new_design`) with `new_tab: true` before any steps run.
Run those commands separately, or use `rollback: false` to keep completed steps.
If the desktop batch endpoint is unavailable or the request is too large to send in one call,
the MCP server must recognize every command before it runs a rollback batch step by step.
Use an MCP server that recognizes the command, run it separately, or use `rollback: false`.
A checkpoint restores the design data across `file.new` in the same tab or a headless
`doc.open`, while the file path follows the current session.

A long batch, such as a polyline of hundreds of points, can be written to a JSON file and run with
`path` instead of `commands`, so the steps don't have to go through the chat. The file holds an array
of steps or `{"commands": [...]}`, the format `solidcraft-cli run` takes and `solidcraft-cli script`
writes. The server reads it (at most 32 MB), within the folders the agent may use, and runs the steps
as if they had been sent inline: the same tool steps, rollback and reply. `path` and `commands` can't
both be given, and a file that can't be read, isn't JSON or has no steps fails before anything is sent.

### Cancelling a request

A request the app is still running when its call returns (an error starting `still running:`) has
not failed and was not cancelled. `cancel` cancels it at once, without first waiting for it as
other calls do, on the connection it was sent on (`control.cancel`,
[control-protocol.md](control-protocol.md#cancelling-a-request)):

- still waiting its turn in the app: removed, it never runs (`outcome: "removed"`);
- a design change or an export computing off the app's window thread (Preferences > AI > Keep the
  window responsive while agents run commands): stopped, nothing of it applied (`outcome:
  "stopped"`; an export's file may still be written). The work stops early in the background;
- already applying on the window thread, or a file being opened: a tool error starting
  `cannot be cancelled:`. It will still finish; inspect the design before sending it again;
- already finished: `cancelled: null` with its reply.

Once it is removed, stopped or finished, later calls no longer wait for it and `pending` says
`pending: null`. With nothing running, `cancel` says `nothing to cancel`. Only this server's own request can be
cancelled; another client's requests are out of its reach.

Standard MCP `notifications/cancelled` notifications are also handled out-of-band while a request
is running: when `params.requestId` matches the in-flight request, a bridged server sends
`control.cancel` immediately on a side channel (and aborts any active `control.pending` wait), and a
local `batch` stops cleanly before the next step (rolling back when `rollback: true`). Notifications
whose `requestId` does not match an active or queued request are ignored.

## Workflow patterns

### Test risky edits with `batch` (`dry_run` and `expect`)

Before committing a multi-step edit—such as fillets, shelling, or boolean cuts—test it in a single
`batch` call with `dry_run: true`, `verbose: false`, and an `expect` check. Every step runs
normally so `measure`, `inspect.clearance`, `inspect.interference`, and `expect` evaluate the
simulated model, and SolidCraft then unconditionally restores its checkpoint, leaving the design
and undo history untouched:

```json
{
  "commands": [
    {"command": "solid.box", "params": {"body_name": "Plate", "corner": [0, 0, 0], "length": 40, "width": 30, "height": 10}},
    {"command": "solid.fillet", "params": {"edges": [[0, 0, 5]], "radius": 3}},
    {"command": "measure", "params": {"summary": true}}
  ],
  "dry_run": true,
  "verbose": false,
  "expect": {"bodies": 1, "bbox": {"min": [0, 0, 0], "max": [40, 30, 10]}}
}
```

Add `report: true` to see everything the edit changed rather than only what `expect` checks: bodies
added, removed or renamed, each body's volume, mass, centre of mass and box that moved (and a body
that was turned or mirrored without changing volume), features that now fail and joints that now
conflict, all measured before the rollback.

Once the simulated numbers match, replay the same `commands` without `dry_run: true` (rollback on
error remains enabled by default). Disk-writing commands (`save`, `export`, `render.start`, etc.)
and `rollback: false` are refused in dry runs before any step executes.

### Verify geometry, parameters, and visual fit

`ok: true` alone only proves commands ran without throwing an error—a missed cut or misplaced hole
still succeeds. Combine numeric and visual checks after each stage:

- **Mass properties and bounding box:** pass `expect` on `batch` / `execute`, or call `measure`
  with `summary: true` (`volume_mm3`, `bbox`, `faces`, `closed`).
- **Hole and boss positions:** call `body_topology` with `faces: "cylinders"` to inspect every
  merged cylindrical axis, origin, radius, and extent in a few lines.
- **Assembly overlaps and clearances:** call `execute` with `inspect.clearance` or
  `inspect.interference` (and `inspect.compare` to compare bodies).
- **Parametric robustness:** call `check_parameters` (`{"set": {"width": "60 mm"}}`) to rebuild,
  measure, check feature errors/cylinders, and restore the design in one call, or `execute`
  `inspect.parameter_variants` to compare several parameter sets side by side.
- **Visual and silhouette checks:** take a clean model render with
  `screenshot {"source": "model", "view": "iso", "grid": false}`, and when matching a reference
  photo or concept view use `compare_picture` (`reference`, `view`, `fit`) to get quantitative
  edge-offset errors in millimetres plus an overlay PNG.

### Safe folder grants and permissions

- **External MCP servers:** keep the default path scope and add only the directories the agent
  needs via repeatable `--allow-path DIR` arguments (create the directory before starting the
  server). In scripts and CI, add `--require-allow-path` so a missing or misspelled path fails at
  startup instead of silently falling back to default roots. Avoid `--allow-any-path` unless you
  explicitly trust every prompt and tool call.
- **In-app Assistant:** add extra folders under **Preferences → Assistant → Allowed folders** and
  pick a per-agent approval level (**Ask every time**, **Auto-allow model edits**, or
  **Allow everything**); reconnect or start a **New chat** after changing allowed folders so the
  bridged CLI picks up the updated `--allow-path` flags.

### Reusing a persistent headless session

For automated pipelines that generate or inspect many parts, start one `solidcraft-cli mcp --headless`
process and reuse its stdio connection across jobs with `new_design` or `open` between parts—see
[Reuse a headless session from another program](#reuse-a-headless-session-from-another-program).
Add `--structured` when your host program prefers parsed `structuredContent`, and
`--param-check strict` to catch typos or schema mismatches before any geometry runs.

## Camera and close-up recipe

The `camera` of `screenshot` (the object `view.apply`, `view.save` and `solidcraft-cli snapshot --camera` take too) is an orbit camera, `{target, yaw, pitch, distance, fov?}`, in millimetres and **radians**. Unlike the `angle` of `solid.move`, a bare number is not degrees here. The eye is at `target + distance * (-sin(yaw) * cos(pitch), -cos(yaw) * cos(pitch), sin(pitch))`, looking at `target` with Z up on the screen. So `yaw: 0, pitch: 0` is the front view: the eye at -Y, looking along +Y, with +X to the right. A yaw of π/2 looks from -X, π from +Y and -π/2 from +X. The pitch is the elevation angle up from the XY plane, and π/2 looks straight down with +X to the right and +Y up; `view.apply` refuses a pitch past ±π/2. A positive `roll` turns the picture clockwise. The app's View angles readout (`view.angle_readout`) shows the same yaw, pitch and roll in degrees. `fov` is the vertical field of view in radians. `0`, or no `fov`, is an orthographic view whose visible half-height is 0.4 × `distance`; with a perspective `fov` the half-height at the target is `distance * tan(fov / 2)`. `inspect.section` removes what lies on the side its normal points to: it keeps the points `p` with `n · p < d`, where `d = n · origin` (`flip: true` keeps the other side, the plane staying put). `offset` moves the cut against the normal you give, so a positive offset cuts more away: from a face's outward normal it goes into the part. To look into the cut, put the eye on the removed side. With `add: true` the plane joins the section's others (up to six): each plane removes what lies beyond it, so the section keeps only what every plane keeps (a quarter for two planes square to each other), and a plane added on a face at offset 0 changes nothing; `replace: <id>` moves that plane to the new `plane` and keeps the others, `remove: <id>` takes one plane out, `hide` and `show` (an id or a list) keep a plane in the section without cutting, `folder: false` hides the browser's Analysis folder (the planes on show stop cutting until `folder: true`; meanwhile `hide` and `show` change only which come back), and the reply's `planes` lists every plane with its id and `hidden`, and `folder` the ids that come back with the hidden folder (null while it is shown). Each change is an undo step (`edit.undo` brings the section back), and none is saved with the design.

To look closely at one part of a large model, such as a STEP assembly, work in a headless session. These steps change only the open design in memory:

1. Open the model with `solidcraft-cli mcp --in assembly.step` (or the `open` tool, which also takes `up` and `names`, see step 4 and [STEP import](step-import.md)). `inspect_design` lists the bodies with their names and bounding boxes.
2. Remove what is in the way with `solid.remove`, e.g. `{"bodies": ["Cover"]}`.
3. Cut the region out of the rest with `solid.box`, e.g. `{"corner": [40, 0, -45], "length": 20, "width": 50, "height": 45, "operation": "intersect", "targets": ["Housing", "Plate"]}`. Each listed body is trimmed to the box, and one that lies wholly outside the box is removed. The box itself is not kept.
4. If the model lies on its back (many STEP files have +Y up), open it with `up: "y"` (the `open` tool, `doc.open`, `file.insert_step`), which turns the file's bodies a quarter turn about X (Y becomes Z). One already open is stood Z up with `solid.move`, listing every body you keep, e.g. `{"bodies": ["Housing", "Plate"], "axis": [1, 0, 0], "angle": 90}`. It turns the bodies about the world origin, and a bare angle is in degrees. A turn of +90° about X takes +Y to +Z.
5. Colour the parts that matter with `appearance.assign`, e.g. `{"bodies": ["Housing"], "color": "#3a7bd5"}`, and hide helper bodies or sketches with `browser.visibility`, e.g. `{"items": ["Plate"], "visible": false}`. To see into a housing without changing its appearance, use `browser.opacity`, e.g. `{"bodies": ["Housing"], "percent": 30}`; 100 puts it back.
6. Cut a section with `inspect.section`, e.g. `{"plane": {"origin": [50, 30, 0], "normal": [0, 1, 0]}}` or `{"plane": "XY", "at": 5}`.
7. Take the picture with `screenshot`: a `camera` whose `target` is the centre of the region and whose eye is on the cut side, `source: "model"`, `grid: false` if the region straddles Z 0 (the ground grid would cut through it), and `path`, `width` and `height` as needed. An orthographic picture is 0.8 × `distance` high, so a `distance` of about 1.5 times the region's size frames it. Look at the image, adjust `yaw`, `pitch` and `distance`, and shoot again. Headless, the picture is always a render of the model; bridged to the app, `source: "model"` asks for that render instead of the app's window.

## Showing the window, and checking a UI change

Engine commands change the design; they do not change what the window is showing. These tools do,
and they are the whole of the UI layer an agent needs — no control token, no socket script:

1. `workspace {workspace: "manufacture"}` shows a workspace (`design`, `render` or `manufacture`).
   `panel {panel: "simulate"}` shows a Manufacture panel, entering the workspace first if the
   design is showing.
2. `ui_call {method: "ui.manufacture", params: {at: 8}}` seeks the simulator's clock to 8 s;
   `{play: true}` starts it, `{speed: 20}` sets its speed. The clock the **drawn** stock is at is
   `ui.inspect`'s `manufacture.shown_time`: the viewport's own worker solves the field, so it can
   trail `time` by a frame or two, and a picture that must show a second is taken once
   `shown_time` has reached it (`ui_call {method: "ui.inspect"}` reads it).
3. `screenshot {source: "window", panel: "simulate"}` takes the picture of the window — it switches
   first, so the capture shows the panel. `source: "model"` renders the model instead, with no
   panels in it.
4. `handles {prefix: "manufacture:"}` lists the screen points of the controls the window drew;
   `scroll {x, y, delta: -240}` wheels at a point over a panel (bringing a control below the fold
   into view); `click {x, y}` presses the control at a handle's point.
5. Everything else the window offers is `ui_call {method: "ui.…", params: {…}}` — the passthrough
   over the control channel, whose method list is
   [control-protocol.md](control-protocol.md). A method added there works here the day it lands.
   Only `ui.` methods are accepted: `engine.execute` and `app.quit` are refused by name, and an
   unknown `ui.` method is refused by the app with its name. The reply's `effect` is the same
   classification the app gives a request that outlasts its wait (`reads-only`, `writes-file`,
   `changes`).

An agent proving a UI change — rather than a design change — works that way: seek, shoot, look at
the picture, scroll, click, shoot again. A click is a real click, and can press Delete and answer
its confirmation: it is a test instrument, not how work that a command does is done.

## Manufacture: the machine, then the job

A CAM job is planned **for a machine**, and the machine is data: one JSON profile per machine in
`crates/engine/machines/`, embedded in the build, chosen per job. `machine.list` shows the ones
this build has, `machine.get` returns one whole, `machine.set` makes one the session's, and every
`cam.job` reply carries the active profile under `machine` — so a caller can always see the
envelope, spindle, ATC and feed clamp the job was checked against, and draw or print the machine
the job will run on rather than assuming one.

| Command | Arguments | What it does |
|---|---|---|
| `machine.list` | — | Every profile, each with its model, firmware, envelope and the Z travel a job is held to, spindle range, largest shank, rack pockets and feed clamp, and which one is active. |
| `machine.get` | `profile?` (default: the active one) | The whole profile: envelope and travel, spindle and collets, the feed clamp and the acceleration that is explicitly **unknown**, the ATC with its firmware (tool ceiling, `M6` operands, the collet change the firmware drops), tool-length and probing conventions, and the G-code dialect. |
| `machine.set` | `profile` | Makes that profile the session's, and re-points the job in this session at it. Refused when that job could not run on the machine, naming the profile field it breaks. |

Two profiles ship, and they differ only where the firmware does: `carvera_c1` (Community
firmware, Austin's machine) and `carvera_c1_stock` (Makera's stock firmware). The stock one
refuses a tool number above T6 — the machine would ALARM `Invalid tool` mid-job — where the
Community one accepts it as a **manual** change and says so in the job's `warnings`; and its
`atc.operands` has no `S`, so the job reports no collet for a tool that the Community profile
gives `S2`.

```text
machine.list {}
→ {"machines": [{"id": "carvera_c1", "firmware": "community", "envelope": [360, 240, 140],
                 "z_check": 135, "spindle_rpm": [1000, 15000], "max_shank_dia": 8,
                 "atc_slots": 6, "max_feed_xy": 3000, "active": true},
                {"id": "carvera_c1_stock", "firmware": "stock", …}],
   "active": "carvera_c1"}

cam.job.create {"tool_diameter": 3.175, "feed": 889, "rpm": 9000}
→ {"job": {"tool": {"number": 1, "shank": 3.175, "collet": 2, …}, …},
   "machine": {"id": "carvera_c1", "envelope": {"x": 360, "y": 240, "z": 140, "z_check": 135}, …}}
```

`cam.job.create` also takes `machine?` (the profile for this job), `tool_number?` (the pocket the
job cuts with, default T1) and `shank?` (the shank the collet holds, default the cutter's
diameter: a 1 mm cutter on a 1/8 in shank is `tool_diameter: 1, shank: 3.175`).

**A cutter fitted by hand, not in the ATC.** `hand_loaded: true` — beside `tool_number` for the
single-cutter form, or on a `tools[]` row — says the operator chucks this cutter and zeroes Z before
the run. The program then posts **no `M6`** for it: the change block keeps its `M5`, its dwell, a
`( hand-loaded T<n> … no change, no length measurement )` comment and its `M3 S<rpm>`, and the
machine never fetches, parks or measures it. There is no `G43` in this dialect — the `M6` is what
drives the fixed setter — so **no tool length is measured** for that cutter, and the operator's own
Z zero is the only length it has; `cam.verify` says so in `limits` and the setup sheet prints it
above the tool table. One hand-loaded cutter per program, and it has to be the one the program runs
first: a second row, or a hand-loaded cutter reached after an ATC one, is refused by name. Default
`false` everywhere, so a job that never says it posts the program it always did.

### What the profile refuses

A job is refused, naming the profile field it broke, rather than planned and then run into a
machine that cannot do it. The same check runs at `cam.job.create`, at `cam.toolpath.add`, at
`machine.set` and again at `cam.gcode.export`:

| The job asks for | The refusal names | Why it matters |
|---|---|---|
| a 5 mm shank | `spindle.collets` | The machine's collets are 3, 3.175, 4, 6, 6.35 and 8 mm; nothing grips 5 mm. |
| a 10 mm shank | `spindle.max_shank_dia` | The holder takes 8 mm at most. |
| a stock 140.5 mm tall | `envelope.z_check` | The firmware's Z soft limit is 135 mm, not the marketed 140. |
| a cut 40 mm below a 10.5 mm stock's top | `stock.size[2]` | It would run past the bottom of the stock. |
| `feed: 4000` | `feeds.max_feed_xy` | Makera's own post clamps `highFeedrate` to 3 000 mm/min; a clip would change the chipload the job was planned for. |
| `rpm: 24000` (or 400) | `spindle.max_rpm` (or `spindle.min_rpm`) | The firmware would clamp or raise it without saying so. |
| `tool_number: 7` on stock firmware | `atc.slots` | T7 is outside the six-pocket rack and stock firmware ALARMs. |
| `tool_number: 0` | `atc.probe_slot` | T0 is the wireless probe's dock, not a cutter. |

A refusal is an error (`ok: false`) whose text starts with the field, e.g. `cam.toolpath.add
{"op": "pocket", "depth": 12}` → `stock.size[2]: the cut floor is 12.000 mm below the top of the
stock, which is only 10.500 mm thick…`.

### What the profile tells the post

`cam.gcode.export` builds the post from the job's machine profile, so the file is written to the
machine the job was checked against rather than to a hard-coded default:

- **Collets.** `spindle.collets` and `atc.collet_change_max_index` become the post's collet table,
  so an `M6` gains `S<k>` when the next tool's shank needs a different collet from the one the
  previous tool was held by (`issueColletChangeOnShankSizeChange` in Makera's own post) — and never
  for the first tool of a program, whose collet the operator fits when they load the rack. The
  ceiling is the firmware's: Community 2.2.0c clamps `S` to 1..=5, so an S6 (8 mm) change is never
  written. Stock firmware has no `S` operand, so its profile gives the post no table and the line
  stays the bare `M6 T<n>` every machine-proven file contains.
- **Arcs.** `dialect.arc_mode` is `chords` for both Carvera profiles — the proven path — and
  `ij_arcs` opts into real `G2`/`G3`, which the firmware interpolates.
- **Probing.** `probe.style` (`off`, `prerun`, `in_file`) with its grid, clearance and offset.

The work offset and `G43` are *not* pushed into the post: the post's own documentation refuses both
for cited reasons (`G43` does not exist on this controller — a tool length is probed), and the
profile reports that as `tool_length.mode: "probe"` and `tool_length.g43: false` rather than
contradicting it.

## Manufacture: setting a job up

### High-level CAM MCP tools (recommended for agents)

Agents can prepare, customize, verify, and export CAM jobs directly through nine dedicated MCP tools
without stitching together raw `execute` calls:

| MCP Tool | Arguments | What it does |
|---|---|---|
| `cam_probe_plan` | `dialect`, `mode`, contacts and bounds below | Render standalone probing and check every block. No transmission. |
| `cam_probe_solve` | `kind`, `tip`, `tolerance`, measured contacts below | Fit calibration results in mm without writing any offsets. |
| `cam_fixture_suggest` | `scope?`, `setup?`, `source?`, `size?`, `margin?`, `t_slots?`, `id?`, `tabs?`, `forbidden?`, `retention?` | Rank clamp boxes and replan retaining tabs on a private copy. |
| `cam_inspect` | `machinability?`, `setup?` | Read-only overview of the current design's CAM state (`has_job`, `job`, solid `bodies`, and optional `machinability` report). |
| `cam_prepare` | `body?`, `face?`, `material?`, `machine?`, `stock?`, `margin?`, `face_allowance?`, `corner?`, `corner_margin?`, `tools?`, `flex_fail_um?`, `plan?` (default `true`), `auto_load?`, `alternatives?`, `accept?` (default `true`), `deburr_loops?`, `deburr_width?`, `deburr_tool?`, `verify?` (default `true`) | One-shot CAM job preparation: creates/configures the job (auto-selecting the sole body if `body` is omitted), runs `cam.plan`, accepts planned operations, optionally adds an exact CAD-loop `deburr` pass, and runs `cam.verify`. Returns `{job, plan?, accepted?, deburr?, verify?}`. |
| `cam_plan` | `strategy?` (auto, adaptive, offset or raster), `entry?`, `ramp_angle?`, `setup?`, `auto_load?`, `alternatives?`, `accept?`, `ops?` | Runs `cam.plan` for the active or named setup (0 = Side A, 1 = Side B) and optionally accepts all or selected proposed operation IDs in the same call. |
| `cam_toolpath` | `strategy?`, `entry?`, `ramp_angle?`, `action?` (`add`/`set`/`remove`/`move`/`order`), `op?`, `id?`, `index?`, `to?`, `setup?`, `tool?`, `depth?`, `width?`, `region?`, `edges?`, `face?`, `side?`, `tabs?`, `coolant?`, `stepdown?`, `stepover?`, `feed?`, `plunge?`, `rpm?`, `stock_to_leave?`, `clear_region?`, `refresh_cut?` | Adds, edits, removes, moves, or auto-orders CAM operations, including exact CAD-loop `region: {loops: [...]}` for adaptive or conventional pockets, contours, engraves, and `deburr`. |
| `cam_verify` | `setup?`, `cell_mm?`, `limit?`, `flex_tools?`, `flex_fail_um?`, `accept_finding?` (`{id, reason}`) | Runs `cam.verify` on the active or named setup (auto-coarsening large blanks when `cell_mm` is omitted), optionally acknowledging a known finding first via `cam.verify.accept`. |
| `cam_export` | `path`, `setup?`, `force?` (default `false`) | Posts verified G-code via `cam.gcode.export` (runs `cam.verify` first and refuses to post on any failure unless `force: true` is explicitly passed). |

#### Standalone probe calibration

`cam.probe.plan` takes expected **ball centres** in a known G54 frame. Each contact
specifies a single approach axis and sign. Supply measured travel limits in that
frame, the highest obstruction in `top_z`, a certified minimum stopping allowance
including controller latency, available stylus overtravel, and the expected positional
uncertainty. Confirm the homed initial lift, vertical approach corridors, assembly
clearance, tool length, probe wiring, feed mode and rotary setup before setting
`corridors_confirmed`. The command cannot check physical installation or read a
live switch. This synthetic example only exercises planning.

```json
{
  "dialect": "carvera_community", "mode": "dry_run", "slot": 999990,
  "contacts": [{"axis": "X", "direction": 1, "at": [30, 0, -2]}],
  "min": [-50, -50, -10], "max": [50, 50, 20], "top_z": 0,
  "clearance": 8, "gap": 2, "uncertainty": 0.25, "travel": 3,
  "stopping": 0.1, "overtravel": 1.5, "radius": 1,
  "search_feed": 60, "precision_feed": 15, "corridors_confirmed": true
}
```

`dry_run` emits a comment only. **Both `preview` and `program` contain real motion.**
The first touch retracts to the absolute start. Carvera waits one second before
the slower G38.2, which must abort before motion on an already triggered input.
Confirm this firmware behaviour as part of the Stock capability check.
GRBL pauses at M0 for manual release confirmation. Collect readings externally.
No levelling or offset write is included. A plan and its independent readback
only cover the supplied window and contacts. Review the manifest and controller
configuration before any use.

Community accepts T9999 and T999990 through T1000000 for 3D touches. T0 is
Z-only and T-1 is empty. For `carvera_stock`, specify T0 and
`stock_g38_confirmed: true` only after checking firmware support. For `grbl`,
omit the slot and fit the probe manually. GRBL uses relative touches and restores
absolute mode after each, with the C1 travel and acceleration limits as additional
planning bounds. Community rotary contacts require `a` on every contact (0, 90,
180 or 270), `chuck_face_x` and `assembly_radius`. X increases away from the jaws.
The profile supplies machine-coordinate Z and Y parks. Confirm the entire swing
and tailstock are clear.

`cam.probe.solve` takes **measured** ball centres in one frame, tip **diameter**,
and positive `tolerance` in mm. It returns `solved`, `partial`, `out_of_tolerance`
or `refused`. Adjustment text is advisory and appears only for solved measurements.

- `flat`, `corner`, `center`, `z_top`, `skew` accept `x`, `y`, `corner` (default
  front left), top `z`, known bottom surface `bottom`, optional nominal thickness,
  and outside `hits` in low-X, high-X, low-Y, high-Y order. Thickness stays null
  without a bottom. Supply `edge` as XY points along the front or back face for
  a least-squares fit. With that fit, x and y locate one ball on the adjacent face.
- `bore`, `boss`, `pin` use the same ordered precision `hits`, optional `search`
  readings and `nominal` diameter. Scalar hits assume diametral chords. Use four
  full XY `points` in that order to fit an off-centre circle.
- `rotary` uses `reference` [Y,Z], `half_size` [half width,half height] and
  `rotary` rows [A,front Y,top Z] for A0/A180 and optionally A90/A270.
  For a pin, use equal radii and diametral contacts. Positive A rotates +Y toward
  +Z. Two angles have no redundancy. The tolerance covers offset magnitude,
  runout radius and residuals. Machine dY/dZ and A0 eccentricity are separate.
  Nothing updates the job's rotary blank.

#### Clamp and tab suggestions

`cam.fixture.suggest` reads the current simulation setup (default 0) or explicit
`setup`. Use `scope: "all"` for a shared stock-frame box. `free` tries edge sites,
`plate_holes` uses measured plate locations, `t_slots` needs explicit XY mounting
points, and `existing` checks declared volumes. Supply the complete clamp
`size` [width,depth,height] above stock (default [6,6,4]) and margin (default 1).
Candidates are individual alternatives. Inspect every setup check before using
either `fixture_set` or `keepout_set` as parameters to the corresponding set command.
`verified_clear` covers planned motions under the supplied assembly model.
`provisional` lacks motion, `unverified` lacks evidence and `blocked` indicates an
exclusion or intersection. Conservative boxes can discard otherwise usable sites. A clamp must share a
surviving material path with the finished part. The check follows the probe
approach, touch and retract envelope. Unknown mounted stickout, probe assembly
or park motion precludes a verified result. Overall tool length alone cannot
establish holder clearance.

For tabs, request an outside contour by `id` with e.g.
`"tabs": {"count":4,"width":4,"height":1.5}`. Supply additional `forbidden`
intervals in boundary mm, including any unmodelled hazards. The helper folds
expanded exclusions modulo one pitch and replays up to six widest feasible
phases. It checks holding against the stock model on subsequent rows and flips.
`retention` defaults to `keep`. `release_last` permits release on the last row of
the final flipped setup. An empty list means no candidate passed. Apply each
element of a chosen `toolpath_set` to `cam.toolpath.set` in order. Recheck the
combined fixture and toolpath with `cam_verify` after any edit.

#### Mounted cutter measurements

Each `cam_prepare.tools` entry can save `stickout_mm` (measured collet to tip, between flute and overall lengths),
`substrate` (`carbide` or `hss`), `core_ratio` (0.40–1.00) and nonnegative `holder_compliance_um_per_n`.
The same fields apply to `cam.job.create` and `cam.tools.set` rack entries. A saved projection also locates the collet for collision checks.
Re-enter measurements after replacing a cutter. The sheet distinguishes measured and estimated projection.

For a temporary flex calculation, pass e.g. `{"flex_tools":[{"tool":1,"stickout_mm":22}]}` to `cam_verify`.
Each override takes precedence over the saved field, then the machine holder default. Fallbacks are flute length plus 3 mm
(capped at overall length), carbide, 0.80 core and zero holder compliance. Temporary overrides leave collision geometry unchanged.
Read `flex.operations[]` for projection `basis`, beam, holder and workpiece deflections in µm.

A positive `flex_fail_um` fails a check only above that limit and only for a measured projection.
On `cam_verify` this applies once. On `cam_prepare` or `cam.job.create` it also gates unforced export.
Use `cam.job.set` to change the saved limit or set it to `null` to restore advisory-only behavior.

### Engine CAM commands (`execute`)

A job is set up by the numbers it is told to cut with, and those numbers live in the design, not in
a panel: `Document.cam` carries the setup, so a design reopened (or undone back to) a setup gets the
same job. The commands below are the whole surface — the Setup panel is one caller of them, and
`ui.manufacture` reports the same job the commands do.

| Command | Arguments | What it does |
|---|---|---|
| `cam.plan` | `face?`, `body?`, `stock?`, `part_offset?`, `material?`, `machine?`, `tools?`, `tool_diameter?`, `margin?`, `face_allowance?`, `depth?`, `alternatives?` | The operations the part needs, **proposed**: facing → drilling → pockets, each with a tool from the job's rack, its depth, passes, estimated time and a reason in a sentence; the features it cannot plan under `skipped` with why. A pocket is proposed as a **rough leaving the material's allowance, then a finishing pass on a different cutter** (`stage` `rough`/`finish`, `stock_to_leave`, `finishes`). Nothing is cut: no operation joins the job until `cam.plan.accept`. With no job in the session it creates one from `face`/`material`/`tools` (and holds no operation). `material` is required for that and never defaulted. See *Planning a part*. |
| `cam.plan.set` | `id`, `tool?`, `allowance?` | Changes one proposed operation and replans it **and everything downstream of it**. `tool` re-tools that operation onto another pocket — rpm, feed, plunge, stepdown and stepover follow the new tool's material preset; `allowance` sets the material the rough leaves standing for the finishing pass behind it (a finishing pass refuses an allowance: it takes one off, it does not leave one). Either change replans the finishing pass that follows the rough, or plans one when the new allowance needs it, or drops it with a warning when the allowance goes to `0`. A tool change is marked `tool_source: "operator"` and a later `cam.plan` keeps it. An impossible swap, or a finishing pass put back on the rougher, is refused by name. |
| `cam.plan.accept` | `ids?` | Takes the named operations of the proposal into the job (default: all of them), in the plan's own run order, through `cam.toolpath.add`'s planner, keeping each reason on the operation for the setup sheet. An operation already in the job is refused by name rather than cut twice. |
| `cam.job.create` | `flex_fail_um?`, `face?`, `stock?` (`[x, y, z]` mm), `part_offset?` (`[x, y, z]` mm), `material?`, `margin?`, `face_allowance?`, `entry?` (`auto`/`helix`/`ramp`/`plunge`), `name?`, `tool_diameter?`, `flutes?`, `rpm?`, `feed?`, `plunge?`, `stepdown?`, `stepover?`, `safe_z?`, `retract_z?`, `machine?`, `spindle?` (`m3`/`m4`), `tool_number?`, `shank?`, `tools?`, `blank_xy?`, `placements?`, `keepouts?`, `fixtures?` | Plans the job from the selected (or named) face and replaces the session's job. `spindle` is which way the cutter turns — `m3` (clockwise seen from the spindle, the default) or `m4` — and every pass direction is decided against it, so the program writes the same word the planner walked the rings for. The reply's `job` carries what it resolved: `stock.size`, `stock.part_offset`, `stock.part_size`, `tool` (diameter, flutes, rpm, feed, plunge, stepdown, stepover), `clearance` (safe_z, retract_z, park_z), `setups` — one per `placements` entry, absent meaning one — and `keepouts`, the no-go volumes the program is held out of. `fixtures?` declares the solids that really stand on the table (vise jaws, parallels, clamp straps) and the reply carries the resolved `fixtures` — see *Keep-outs: the volumes the program must not enter* and *Fixtures: the solids that really stand on the table*. |
| `cam.job.set` | `flex_fail_um?`, `stock?` (`[x, y, z]` mm), `part_offset?` (`[x, y, z]` mm), `blank_xy?` (`[x, y]` mm), `safe_z?`, `retract_z?`, `material?`, `entry?` (`auto`/`helix`/`ramp`/`plunge`) | Edits the job **in place**: only the numbers named move, and every operation (with its order and depth), the work origin, the rack and the keep-outs are carried across as they stand, each operation planned again on the blank as it now is. This is the command for changing a blank — `cam.job.create` plans a *new* job and the old one's toolpaths go with it, which is what an operator lost when the Setup panel's stock fields had nowhere else to go. `entry` sets how the whole job gets down into the material: every operation that carries no word of its own is replanned to `helix`, `ramp` or `plunge`, so a job whose holes were plunged can be asked to spiral from one place — see *How a hole is entered*. A blank that cannot contain the part, or a `part_offset` that puts it outside one, is refused with the engine's own reason and **nothing is written**: the job, toolpaths included, is exactly what it was. `retract_z` below `safe_z` is refused (the program parks at the retract, and the rapids fly at the safe height). `material` renames the blank and re-plans its plunge policy; it does not re-price the rack — that is `cam.tools.set`. |
| `cam.flip.plan` | `blank?` (`[x, y]`), `pins?` (`[id, id]` or `[{x, y}, {x, y}]`), `part_radius?`, `tool_radius?`, `pin_diameter?`, `margin?`, `min_span?`, `flip_axis?`, `limit?`, `dowels_only?`, `strict?` | Plans cutting both sides of the blank: sweeps every pair of the plate's tapped holes and reports each pair's verdict in words, then returns the two setups — blank centre and corners in plate millimetres, the pins in blank coordinates, the transform, the deepest Z, and a `problems` entry per violated constraint. It proposes, it never picks silently: the lead pair is the accepted one with the most legal placements, and `limit` (default 200, `0` = all) dumps every pair it considered. **One placement per answer**: the centre a pair is reported at is that pair's legal placement with the thickest pin wall, and `pairs[].blank_xy`, `pairs[].wall_xy`, `setups[].blank_xy`, `pins[].in_blank` and the advice's corner are all read at it. The blank is judged in the orientation `blank` names and never turned per pair — a pair that needs the block turned is refused with the sentence saying which side would hold it. With a job on the table the two setups are **the job's own** — its blank's place and the pins it declares, or clamps and the blank's mid-line — and the swept pairs are what the plate could hold if that blank were re-placed. `pins` names two holes of the plate **by id**, or two positions in the plate's frame that the operator drills himself (`defined`). See *The second side*. |
| `cam.toolpath.add` | `op` (`face`, `pocket`, `adaptive`, `contour`, `rest`, `trace`, `drill`, `bore`, `engrave`, `vcarve`, `deburr`), `depth?`, `skim?`, `side?`, `width?` (an `engrave`'s groove or a `deburr`'s edge break, mm), `ignore_below?`/`rest_source?`/`reference_tool?` (a `rest`'s threshold, where it reads the leftover from, and which cutter it finishes), `edges?` (which cut edges a `deburr` breaks, by the ids `cam.edges` reports — absent: every top rim), `tabs?`, `face?`, `tool?`, `peck?`, `bed_holes?`, `id?`, `index?`, `setup?`, `region?`, `path?` (what a `trace` follows), `entry?` (`auto`/`helix`/`ramp`/`plunge`), `lead_in?`/`lead_out?` (`{kind: arc\|line, size, side?}`), `overlap?`, `ramp_angle?`, `blocks?` (`[{when: start\|end, lines: […]}]`), `direction?` (`climb`/`conventional`), `coolant?` (`air`/`vacuum`/`auto_vacuum`/`external`/`off`), and the operation's own `feed?`, `plunge?`, `rpm?`, `stepdown?`, `stepover?`, `stock_to_leave?`, or those same six as the one `cut?` object `cam.job` reports for an operation (`{feed, plunge, rpm, stepdown, stepover, stock_to_leave}`) — or `ops?: [{…}, …]`, a list of those objects whose shared fields may sit beside it | Adds one operation and replans it. Absent numbers are the job's; `cut` is those same six numbers spelled the way the job prints them, so an operation the job already holds is added again — a depth changed, a second pass copied — from its own view instead of from memory; a number given both ways is refused unless the two agree, and a word inside `cut` this build does not read is refused by name with the six it does; `tool` is the ATC slot it runs in (absent: the job's first tool; the word the program changes to — `T1` — is read as the same slot, and so is `slot`, the number the view prints beside it); `peck` is one peck's depth for a `drill`; `bed_holes` drills the machine's own plate holes by the id on the table (`["P3"]` or `[{id, depth}]`) instead of the part's; `index` places it in the run order (default: last); `face` is the body's own face index — the number `cam.job` prints for the operation's `face` — or the `{body, index}` pair, so a copied operation is planned on the face it was planned on; `setup` is the side it cuts (`0`/`a`, `1`/`b`), which decides the body's orientation when it is planned, and a setup the job does not have is refused by name where it is given — a one-setup job, two when `cam.job.create` names a flipped placement, or one per index on a rotary job — instead of storing an operation in a setup no program of this job cuts. A `contour` takes one depth for the whole loop, so a loop that crosses a step in the part's own surface is refused by name with the depth that surface allows, instead of being cut through the step — see *A contour takes one depth for the whole loop*. **`direction` is what each pass does against the cutter's real rotation** — `climb` (the default, and what a finishing pass wants) or `conventional` (some machines, some materials, and every operator who says so). It is applied to the job's `spindle`: a climb outside profile and a climb pocket ring are walked the opposite way round, and an `m4` job swaps both. The reply reports what the passes turned out to be per operation — `direction`, its `spindle`, and `direction_forced` where geometry overruled the request — and the setup sheet prints the same line. `ops` plans the whole list before any of it joins the job and adds it only if every entry plans, so a batch that fails at its fiftieth operation leaves the job as it was; the fields beside `ops` are the settings every entry shares (`{setup: "b", depth: 3, tool: "T2", ops: [{op: "pocket", id: "rough"}, {op: "contour", id: "finish"}]}`), an entry's own value wins, and the fields that identify one operation (`id`, `index`, `path`, `region`, `tabs`, `edges`, `bed_holes`, `blocks`) are never inherited. It is also the only way to build a large program, since each single request answers with the whole job; a list or a trace path too large for a command line goes in through `solidcraft-cli exec <id> --in FILE` or stdin (`--in -`, or `@FILE`). A **`trace`** is the one operation that follows a **line you chose** instead of an area: `path` is the pieces to cut (a `line` is `from`/`to`, an `arc` is `centre`/`radius`/`start_deg`/`sweep_deg`, mm in the stock frame, and each piece must start where the one before it ended), `side` is `on` (default), `left` or `right` of travel by the cutter's radius, and `overlap` blends the seam of a closed path. `entry` is how it gets down — `auto` (the material's policy — aluminium is never plunged into), `helix`, `ramp` or `plunge`; a trace and a contour take `ramp`/`plunge`, and `ramp_angle` sets the descent's angle. `lead_in`/`lead_out` enter and leave along a quarter arc (`{kind: "arc", size: 2}`) or a straight run, at depth, instead of plunging on the geometry. `blocks` splices literal lines at a `start` or `end` — a `M491`, a dwell, a comment — and every line is refused with its own number (`blocks[0].lines[1]`) if it would move the machine, change a tool or start a canned cycle: the escape hatch is not a hole in the check. See *Hand-authored paths: a trace, its entry, its leads and manual blocks*. |
| `cam.toolpath.set` | `id?` or `index?`, `tool`, `region?`, `clear_region?`, `hole_diameter?`, `clear_hole_diameter?`, `bed_holes?`, `clear_bed_holes?`, `coolant?`, `path?`, `entry?`, `lead_in?`/`clear_lead_in?`, `lead_out?`/`clear_lead_out?`, `overlap?`, `ramp_angle?`, `blocks?`/`clear_blocks?` | Re-tools that operation onto another pocket of the job (`tool` is a slot `1..atc.slots`) and replans it, and changes the part of its face or the holes it takes. The operation's own numbers (depth, side, tabs, peck) stay; one it did not set follows its new tool. A drill asked to cut sideways is refused by name. `coolant` turns air, vacuum or the external port on for that operation alone — the pair brackets its own cuts and the next operation inherits nothing; `off` clears it again. A `trace`'s `path`, its `entry`, its leads (`clear_lead_in`/`clear_lead_out` drop one), its seam `overlap`, its `ramp_angle` and its literal `blocks` (`clear_blocks` drops them) are set the same way, through the same planner and the same check as `cam.toolpath.add`. See *Coolant: the compressor, one operation at a time* and *Hand-authored paths: a trace, its entry, its leads and manual blocks*. **`refresh_cut`** re-derives the operation's numbers that nobody typed — a number the request stated is a decision and is kept — from its cutter's material preset, lists each number that moved from → to in `cut_refresh`, and is refused when every number the operation states was typed. Given with no `id`/`index` it is the **whole set-up's** refresh, one note per operation under `cut_refresh.ops` and the hand-dialled rows under `cut_refresh.untouched`: the repair for a document whose operations each carry the number the job had when they were added. |
| `cam.toolpath.move` | `id?` or `index?`, `to` | Moves that operation to position `to` in the run order (0 to the last). A `to` past the last position is refused, naming the range: a move that lands where it was not asked to is a move the caller cannot read back. |
| `cam.tools.set` | `tools` (the whole rack, as `cam.job.create` takes it) | Replaces the job's rack **whole** and replans every operation on it. Refused before anything is planned if the rack would cut an operation with a different cutter: every stranded operation is named — one that names a slot the rack does not hold, and one that names no slot while the rack puts another tool first — with the pockets the rack does hold and the `cam.toolpath.set` that would settle it. Never silently re-tooled. The panel posts this on every committed rack edit, because `cam.job.create` takes the rack with it. |
| `cam.keepout.set` | `keepouts` (the whole list, as `cam.job.create` takes it) | Replaces the job's keep-outs **whole** and replans every operation around them; an empty list removes them all. Each entry is `{name, kind?: box \| cylinder \| body, min/max? (box), centre/diameter/z? (cylinder), body? (a design body that is the fixture), plate_hole? (the plate hole it is bolted into), margin?}`. A `plate_hole` anchors the cylinder on the machine profile's own tapped hole — the hole supplies the centre — and stops `cam.verify` asking whether that hole holds a clamp: the declared volume is checked exactly instead. A kind this build does not know, a box inside out, a box covering nothing, two keep-outs with one name, a hole the plate does not have, or one that covers the whole blank is refused by name — never rounded to a box that would be drawn where nobody asked for one. See *Keep-outs: the volumes the program must not enter*. |
| `cam.fixture.set` | `fixtures` (the whole list, as `cam.job.create` takes it) | Replaces the job's **fixtures** whole — the solids that really stand on the table: the vise jaws, the parallels, the clamp straps — and replans every operation. Each entry is `{name, kind?: box \| cylinder \| prism \| body, min/max?, centre/diameter/z?, profile/axis/span?, body?, plate_hole?, margin?}`. Unlike a keep-out — a volume the *planner* routes around — a fixture is what `cam.verify` sweeps the **whole tool stack** against (tip, flutes, shank, collet and holder, as one composite), and a move that enters one is a `fixture` **failure** naming the fixture, the part of the tool and the line of the program, which stops the post. An empty list clears them, and a job that declares none checks and posts byte for byte what it did before. See *Fixtures: the solids that really stand on the table*. |
| `cam.toolpath.remove` | `id?` or `index?` | Drops the operation, and its place in the saved setup. |
| `cam.gcode.export` | `path`, `post?`, `force?`, `verify?`, `air_cut?`, `air_cut_mm?`, `setup?` | Posts the program. `setup` is the side to post (`a` / `b`, default `a`); a two-setup job posts each side as its own program, and `b` on a one-setup job is refused with the way to make one. **Every post is checked first**: `cam.verify` runs, a failure writes no file, and `force: true` posts over one and records it in the header and on the sheet (see *Checking a program before it runs*). The clearance the job asked for is the park height the post writes, never below its own proven 25 mm. `air_cut: true` posts the same program with every Z word lifted clear (by the job's own clearance); `air_cut_mm` lifts by that many millimetres. See *Posting an air cut*. The rendered text is then **read back** — re-parsed and held to the plan move for move, then checked with `cam.verify` again — before anything is written (see *The file is read back before it is written*). |
| `cam.verify` | `flex_tools?`, `flex_fail_um?`, `stock?`, `cell_mm?`, `limit?` | Checks the program the job would post, without posting it: the tool, the flutes, the shank and the collet against the stock, the clamps and the table; **the whole tool envelope against every keep-out the job declares**, and **the whole tool stack against every fixture it declares** — tip, flutes, shank, collet and holder as one composite, each hit reported as a `fixture` failure naming the fixture, the part of the tool and the line; every rapid through material that is still standing; every Z below the table or the machine's travel; every cut deeper than the flute; **the program's own `M3`/`M4`/`M5` and `S` words against every move that removes material** — a cut with the spindle stopped, or before its own `M3`, is a failure, and so is a stop or a speed change written with the cutter still in the work; the spindle at the speed each operation declares and under the machine's `spindle.max_rpm`; every feed against the machine profile's `feeds.max_feed_xy` / `max_feed_z` clamp and against `rpm × flutes × the tool's own max chipload`; **what the finished stock still leaves standing** — `(stock − part)` rasterised on the simulation's own grid and diffed against what the program cut, so a forgotten region, an island offset that stopped short or a stepover too coarse to clean a floor is a `missed_material` failure naming the place, the depth left standing and the share of its region untouched; every operation's chipload against the band this build uses for the blank's material (aluminum, plastic, and PVC, CPVC and ABS by name), and — for the materials that lose the cut on the low side — **against the material's own presets for that cutter** (`chipload_under`), with the plunge judged separately to a third of it (`plunge_under`), because a thin chip on a thermoplastic is heat in the wall rather than a lighter cut. The reply carries a `verdict`, the `findings` (each with its `kind`, `severity`, `op`, `move`, `at`, `into_mm`, `line`, `why` and `fix`, the `obstacle` a move entered, and the `fixture` and `part` of the tool a move met), `checked` counts, `obstacle_moves`, `fixture_moves`, and `limits` — what it could not judge, in words. See *Checking a program before it runs*. |
| `cam.edges` | `setup?`, `reach_mm?` | **The cut edges** the setup's program leaves standing: the rims the cuts themselves created (a pocket's floor meeting its wall, a hole's mouth, the outline's top arris), walked off the in-process stock after every operation in program order. Each carries `id` (`e1`, `e2`, …: stable between runs and used by a `deburr` to choose its rims), `kind` (`pocket`, `through`, `island`, `step`), the two surfaces `above`/`below`, `dihedral_deg` (90 for a square wall, 135 for a 45° flank), `material` (`outside`/`inside` — the side of the line the upper material is on), `reachable` (can a cutter of `reach_mm`, default the smallest in the rack, get to it from above without cutting something else), `length`, `wall_mm`, `centre`, `exact` (the drawing's own line where one matched, the field's own reading otherwise) and `created_by` (the operation that made it). `limits` says what the reading cannot see — a through hole's **lower** rim is under the stock's floor. A stock with no cuts answers `count: 0` and an empty list: no edges are ever invented. |
| `tool.library` | `id?`, `family?`, `material?`, `kind?`, `search?`, `limit?` | The Makera tool library: 126 tools in 8 families, each with its geometry, the collet its shank needs, its library number (a family label, never a slot) and one preset per material. `source` carries the catalogue file, its sha256 and how many of the presets the catalogue itself published (`catalogue_presets`); `provenance` carries the rule and the published sources behind **PVC, CPVC and ABS**, the three thermoplastics the catalogue does not publish. A preset's `stock_to_leave` is the allowance a finishing pass should take off the wall. The **operator's own tools are merged in**: `user` says which file they are kept in, how many rows it holds and how many of them were added, corrected or retired, and why it could not be read — a damaged file never hides the catalogue. The rack, the Setup panel's picker, the Machine & Tooling page and `cam.plan` all read this one merged library. |
| `tool.add` | `tool` (`name?`, `manufacturer?`, `part_number?`, `family?`, `kind`, `diameter`, `shaft?`, `flute_length?`, `overall_length?`, `shoulder_length?`, `flutes?`, `collet?`, `corner_radius?`, `tip_angle?`, `tip_diameter?`, `thread_pitch?`, `product_link?`, `presets?`), `id?` | Files a tool the operator typed in: the row goes into their own `tools.user.json` beside the catalogue, which is never written, and the merged library picks it up at once — no restart. The collet is derived from the shank (S1 3.0, S2 3.175, S3 4.0, S4 6.0, S5 6.35, S6 8.0 mm), the id from the part number when none is given (`user/amana-51404`), and a taken id is numbered rather than overwritten (`tool.edit` changes a row). **Refused, naming the field and its number**, for a flute longer than the tool, a missing or non-positive flute length, an impossible stated shank (zero, negative, NaN) or one no collet holds, a collet whose bore is not that shank, a negative or NaN corner radius, tip flat, shoulder length or tip angle, or a cutting number that is not a valid value; a flute count typed as something other than a whole number is refused too. A cutter **wider than its shank is legal** (a router bit), and a head or a shaft more than three or six times the other is returned in `advisories` rather than refused. |
| `tool.edit` | `id`, `tool` (every field `tool.add` takes) | Replaces the row **whole** and writes it to the operator's file under the same id. A catalogue tool edited this way is kept in `tools.user.json` and the catalogue on disk is untouched; the same validations as `tool.add` apply, and an id the library does not hold is refused. |
| `tool.retire` | `id` | Takes a row out. A tool the operator added leaves their file outright; a catalogue tool is retired **by id**, so the catalogue on disk stays as it is, the tool disappears from the rack, the picker, the page and the planner, and adding the same id back restores it. An id the library does not hold is refused. |
| `cam.setup.sheet` | `path?`, `format?` (`html`, `text`), `verify?`, `setup?` (`a`/`b`, or `0`/`1`) | Writes the printable setup sheet: job, machine, blank and the part's place in it, work origin, **the keep-outs with their names and extents**, **the fixtures the whole tool stack is swept against**, the tool table and the operations in run order. `verify: true` adds the program's check to the page — the failures that stop a post and the warnings that do not, as two lists under two words. A two-sided job prints two pages, one per setup; `setup: "a"` or `"b"` prints that side's page alone, with the other program's operations, anchors and resume lines left off it. The reply carries the tables whether or not a file was written. |

### One vocabulary: a face, a setup, a batch, a payload

Four things used to be spelled differently by different commands. They are one thing each now.

**A face is the number `model.faces` prints.** The topology tool and every CAM command share one
face index — the body's own face order — so an index read off `body_topology` (or `model.faces`) is
the request, unmodified: `cam.toolpath.add {face: 7}` is face 7, and `cam.job.create {face: 7}` is
the same face. A `{body, index}` pair still works wherever a face does; a bare index is read against
the selected body (`cam.job.create`) or the job's own body (every other command). Indices do not
shift between setups: the part is transformed, not renumbered, so the face that pointed down in the
model is the same number on side B, where it now faces up. A refusal names the faces that can be
machined **in that same space** — `face 3 (z = 5.00 mm), face 7 (z = 0.00 mm)` — so the next
consumer never has to fish an index out of an error.

**A setup is its letter, and the index is accepted beside it.** Every command that takes a setup —
`cam.toolpath.add`, `cam.verify`, `cam.verify.accept`, `cam.gcode.export`, `cam.setup_sheet`,
`cam.edges`, `cam.path`, `cam.sim.reset` / `run` / `check`, `cam.job.origin` — reads `a` / `b`
(also `side_a` / `side_b`, any case) and `0` / `1` alike, and resolves them to the same program:
being generous on input forks nothing. The **canonical** form is the letter. `cam.job` reports an
operation's `setup` as `"b"`, the setup sheet heads the page `B`, and a refusal says `setup C (2)
does not exist: this job has 2 setups: A (0), B (1)` — the letter first because that is
what a person reads at the machine, the index beside it because that is what a job stores and what a
rotary job's later setups carry on.

**A batch carries what its operations share.** `cam.toolpath.add {setup: "b", depth: 3, tool: "T2",
ops: [{op: "pocket", id: "rough"}, {op: "contour", id: "finish", face: 9}]}` states the shared
settings once, beside `ops`; each entry is the request with its own fields laid over it, and an
entry's own value wins. The fields that identify one operation (`id`, `index`, `path`, `region`,
`tabs`, `edges`, `bed_holes`, `blocks`) are never inherited. The list is still planned whole before
anything joins the job, so a batch that fails at its fiftieth operation leaves the job as it was.

**A payload larger than a command line goes in through a file or a stream.** `solidcraft-cli exec
<command> --in FILE` reads the params from a file, `--in -` from stdin, and `@FILE` as the second
argument is the short spelling. A trace `path`, a list of forty operations or a pathologically long
string is delimited by the payload, not by `ARG_MAX`: nothing is truncated and nothing depends on a
shell's quoting. (On Linux one argument is capped at 128 KiB, which a real toolpath passes in a
keystroke.)

### Tools: the library, the rack and the setup sheet

A job used to hold one cutter, and every program SolidCraft emitted said `M6 T1` because the id was
hard-coded. A job now holds a rack of them:

```json
cam.job.create {
  "stock": [120, 90, 12], "name": "end cap",
  "tools": [
    {"number": 1, "library": "corn-bits/makera-hss-6mm", "material": "Aluminum"},
    {"number": 2, "library": "ball-endmills/makera-metal-1-3mm", "material": "Aluminum"},
    {"number": 3, "kind": "drill", "diameter": "3", "shank": 3.175, "rpm": 9000, "plunge": 120}
  ]
}
```

* **`number` is the ATC pocket, 1..6** — the number the program's `M6 T<n>` changes to, and the
  job's own numbering. It is **not** the library's `library_number`: that is a family label (85 of
  the 126 tools carry `1`), and copying it into a slot is how two different tools end up in T1.
* **`library`** names a tool of the built-in library (`tool.library` lists and filters them); its
  diameter, shank, flute count and material preset come from there, and any field on the tool
  overrides the library's. Without `library`, the tool is described by its fields alone.
* **Refusals.** More tools than `atc.slots`, two tools in one pocket, a pocket outside the rack, a
  shank no collet holds and a feed past the clamp are refused before anything is planned, naming
  the profile field (`atc.slots`, `spindle.collets`, `feeds.max_feed_xy`, …).
* **Collets.** The collet a tool needs is derived from its shank against the profile's table
  (`S1` 3.0, `S2` 3.175, `S3` 4.0, `S4` 6.0, `S5` 6.35, `S6` 8.0 mm, 0.01 mm tolerance). The docstring
  above that table in Makera's own `Carvera.cps` says S1 is 3.175 mm, which is wrong; the code is
  right. Community firmware 2.2.0c silently drops `S6`, so an 8 mm shank is accepted with a
  warning the job and the sheet both carry, never silently.
* **Each operation names its tool** (`cam.toolpath.add {"op": "pocket", "tool": 2}`). An operation
  that names none runs on the job's first tool — which is why a single-tool job, and every program
  posted before this existed, is unchanged.
* **The rack is edited whole.** `cam.tools.set {"tools": […]}` replaces the list and replans every
  operation on it, and `cam.toolpath.set {"index": 0, "tool": 2}` moves one operation to another
  pocket. There is no per-row command on purpose: two row edits from two clients could interleave
  into a rack neither of them asked for, and an operation's pocket identity would not survive it.
  An edit that would cut a toolpath with a different cutter is refused whole, before anything is
  planned, naming every stranded operation: the ones that name a pocket the rack drops, and the ones
  that name none while the rack puts another tool first. A pocket nothing runs on can be dropped and
  a cutter's numbers changed; a toolpath cannot be moved to another cutter by a rack edit.
  The Manufacture panel posts `cam.tools.set` on every committed edit for the same reason —
  `cam.job.create` takes the rack with it, so re-creating the job to change one speed would drop
  the operations.
* **Every rack control is a handle, and only while it is on screen.** `manufacture:t2:library`
  opens the picker of the pocket in T2, `manufacture:lib:Drill Bits` narrows it to a family (the
  family's own name, as `tool.library` prints it), `manufacture:libtool:7` is the library's eighth
  tool in it, `manufacture:libmat:Aluminum` is a material preset, `manufacture:add_tool` adds a
  pocket, `manufacture:t2:remove` drops one. A name
  is published only while its control is inside what is really on screen: a row scrolled out of the
  panel, or a library entry scrolled out of the picker's 150 pt list, has no handle, because a click
  at its rectangle lands on nothing.
  The picker is a **popup** (`manufacture:lib_popup` names the frame it painted), anchored to the
  pocket's Library button and standing to the left of the panel, so it is never clipped by the
  panel's own edge: every handle it publishes is inside the frame it drew and on the window at any
  size, and opening it never scrolls the panel under the operator's cursor. It opens at the top of
  its list, so `manufacture:libtool:0` is the library's first tool (filtered by the family that is
  chosen) wherever the list was left the last time it was open. A pick puts that cutter in the
  pocket — diameter, flutes, rpm, feed and the library id — and closes the list; a pick the engine
  refuses (a drill in a pocket operation, say) leaves the pocket as it was, keeps the list open and
  says why in the panel's error line.

`tool.library` reports the library itself: `matched`, `returned`, `more`, the families with their
counts, every material, and each tool's presets. A **drill has `feed: null`**: Makera's pack
publishes no cutting feed for a drill (feed-per-revolution is off in all 240 of its drill presets),
only a plunge rate, so a drill's job feed is its plunge and its `notes` say so.

### The operator's own tools, and the Machine & Tooling page

The catalogue is committed data: `crates/engine/tools/makera_tools.json` is generated from the
verified CSV and is **never written**. What the operator types in lives beside it, in
`~/.local/share/solidcraft/tools.user.json` (`SOLIDCRAFT_TOOLS_FILE` names another file), in the
library's own shape plus a `retired` list of catalogue ids. `tool_library::library()` merges the two
— a user row whose id is a catalogue id replaces it where it sits, a new id is appended, a retired
id is dropped — and that one merged library is what the rack, the Setup panel's picker, the planner
and the page read, so a tool added on the page can be picked in the panel and planned by `cam.plan`
without a restart. The file is written through a temporary beside it, and a damaged file is reported
and skipped rather than hiding the catalogue. The commands that write it are `tool.add`, `tool.edit`
and `tool.retire`, above.

#### A row that says what it does not know

`tool.add` takes `provenance` and `unknown` for exactly that reason. `provenance` is where a row's
numbers came from, in the operator's words (`"my own stock, measured with calipers"`, `"maker's
datasheet p.4"`, or the catalogue row a look-alike row inherited its speeds from); `unknown` names
the fields the row **deliberately leaves empty** — `flutes`, `helix`, `coating`, `overall_length`,
`manufacturer`, `part_number`, and so on. Naming a gap is not the same as being silent:

* a row that declares a field unknown **cannot** also state it — that is two answers in one row, and
  `tool.add` refuses it by name;
* a name that is not a field of a tool is a typo, and is refused with the list of names it could
  have meant;
* and a cutter whose `flute_length` and `flutes` are not both stated is **not ramped or helixed**:
  the entry planner assumes a ramped entry only for a cutter somebody measured, and plunges with
  that limit printed on the operation's row — see *How a hole is entered*.

An operator's own `2 mm × 8 mm` flat end mill ships as a worked example of the shape
(`crates/engine/tools/operator-stock/2mm-8mm-flat-endmill.json`): the 2 mm diameter and 8 mm
cutting length are the operator's own statements, the shank and material presets are inherited from
the catalogue's `o-flute-bits/spiral-o-metal-2-8mm` (and `provenance` says so), and the maker, the
part number, the flute count, the helix and any coating are declared unknown rather than copied from
a look-alike O-flute.

The page itself is the Manufacture ribbon's **Machine & Tooling** group (`tool.library` opens it,
`tool.add` opens it with the form up; `ui.manufacture {"panel": "machine"}` in a script). It shows
the machine profile with where each number came from, the six rack pockets and what each is holding
and how many operations use it, the whole library searchable by name, part number, manufacturer or
family with family chips and an order by Ø, flute length or name (virtualised — the window's rows are
laid out, not the library's), and the selected tool drawn **to scale from the library's own numbers**
through the viewport's own cutter renderer. Where the catalogue has a manufacturer page (124 of its
126 tools) an **Open product page** button opens it in the browser; where it has none (the two
lasers) the button is not there. The library holds **no photographs**, so the drawing is dimensions,
not a photorealistic render: the picture says Ø3.175 with 17 mm of flute and a 3 mm shoulder because
those are the numbers it was drawn from, and every one of them is printed beside it.

Makera's catalogue publishes numbers for aluminum, brass, copper, hardwood, softwood, plastic,
carbon fiber and PCB — and none for the three thermoplastics this shop cuts: **PVC, CPVC and ABS**.
Those are in the library too, on every tool the catalogue gives plastic numbers for (103 of the
126), computed from published cutter-vendor figures rather than picked: the chip load is a share of
the cutter's diameter (0.032 mm per mm of diameter for PVC — the floor both the Amana and the Onsrud
single-edge O-flute charts publish at 1/8 in and 1/4 in, and inside Amana's low band at every
diameter it lists), the speed is the spindle's 15,000 rpm ceiling because both charts
are written around 18,000 and this machine cannot reach it, and CPVC and ABS are that rule with
their own resin's derate — CPVC 20% slower and 15% lighter because it is harder, more brittle and
heat-sensitive, ABS 25% heavier because it gums at a light feed. The reply's `provenance` carries
each rule and the sources it rests on, and `source.catalogue_presets` says how many presets are the
catalogue's own (617) against how many this build adds (309). A job whose blank is one of the three
resolves the cutter's preset for that resin without the operator repeating it on the tool.

### Planning a part: the operations, proposed

Until `cam.plan` existed, every `cam.*` command planned an operation **the caller chose**. A part
still had to be read by a person: this face wants a facing pass, these six holes want a drill, that
pocket wants clearing, that slot a contour — and then a tool picked for each, and posted in order.
`cam.plan` reads the part and answers with the operations:

```json
cam.plan {"face": {"body": "Plate", "index": 26}}
→ {"body": "Plate", "face": 26, "face_area": 12462.0, "material": "aluminum_6061",
   "ops": [
     {"id": "plan-1-face", "kind": "face", "tool": 3, "tool_name": "o-flute 6 mm",
      "depth": 0.5, "passes": 1, "est_seconds": 384.2, "clock": "6m 24s", "loops": [],
      "reason": "the blank's top stands above `Plate`'s face 26, so a facing pass takes 0.50 mm off
                 it with T3 (Ø6.000 o-flute 6 mm) — 12462 mm² of material over the part, before
                 anything is cut into it.", "state": "proposed"},
     {"id": "plan-2-drill", "kind": "drill", "tool": 2, "hole_diameter": 2.5,
      "holes": ["Ø2.500 @ (44.81, 19.35)"], "reason": "1 round hole at (44.81, 19.35) — loop 7 —
                 is within 0.05 mm of T2's Ø2.500, with the part's own floor 6.00 mm …", …},
     {"id": "plan-3-pocket", "kind": "pocket", "tool": 1, "loops": [3], "depth": 8.4, …}],
   "skipped": [{"feature": "the Ø3.400 hole at (43.09, 55.85)",
                "why": "no drill in the library is within 0.05 mm of Ø3.400 (nearest Ø3.175, Ø3) …"}],
   "warnings": [], "est_seconds": 894.0, "clock": "14m 54s", "rack": [...]}
```

* **A proposal, never a cut.** Nothing joins the job until `cam.plan.accept {"ids": […]}` names the
  operations to take — one op per id, so an operator can take three and drop one. Accepted
  operations go through the *same* planner `cam.toolpath.add` uses (`plan_proposed`), so a proposal
  and a hand-built operation cannot differ: same passes, same retracts, same G-code. Accepting in
  an id order other than the plan's still posts them in the plan's own run order.
* **Every operation carries its reason**, in a sentence an operator can argue with: what the feature
  is, how big, how deep, what the pass takes off, and with which cutter. `cam.plan.accept` keeps
  the reason on the operation, and the setup sheet prints each one under its row — the page an
  operator stands at the machine with says *why* the op is in the program, not just that it is.
* **Every feature it cannot plan is named under `skipped`, with why.** Silence is the failure mode
  that matters: a hole nobody notices is not in the program. The E13g case is the canonical one —
  the Ø3.4 hole at (43.09, 55.85) has no drill in the 126-tool library within the drill card's own
  0.05 mm, so it is listed with the nearest bits and what would cut it.
* **The order is facing → drilling → pockets**, because a face pass gives the rest a top, and holes
  before pockets so a pocket never clears round a hole that is still solid. A round opening a mounted
  cutter can be driven round in a few rings — wider than twice the widest mill, narrower than eight
  times it — is planned as a **pocket on its own loop** rather than reported as an un-drillable hole;
  an opening wider than that is reported with "load a bigger mill", because a Ø114 bore on a Ø6
  cutter is nineteen rings over twenty metres of path and is not a plan, it is a day.
* **The rack is the input, not the library.** A plan names no cutter the job's pockets do not hold.
  A feature no mounted cutter can cut is `skipped` with the advice that fits it: a hole the library
  *does* have a bit for names that bit by its library id and says a pocket has to be swapped for it;
  a hole no bit anywhere matches names the nearest sizes and the cutter that would bore it instead.
  When the rack's six pockets are all full and features still want a cutter none of them holds, the
  plan says so once, in `warnings` — the operations above run within the rack, and the rest are
  listed rather than proposed, so a truncated program is never mistaken for the whole part. Each
  op's `alternatives` carry what
  the *other* mounted cutters would cost on the same operation — passes, time, or the engine's own
  words for why the cutter will not fit — so "I don't like that tool" is a priced click.
* **`material` is required when the plan has to create the job**, because every feed, stepdown and
  chipload follows from it; it is never defaulted to aluminium because the demo job used it. A job
  created that way holds the rack and the blank and **no operation**: the plan proposes, it does not
  cut. One call plans an imported part end to end:
  `cam.plan {"face": {"body": "E13g", "index": 26}, "material": "Aluminum", "tools": [...]}`.
* **Deterministic**: the same part, rack and material produce the same proposal byte for byte, so a
  proposal can be pinned and diffed.

#### Rough, then finish — the last pass is light and the one before it is not

A pocket is not cut to the wall in one pass. `cam.plan` proposes it as **two operations on two
cutters**:

```json
{"id": "plan-2-pocket", "kind": "pocket", "tool": 3, "stage": "rough",
 "stock_to_leave": 0.25, "reason": "loop 2 is a closed opening of 555 mm², … so it is roughed —
 leaving 0.25 mm standing on the wall for the finishing pass after it — with T3 (Ø6.000 …)"},
{"id": "plan-2-pocket-finish", "kind": "pocket", "tool": 1, "stage": "finish",
 "stock_to_leave": 0.0, "stepover": 1.270, "finishes": "plan-2-pocket",
 "reason": "loop 2 is what the roughing pass before this one left standing, so this is the
            finishing pass: a light one at … that takes its 0.25 mm allowance off the wall and
            lands the floor the rough stepped over on the model, with T1 (Ø3.175 …) — the last
            pass is light and the one before it is not"}
```

* **The allowance is the material's, not a constant.** `stock_to_leave` on the cutter's own preset
  for the blank's material answers first — PVC, CPVC and ABS all state 0.25 mm — then any preset of
  the same material, and only then the class rule (metal 0.15 mm, wood 0.30 mm, plastic 0.25 mm).
  The row's own sentence says which of the three it used, so a CPVC job finishes at CPVC's number.
* **The finish is planned from what the rough left**, not from the model: the same loop, the same
  floor, the allowance removed. It is a **`pocket` pass at the finishing cutter's light engagement**
  (40% of its own diameter, so a Ø3.175 finishes at 1.270 mm where the Ø6 roughed at 2.000 — and
  never heavier than that cutter's material preset, so a plastic preset that says 0.45 mm gets
  0.45), not a bare wall `contour`: a contour takes the allowance off the wall and leaves the
  rough's own floor ridges standing, which is a part that verifies with material on it. The floor is
  where the rough stepped over wide; the pass that lands it has to go where the rough went, at a
  lighter bite. Its row carries the `stepover` it runs at, so a hand-built copy of the row is the
  same operation.
* **Never the rougher.** The finishing pass is chosen from the rack with the roughing slot excluded
  before anything is measured: a smaller flat first, then a ball-nose (the floor's cutter), then
  another flat. There is no fallback that runs the rougher twice.
* **One cutter is not enough, and the plan says so.** With nothing else mounted, the pass is
  `stage: "single"` at `stock_to_leave: 0` — cutting to size beats leaving stock nothing would
  remove — and its `advisory` says *the rack can rough this pocket but nothing in it can finish it*,
  naming the cutter that would (by size and library id, flat and ball-nose) and the `cam.tools.set`
  that loads it.
* **`cam.verify` sees both halves.** The simulation's final surface is compared with the model on
  the field's own grid: a cell more than 0.05 mm proud is `missed_material`, and when the nearest
  pass is a rough that was planned to leave stock, the finding is `unfinished_allowance` — the fix
  is the finishing pass the sequence forgot, not another rough. `gouge` catches a finish that cuts
  past the allowance into the part. A sequence is clean only when the finished surface lands on the
  model.

#### `cam.plan.set`: "I don't like that tool"

The plan arrives complete and already tooled — that is the point of it — and every operation's
`tool` is a control, not a verdict:

```text
cam.plan                                     → the plan, every op tooled, ready to post
cam.plan.set {"id": "plan-3-pocket", "tool": 1}  → that one op on T1; everything else unmoved
cam.plan.set {"id": "plan-3-pocket", "allowance": 0.4} → the rough leaves 0.40 mm; the finish behind it takes it off
```

* **The allowance is a control too.** Setting it on a roughing row replans that row and the
  finishing pass behind it (the finish's sentence quotes the rough's number, so it moves with it);
  setting it to `0` takes the wall to size and drops the finishing pass with a warning, because a
  pass with nothing to cut is not a pass. Setting it *on a finishing pass* is refused — that row
  takes an allowance off, it does not leave one — and the refusal names the rough that owns the
  number. If the new allowance needs a finishing pass and the rack holds none, the plan refuses
  rather than leaving stock standing with nothing behind it.

* The operation is **replanned on the new cutter**: rpm, feed, plunge, stepdown and stepover come
  from that tool's material preset, and the pass count and time on the row are the new cutter's.
  Silently keeping the old feed with a new bit is how a 3 mm cutter gets driven at a 6 mm cutter's
  chipload.
* **An impossible swap is refused by name, with the widest cutter that does fit**:
  `T4 will not cut plan-3-pocket: … the widest cutter in the rack that does cut it is T3 (Ø6.000);
  the plan's own choice is T3`. A slot the rack does not hold names the slots it does.
* **The override sticks.** The op is marked `tool_source: "operator"`, and a later `cam.plan` of the
  same job re-derives the rest of the plan *around* that choice instead of quietly putting its own
  cutter back. An op the planner chose says `tool_source: "plan"`.
* An accepted operation reports `state: "present"`, and accepting it again is refused rather than
  cutting the feature twice: `drop the job's own operation first with cam.toolpath.remove`.

### Posting an air cut: the same program, every Z lifted

The first time a program runs on a real machine, nobody has proved the post, the tool numbers or the
work zero against it. The standard rehearsal is an **air cut**: the same program with every Z shifted
clear of the stock, so the machine walks the whole path and nothing touches material.

```json
cam.gcode.export {"path": "~/e13g-air.nc", "air_cut": true}
cam.gcode.export {"path": "~/e13g-air.nc", "air_cut_mm": 32.0}
```

* **It is the same file, lifted.** The lift is applied where the `Z` word is written, inside the one
  post both dialects share: the same order, the same `G0`/`G1` blocks, the same feed words, the same
  `M6` tool changes, byte-identical `X`/`Y` words. The only difference is the number after every `Z`
  — which is the point, because the air cut has to prove *this* post and not a second code path.
* **`air_cut: true`** lifts by the job's own clearance height — the height it parks at, which is its
  safe plane raised to the post's proven 25 mm (`job.clearance.park_z`).
* **`air_cut_mm: N`** lifts by exactly `N` millimetres, rounded to the micron the program is written
  at. Give one or the other, not both.
* **A lift that would still cut is refused, with the numbers.** The program's deepest point, lifted,
  has to stand clear of the stock top (Z0) by the cutter's own flute length — how far the work zero
  can be wrong before a flute reaches material. The refusal names the deepest point, where the lift
  puts it, the margin it has to clear and the lift that would do it: `a lift of 6 mm would leave the
  tool at Z2.500, and it needs to reach Z12.000 (15.5 mm of lift)`.
* **The reply reports the shift**, so a caller asserts it instead of trusting it:
  `air_cut: {enabled, lift_mm, min_z_before, min_z_after}`. A program that cuts says
  `enabled: false`, `lift_mm: 0`.
* **The check judges the lifted file, not the program it came from.** An air cut is a different
  file — the same moves at different heights — so `cam.verify` runs on the moves the file commands
  (`Z + lift`), and the verdict is a statement about the file on the card. Every finding that is a
  statement about `Z` — `gouge`, `collision`, `rapid_into_material`, `below_table`, `through` — is
  answered by the lift, so posting an air cut of a program the gate refuses writes the air cut with
  no `force` and no override in its header. What the lift **cannot** answer is the bench: a clamp
  standing at the heights the lifted program flies is still a clamp, and that air cut is refused
  with the clamp named and the height it was met at. The reply says which program was judged —
  `check: {verdict, lift_mm, forced, failures, warnings, more}`, where `lift_mm: 0` is the program
  that cuts — and the sheet prints the same under the air-cut banner, with its own check section
  saying `judged as the air cut … every one N mm above` (ask for it with `verify: true` and it
  judges the air cut, because that is the file the page describes). The uncut-material and
  unfinished-allowance checks are not made of an air cut (it removes nothing) and the reply's
  `limits` says so.
* **Both the file and the sheet say so.** The program's first line is
  `(AIR CUT — nothing is cut, Z shifted +N mm)`, and `cam.setup.sheet` prints that same line at the
  top of the page (and in its `air_cut` field) until a cutting program is posted from the job, because
  the sheet and the SD card travel together.
* **In the panel**, the POST tab has an *air cut* checkbox and a lift field, and shows the exact line
  the file will carry before the button is pressed.
* **The profile's in-file probe block is refused**: the probe's own Z words are not the program's and
  would still go down to the stock, so the file would not be the same program with every Z shifted.
  Post the air cut with `probe.style` `off`, or probe as its own step.
* `cam.post` is the same command under the name the POST panel uses; `cam.gcode.export` is the
  registered id.

### Keep-outs: the volumes the program must not enter

A clamp is bolted over one corner of the blank. A fixture plate stands beside it. The rotary chuck
is behind the part. A feature was finished in an earlier setup and a hole saw must not go back
through it. None of that is in the toolpath's own geometry, and all of it is steel in the tool's
path — the check could not see one and the planner could not avoid one.

A job now declares them:

```json
cam.keepout.set {"keepouts": [
  {"name": "front clamp", "min": [-52, -32, -12], "max": [-38, -18, 6]},
  {"name": "chuck", "kind": "cylinder", "centre": [0, 62], "diameter": 25, "z": [-12, 8], "margin": 2},
  {"name": "fixture plate", "kind": "body", "body": "FixturePlate"}
]}
→ {"job": {"keepouts": [{"name": "front clamp", "kind": "box", "min": […], "max": […],
     "margin": 1.0, "words": "`front clamp` — box from (…) to (…) mm …"}, …]}}
```

* **In the job's own frame.** X and Y are centred on the blank and Z is 0 at its top, cutting
  negative — the frame every move and every finding is in, so a number copied from a `cam.verify`
  finding can be pasted straight into a keep-out and mean the same place. The setup sheet prints
  the same volumes in the blank's own frame (X and Y from its front-left corner, Z from its top
  face), because that is the frame the operator measures the real clamp in.
* **On a rotary job the frame is the bench's, and it does not turn.** The volumes are declared where
  the machine has them — a clamp bolted to the table stays 30 mm off the centreline at A0, at A90
  and at A270 — and every index is planned and checked against those same numbers, because the
  index turns the blank and not the bench. Nothing is counter-rotated per setup: a volume that slid
  round with the part would be a clamp attached to nothing, and it would move a jaw the operator
  declared clear into the bar's swing. Z still reads from the frame's datum (the highest any index
  of the blank reaches), so a jaw's height is one number for the whole program, and the sheet says
  which frame it is in. See `crates/engine/src/cmd/cam/checks.rs::rotary_report` — one bench, swept
  over the whole program.
* **`box`, `cylinder`, or a `body` of the design.** A `body` is resolved from the design's own
  bounds every time the job is planned, so a fixture that is modelled once follows the design when
  it changes and does not have to be measured twice. An operator who has already drawn the fixture
  should never have to type its corners in again.
* **A clamp bolted into a plate hole names the hole — and that answers a `clamp` warning.**
  `{"name": "rear clamp", "plate_hole": "Q6", "diameter": 12, "z": [-6, 20]}` is read as a cylinder
  standing on tapped hole `Q6`, with the centre taken from the machine profile's own `bed.holes`
  rather than retyped off a picture (`kind` may be left out; a keep-out bolted into a hole is a
  cylinder). The same id is what `cam.verify` reads: its `clamp` warnings exist only because the
  check cannot see the bench, and a hole the operator has declared **occupied** no longer asks the
  question — the declared volume is checked exactly instead, and a move that enters it is an
  `obstacle` **failure** naming the clamp, which stops the post. No other hole is affected: a clamp
  declared at `Q6` leaves `Q7`'s warning standing. A hole the plate does not have, a non-cylinder
  shape, a missing `diameter` or `z`, or a `centre` that disagrees with the hole is refused by name
  with the plate's own ids to choose from.
* **A margin, and it is used.** One millimetre by default — a clamp strap's thickness and the room
  a hand-measured fixture needs. It is added to the width **and** the height of the volume, and it
  is the same margin the check and the planner use, so nothing can be routed clear and then called
  an obstacle.
* **The whole tool, not the tool's axis.** The keep-outs are tested against the swept solid of the
  cutter, the shank above the flutes, and the collet nut and holder above that — as stacked
  sections at their own radii. A tall clamp beside a shallow pocket is met by the cutter's own
  radius; the same clamp under a deep pass is met by the nut, which is the collision that actually
  happens. A section only counts at a height it really occupies, so a short clamp cannot be hit by
  a holder standing 30 mm above the work.
* **The planner routes around them.** An area-clearing operation (`face`, `pocket`, `adaptive`)
  has the keep-out's footprint **cut out of its region**, grown by the widest part of the tool that
  can meet the volume over that pass — so the tool passes beside the clamp at its own clearance and
  the last pass hugs that boundary. A rapid that would cross one is **retracted over the top** of
  it: up, across, and down exactly where the segment said it was going. If the lift it would need
  is past the height the spindle has above the work, that is a refusal with the number in it.
* **A cut that has to enter one refuses the operation by name** — never a silent skip. A contour
  with a piece missing is a part with a piece missing, so `cam.toolpath.add` fails and says which
  keep-out is in the way and how far inside the cut had to go. Cut the operation in a region that
  leaves the keep-out out, or move the clamp.
* **`cam.verify` gains `obstacle`, a failure.** A move that enters a declared keep-out is reported
  like a gouge — it **stops the post** — naming the keep-out, the operation, the move and how far
  inside it went: `obstacle front clamp · pocket-1 · move 42 · 1.20 mm into a keep-out · at (…)`.
  A warning here is a tool holder meeting a steel clamp at 1800 mm/min.
* **The viewport draws them**, translucent in the warning tone, wireframed, each labelled with the
  operator's own name — over the stock and under the paths, so the path visibly bending round one
  is the picture that says the plan is honouring it. The volume drawn is the volume checked, margin
  included.
* **No keep-outs, no change.** A job that declares none plans, checks and posts byte-for-byte what
  it did before (the pinned `e13g-setupA` program, sha256 `b1d36d95…`, and its pinned simulated
  field, `c8e66f37e582b086`): every part of this is additive and off by default. Both pins are the
  same program the gate was proven on, whose older values were `e1cfad40…` / `bbde1b4bf0542caa`;
  they moved before the thermoplastics landed, in the rotary/setup-body snapshot (`3d5ca0b0`) and
  the keep-out one (`02b1aebc`), not in the CAM-materials change.
* **The `limits` say what was honoured.** A clean verdict lists the volumes it checked against, so
  a report that passes is not a report that silently never looked.

### Fixtures: the solids that really stand on the table

A keep-out is a **volume the planner is told to stay out of** — a box the operator guessed at,
with a margin. That is the right idea at the wrong resolution for the thing that actually holds the
work: a benchtop vise occupies the same envelope as the part, and "safe with respect to stock" is
not a safety property. So a setup can also declare its **fixtures**: the vise jaws, the parallels,
the clamp straps, as the solids they are.

```json
cam.fixture.set {"fixtures": [
  {"name": "fixed jaw", "kind": "prism", "axis": "y", "span": [-30, 30],
   "profile": [[-65, -10], [-55, -10], [-55, 8], [-59, 8], [-59, -2], [-65, -2]], "margin": 0},
  {"name": "moving jaw", "min": [52, -30, -10], "max": [62, 30, 8]},
  {"name": "parallel", "kind": "body", "body": "ViseParallel"}
]}
→ {"job": {"fixtures": [{"name": "fixed jaw", "kind": "prism", "axis": "y",
     "profile": […], "span": [-30, 30], "margin": 0.0,
     "words": "`fixed jaw` is a 6-sided prism extruded along y from -30.00 to 30.00 mm …"}, …]},
   "verify": {"verdict": "FIXTURE", "findings": [{"kind": "fixture", "severity": "failure",
     "fixture": "fixed jaw", "part": "collet & holder", "line": 2147, "move": 4121,
     "into_mm": 0.50, "why": "the collet & holder meets the fixture `fixed jaw` here: …"}]}}
```

* **A fixture is not a keep-out, and the two lists stay apart.** The planner *routes around* a
  keep-out; it does nothing about a fixture, because a fixture is not a guess to be avoided but a
  thing to be measured — the operator decides whether the program changes or the fixture does. Both
  are resolved by the same code into the same geometry, so the two can never disagree about where
  the steel is.
* **`box`, `cylinder`, `prism` or a `body`.** A `prism` is a closed `profile` polygon extruded along
  `axis` over `span` — `[x, z]` pairs for a `y` prism, which is how a vise jaw is drawn: an L seen
  from the side, identical along its length, with the step the parallel sits on left out of the
  solid. A `body` follows the design's own bounds, so a vise modelled once does not have to be
  measured twice.
* **The whole stack is swept, as one composite.** The flutes from the tip up, the shank above them,
  the collet nut and holder above that, at their own radii, at the height they really occupy — so a
  Ø3.175 cutter that clears the jaw by half a millimetre is still a crash when its 8 mm nut, 20 mm
  up the tool, is inside the jaw. Sweeping the tip and calling it clear is the bug this check
  exists to catch.
* **The finding is attributable.** A move that enters a declared fixture is a `fixture` **failure**
  that stops the post, and it names the block, not the category: `line 2147, collet & holder vs.
  fixed jaw at Z −3.20 · pocket-1 · move 4121 · 0.50 mm into a fixture · at (…)`. `fixture` is the
  operator's own name, `part` is the section of the tool that met it (`flute`, `shank`,
  `collet & holder`, `tool body`), and `line` is the line of **the file on the card** — the number
  counts the override header on a forced post, so it stays the line to open. Given the file and the
  finding, the jump is one keystroke.
* **The kind is its own verdict.** `FIXTURE` ranks with `OBSTACLE` and `GOUGE`: a tool in the vise
  is not a part with material left standing, it is a broken cutter and a bent spindle.
* **The setup sheet prints them**, measured in the blank's own frame exactly as the keep-outs are,
  under `FIXTURES  (the whole tool is swept against these)`.
* **No fixtures, no change.** A job that declares none checks and posts byte for byte what it did
  before — the pinned `e13g-setupA` program is the proof, and a job with an explicit empty list is
  the same bytes as one that never had the field. `cam.verify`'s `limits` say which fixtures were
  swept, and say nothing extra when there are none.

### Checking a program before it runs: the thirteen things that stop a Carvera

`cam.verify` is what stands between a job and the machine. It sweeps the program the job would post
and reports every place it would crash, gouge or rub — and, just as importantly, it says what it
could **not** judge instead of passing it over.

```json
cam.verify
→ {"verdict": "COLLISION", "findings": [{"kind": "collision", "severity": "failure",
     "op": "pocket-1", "move": 118, "at": [12.7, -8.4, -6.2], "into_mm": 0.8,
     "why": "…", "fix": "…"}], "warnings": 0, "limits": ["…"]}
```

**Failures stop a post; warnings do not.** Every post runs the check first — there is no flag to
skip it, and `verify: false` is refused rather than obeyed, because a check that can be switched
off silently is a check nobody runs. A program with a `failure` writes **no file**: the reply is
the findings, each naming its operation, move, depth and direction (`0.40 mm into the part`,
`into the table`, `through the blank`) and the sentence that says what to change. A `warning` is
advice about a cut that will still cut, so it is reported and printed and never blocks.

### Posting over a failed check

The operator is the authority on their own machine, so the gate has a way past it — and only one
that leaves a mark:

```json
cam.post {"path": "~/e13g-a.nc", "force": true}
→ {"path": "…", "bytes": 792862, "check": {"verdict": "GOUGE", "forced": true,
     "failures": ["gouge · pocket-1 · move 812 · 0.40 mm into the part · at (…)"], "warnings": []}}
```

* The program's **own header comment** carries the override: `( POSTED OVER A FAILED CHECK — … )`
  and then each failure, before the provenance and before the first move. A file read at the
  machine, a day later, by someone who was not at the screen, says what it was written over.
* `cam.setup.sheet` prints the same lines at the top of the page and in its `post_override` field —
  no `verify: true` needed, because this is a fact about the file, not a description of a check.
* The note clears when the job changes or when the next program the check passes is posted.

| Kind | Severity | What it catches |
|---|---|---|
| `obstacle` | failure | the tool — **the whole envelope, holder included** — enters a keep-out volume the job declared: a clamp, a fixture plate, the chuck. Named by `obstacle` |
| `gouge` | failure | the flutes cut into the part where the design leaves material |
| `edge_left` | failure | **a deburr did not break the edge it was asked to**: the bevel is measured on the simulated stock along each rim the plan recorded, on the rim's material side, and a length of it is still a square corner. The finding names the edge (`e1`), its kind and length, the dihedral angle and the two surfaces it joins, how many millimetres of it stand square, and the bevel the pass managed against the break that was asked for (`0.60 mm of the 1.00 mm a 2.00 mm edge break asks for`). It is what a bit whose flank cannot reach the commanded break leaves — a point too blunt, a waist too narrow, or a pass driven past the flank so the groove's walls went vertical |
| `missed_material` | failure (warning for a corner fillet) | the **complement of a gouge**: material the design says must come off is still standing when the program ends. `(stock − part)` is rasterised on the simulation's own grid and diffed against what the simulation cut, so a forgotten region, an island offset that stopped short and a stepover too coarse to clean the floor each appear as a place — the location, the depth still standing, and the fraction of that region that is untouched — rather than as a category. Claimed over the part's own footprint only: the blank's margin around the part is offcut a job may leave on purpose. The one **warning** is the fillet a round cutter cannot help leaving in an internal corner — a place no larger than twice its radius squared whose nearest pass stopped within `r(√2 − 1)` of it: no path with that cutter could take it, so it is advice, not a refusal |
| `collision` | failure | the **shank, the collet nut or the holder** meets the stock, or a holding tab is cut — the crash that costs a tool and a machine at a Z that was fine for the tip |
| `rapid_into_material` | failure | a `G0` that moves X/Y at a Z below the stock top through material that is still standing: a crash at zero depth of cut |
| `below_table` | failure | any Z below the table's surface or below the machine's Z travel |
| `through` | failure | a cut that goes through a floor the design leaves |
| `exceeds_flute` | failure | a pass deeper than the tool's flute length, or a stepdown/stepover past the preset's |
| `spindle` | failure | a move that removes material while the program has the spindle stopped — an `M5` before the first cut, no `M3` at all, or a stop or speed change written with the cutter still in the work |
| `spindle_speed` | failure | the spindle turning at a speed other than the one the operation declares, or above the machine's own `spindle.max_rpm`. The finding names the commanded speed, the actual one and the move |
| `feed_ceiling` | failure | the feed is past a ceiling that does not depend on the material: the machine profile's own `feeds.max_feed_xy` (3 000 mm/min on a C1, Makera's post clamp) and `feeds.max_feed_z` for a plunge, or `rpm × flutes × the tool's own max chipload` — the heaviest chip any of that cutter's library presets takes. Cited with the number it computed, so the operator sees which limit fired |
| `clamp` | warning | a move below the blank's top within the tool's reach of a tapped hole a clamp can bolt into. It names the hole: the check knows where the plate's holes are and cannot see which of them hold clamps, so this is an advisory, not a refusal. Declare the clamp with a keep-out's `plate_hole` and that hole is answered exactly — the warning for it goes away and the declared volume is checked as an `obstacle`, which does stop the post |
| `load` | warning | an operation cutting harder than its material preset allows |
| `chipload` | warning | `feed / (rpm × flutes)` outside the band this build uses for the blank's material |
| `chipload_under` | warning | **the low side, for the materials that lose the cut on it.** The feed is below the blank material's own presets by a fifth or more — compared with *that material's* chip per millimetre of diameter for this cutter (`0.032 × Ø` on PVC), not with the wide band — so the tooth slides instead of shearing, the wall warms and a thermoplastic's swarf goes pasty and strings out of the kerf. The finding carries the arithmetic (the mm per tooth it runs, the mm the material's own presets take, the ratio, the cutter's diameter, the speed and the flutes), the hazard point under which a thermoplastic rubs, and the feed to raise to at the same rpm. Raised for PVC, CPVC, ABS and the general plastic band; never for aluminium, whose damage is on the high side, and never for a material the library publishes no ratio for |
| `plunge_under` | warning | the same judgement on the **plunge as its own number**: a straight Z-only descent is held to a third of the chip the same cutter takes side-on, because the centre of a plunging cutter has no surface speed. A `plunge_under` says whether the operation plunges straight or ramps — read from the program's first descending cut, not assumed — and its `fix` is the plunge rate to use, or a steeper ramp where the entry already ramps. Never a failure: the program still posts |

* **The whole tool, not just the tip.** The check knows the tool's diameter, flute length, shank and
  overall length from the job's rack and the 126-tool library, and it holds all of them against the
  height field the simulation sweeps. A holder is judged at its own radius, which is why a
  toolchange above a clamp is caught.
* **The bench is the profile's, not a guess.** The table is the blank's own underside (`z = -stock`
  thickness), the plate and its tapped holes come from `machine.plate()` and `machine.bed.holes`,
  and each is named in `limits`, so the reply never implies a check it did not run.
* **The holder's diameter is a lower bound, and says so.** No source publishes a collet nut's
  outside diameter; the check uses the widest collet the spindle takes (`spindle.max_shank_dia`) and
  states it in `limits`. A real nut is wider, so this check can miss and never over-reports.
* **`UNKNOWN` rather than a clean bill.** A design edited since the job was planned, a body that
  cannot be triangulated, a cutter smaller than one cell: each lands in `unknown` and the verdict
  says `UNKNOWN`. A check that cannot see must not say `OK`.
* **Through-cuts are not gouges.** The table tolerance is a quarter millimetre, because
  `cam_plan` deliberately cuts 0.2 mm past the material for breakthrough; the through-contour false
  positive that came before this (`t_ac45491f`) is a test in the suite.
* **The spindle is judged from the program's own words, and an air cut needs none.** The check walks
  the `M3`/`M4`/`M5` and `S` words the post will write, at the move each one precedes, and holds
  every move that removes material to the state it runs in. A word written with the cutter still in
  the work — a stop, or a speed change — is a failure at that move. A move removes material only
  when its tip is below the surface standing where it cuts, so a program that cuts nothing is clean
  without a single `M3`. The `G4` dwell after each word is carried with it and reported, but not
  judged: the C1's spindle is closed-loop and no source publishes how long it takes to reach speed.
* **Two feed ceilings, and they are not the chip-load band.** The band asks whether a chip suits
  the blank's plastic and answers as advice; the machine's clamp and the cutter's own heaviest
  published chip answer whether the machine and the tool will take it, and stop the post. They are
  separate finding kinds so the operator can see which one fired, and each cites the profile field
  or the computed number it used.
* **The sheet carries it.** `cam.setup.sheet {"verify": true}` prints the same two lists under the
  words `FAIL` and `WARN`, with the operation, the move and the position, so the page on the bench
  and the reply say the same thing.

### The file is read back before it is written

`cam.verify` walks the **plan**. The post then writes text, and until now nothing read that text:
tool-change order, arc emission, the work-zero subtraction, unit handling, comment stripping and
which `M` and `G` words came out were all unverified, so the gate was gating the wrong artifact.

Every `cam.gcode.export` / `cam.post` now re-parses the program it just rendered, in the same terms
the plan is stated in, and holds the two to each other before the bytes reach the file:

* **Every move, both ways.** Each planned segment must be carried by a block at the planned place,
  rate and tool; every block must either carry a planned segment or be one of the four things the
  post documents itself as adding (the lift to the safe plane, the traverse at it, the retract, the
  tool-change park). A mismatch names the line, the block and the planned move it was held to — and
  a planned move the emitter wrote no block for (a move that goes nowhere) is carried as the point
  it is, not reported as missing.
* **No compensation words.** `G43`, `G49`, `G41`, `G42` are refused by name: length and cutter
  compensation are firmware-side on this machine (`M6` / `M491`), so a `G43 H…` is ignored at best —
  the tool drives to the wrong height — and a halt at worst.
* **No 4th-axis word outside an index.** An `A`/`B`/`C` word is accepted only after the
  machine-coordinate park the post writes before turning the part. This is the same rule the post's
  own `validate` applies to the document, applied to the bytes, so the two cannot drift apart.
* **Arcs stay arcs.** A `G2`/`G3` block must be at the planned centre, radius, direction and end; a
  chord chain must stay on the planned circle within the tolerance the post linearises at. A
  linearised arc that leaves its circle is a fault, not an approximation.
* **The same check on the file.** `cam.verify` is then run on the **re-parsed** program and its
  findings are compared with the plan's: same kinds, same operations, same depths, same count. If
  they differ, the plan is right and the file is wrong — the difference is reported as a fault in
  the post, not as a reason to re-plan. A raster finding (`missed_material`) is compared by what it
  is about — its kind and its operation, and how many places of that operation it named — and not by
  the point it was sampled at or the depth measured there: that point is the first cell of a region
  in raster order, and the same part scores 25.50 mm at one cell and 25.75 mm two cells over, while
  every move's position is already pinned to 1.6 µm by the round trip.

The reply carries what was read, in numbers a caller can assert rather than in a verdict alone:

```json
cam.gcode.export {"path": "~/e13g-a.nc"}
→ {"readback": {"lines": 40537, "moves": 40484, "planned": 38075, "arcs": 0, "planned_arcs": 30,
                "round_trip": true, "same_findings": true, "faults": [], "notes": [],
                "machine_blocks": 0, "slots": [1]}}
```

A fault in the text is a fault in the **post**, so nothing is written: the refusal lists each one
with its line. `force: true` writes it anyway and puts the faults in the header comment, exactly as
it does for a failed check — the operator is still the authority on their own machine.

What the readback cannot promise is said in `notes` rather than passed over: a rotary program's
per-index field is checked on the plan (the file's turn is held move for move, but a height map
cannot hold a wall), and blocks that move the machine in its own coordinates — the zeroing routine,
the probe, the park before a rotary index — are counted, not followed, because the plan has no move
in them either.

### Drilling and boring

A `drill` op takes the face's **round** holes and emits a drilling cycle at every one of them; a
`bore` helices a smaller cutter into the same holes. Both take `peck` for the drill and `depth` for
the floor.

* **The bit must be the hole's size.** A drill cuts only the hole its own diameter, so every hole
  on the face is matched to the operation's drill within **0.05 mm** (a drawing rounds 1/8 in to
  Ø3.2). A hole that does not match is **refused by name**, with the diameters that would fit:
  `the Ø5 hole at (20.00, 15.00) has no tool: T1 is Ø3.175 … — nearest Ø4 (T2), Ø6 (T3)`. Nothing is
  skipped: an op either drills all its holes with its own bit or it is refused.
* **No canned cycle, ever.** `G73`, `G81`, `G82` and `G83` are not implemented by either Carvera
  controller: Makera's supported-code list has none, `Robot::on_gcode_received` in
  `MakeraInc/CarveraFirmware` v1.0.8 (and Community 2.2.x) picks a motion mode only for G0–G3 and
  **silently ignores** any other G number, and the Smoothieware `drillingcycles` module that would
  handle them ships disabled (`drillingcycles.enable false`, absent from both config dumps). A
  `G83` line would therefore drill nothing at all. The peck cycle is emitted as explicit `G0`/`G1`
  moves, and the drill's descent back into the hole is a feed, never a rapid.
* **Feed per revolution is derived, not converted.** Where a tool carries a chipload
  (`feed_per_rev`, mm/rev — from a library preset or from `tools[].feed_per_rev`), the cutting feed
  is `feed [mm/min] = rpm [rev/min] × feed_per_rev [mm/rev]`; the formula is written once in
  `tool_library::feed_from_per_rev` and the tool's `notes` show the arithmetic. A drill's only
  cutting motion is its plunge, so its plunge rate is the same derived number. Makera's own drill
  presets publish neither a feed nor a chipload, so they feed at their published plunge rate — the
  note says so rather than inventing one.
* **The machine's limits apply to drilling too.** The floor is checked against `envelope.z_check`
  (135 mm, not the marketed 140) and `stock.size[2]`; the shank against `spindle.max_shank_dia`
  (8 mm); the collet is derived and an `S6` (8 mm) shank reports no collet on 2.2.0c, which drops it.
* **The hole is in the simulated stock.** A drilled hole lowers the height field at the bit's
  radius to the floor, so `cam.sim.run` and the Manufacture stock show the hole — not only the
  toolpath. The drill job's pinned simulation (`checksum efffe42b8b580e12`, 15 moves, 12 cut,
  `min_z −6`) is the second pinned expectation beside the demo job's.
* **A face with two hole sizes is two operations.** One bit cannot cut both, so an operation names
  the size it takes — `hole_diameter: 3.4`, matched within the same 0.05 mm — and the face's holes
  of that size are the ones it drills (or bores). `cam.job` reports each operation's `holes` and the
  `hole_diameter` it was given, and the setup sheet lists them per operation. A size the face does
  not carry is refused with the sizes it does: `no hole of this operation is Ø8.000 mm within 0.05
  (the holes it can see are Ø2.500, Ø3.400)`. Naming a `region` narrows the same list by *where*
  the holes are instead of how big, and both end in one set.

```text
# the E13g head floor: two sizes on one face, two bits, two operations
cam.toolpath.add {"op": "drill", "tool": 1, "depth": 6.0, "hole_diameter": 2.5}
cam.toolpath.add {"op": "drill", "tool": 2, "depth": 6.0, "hole_diameter": 3.4}
```

### Drilling the machine's plate: mounting holes with no plan

A part bolted to the bed needs holes at the bed's own tapped holes, not at a feature of the model.
The same `drill` op takes them by the **id printed on the table**:

```json
{"op": "drill", "depth": 8, "tool": 2, "bed_holes": ["D4", "D5", "D6"]}
```

* **The coordinates are the machine's, never retyped.** `Bed.holes` in the profile
  (`crates/engine/machines/carvera_c1.json`, parsed by `machine.rs`) publishes each hole's id, centre
  on the plate, bore and whether it takes a dowel; the operation carries only the ids and resolves
  them in the job's frame (the blank's centre) every time it is planned. A plate measured again
  moves the drill with it. A test walks `profile.bed.holes` for each id and asserts the planned
  coordinate to 0.01 mm.
* **The bit's diameter is the picked tool's.** Nothing infers a drill from the hole; `tool` (or the
  job's first tool) must be a `drill`, and its diameter is what the program plunges.
* **One depth for the selection, a per-hole override for a step.** `depth` is every hole's floor in
  mm below the stock top; `bed_holes: [{"id": "D4", "depth": 6}]` overrides one hole.
* **The peck is the material's, capped by the flute.** A hole is pecked because of what it is
  drilled into, so the bite comes from the job's stated material — one drill diameter in
  aluminium (`PECK_ALUMINIUM_DIAMETERS = 1`, long continuous chips that pack the flutes), three in
  plastic (`PECK_PLASTIC_DIAMETERS = 3`, a softened chip that welds back onto the wall), each
  capped at half the flute (`PECK_FLUTE_FRACTION = 0.5`) because the chip still has to fit in the
  flutes that carry it out. The depth is then split into the **fewest whole pecks** that keep every
  bite within that number (an 8 mm hole on a 12 mm flute is two 4 mm pecks, not 6 mm and 2 mm), a
  hole no deeper than one bite is not pecked at all, and a caller's `peck` overrides the rule.
  **A job that states no material — or one with no rule of its own, like brass or hardwood — keeps
  exactly the flute-length rule** (a hole deeper than half `flute_length` is pecked); no material is
  assumed on its behalf. The operation's row says which rule chose the peck, with the arithmetic.
  Every peck clears to the job's own `safe_z`, so the drill leaves the hole between bites and not
  merely backs up one peck; a test asserts that on the planned program and again on the text read
  back from the posted file. Still no canned cycle: every peck is an explicit `G0`/`G1`.
* **A hole outside the blank is refused at the post, by its id.** The toolpath is planned so the
  mistake is visible; `cam.gcode.export` then refuses with the hole's name, the blank's size and how
  to fix the clamp (`blank_xy`). A plate-hole job is also verified whether or not `verify` was asked
  for — the thing a wrong Z would hit is the bed.
* **The setup sheet names the holes** in the same ids the plate carries (`bed holes D4, D5, D6`),
  and `cam.job` reports each operation's `bed_holes` with the resolved `at`, `depth` and the plate's
  own `bore`.
* **In the viewport**, the table's holes are pickable: the Manufacture panel's `Drill` kind carries
  a *Pick on the table* mode, a click toggles a hole, shift-click extends, and hovering names the
  hole by its id.

### Regions: cutting part of a face, not all of it

An operation cuts its face's whole area unless it names a `region`. That is what every job did
before a region existed, so a job without one plans exactly as it did — and `cam.job` says so
rather than leaving it to be assumed:

```text
cam.job → {"job": {"operations": [{"id": "pocket-1", "region": {"kind": "face", "loops": [],
                              "area": 2000.0, "bounds": [-30, -20, 30, 20]}, …}], …}}
```

A region is a part of that face, named one of three ways:

* **`region: {loops: [2]}`** — the ordinals of the face's own boundary loops, counting **from 1**.
  `cam.job` reports them (`job.loops[]`: `ordinal`, `depth`, `hole`, `area`, `bounds`, `centroid`
  and the boundary `points`), so a caller picks one by what it is instead of guessing. Loop 1 is
  always the face's outline; every other loop bounds a void of the face — the mouth of a pocket, or
  a hole — which is the part you usually want to cut. On a plate with two pockets, loops 2 and 3
  are the two pockets: two operations, each `{"loops": [2]}` and `{"loops": [3]}`, cut them
  separately. Whatever is nested inside a chosen loop comes with it as a void, so an island standing
  in the pocket is left standing and the cutter is kept clear of it.
* **`region: {polygon: [[x, y], …]}`** — a boundary of the caller's own, mm in the job's stock
  frame (X and Y from the blank's centre, like every coordinate of a job). It must enclose an area,
  not cross itself, and lie on the face's material; a polygon that reaches off the face, or across
  one of its holes, is refused with the area that is off it.
* **`region: {sketch: <id>}`** — a sketch whose closed profiles the operation follows: each closed
  profile of the drawing becomes a loop of the region, resolved again every time the job is
  planned, so editing the text moves the cut. This is how lettering is machined —
  `sketch.text` builds the letterforms as sketch geometry and this points the cutter at them — and
  the sketch has to lie in a plane parallel to the face it is engraved in.

**The region `cam.job` prints is handed back whole.** The view's `region` carries the selection
(`loops`, `polygon`, `sketch`) and, beside it, what the plan measured: `kind`, `area` and `bounds`.
The selection is what is read; the other three are the report the view exists to give, measured
again when the operation is planned, and passing them back is not an error. The one word that is
read rather than reported is `kind: "face"` with nothing named beside it: that is the view's
spelling of **the whole face** — the region of most operations in a real job — and it is added back
as the operation it was, exactly as leaving `region` out would be. (Answered that way, a word and a
selection are two answers to one question, so `{"kind": "face", "loops": [2]}` is refused by name.)
A sketch operation's region therefore lists the loops its sketch resolved to beside the sketch itself — those are the
view's picture of the area, not face loop ordinals, so the operation is stored with the sketch
alone and resolved from the drawing every time it is planned. An operation can be copied out of a
job and added back with no key retyped:

```text
# a 20 x 20 pocket's mouth out of the blank, on the same top face a whole-face pass would clear
cam.toolpath.add {"op": "pocket", "depth": 3.5, "region": {"loops": [2]}}
cam.toolpath.set {"id": "pocket-1", "region": {"loops": [3]}}   # re-target it
cam.toolpath.set {"id": "pocket-1", "clear_region": true}       # back to the whole face
```

```text
# copy an operation out of the view and back in under another id: the pieces as printed, and the
# words the caller has to know anyway — `b` is setup 1, `T1` is slot 1
cam.job → {"job": {"operations": [{"id": "relief", "op": "contour", "setup": "b", "tool": "T1",
             "depth": 9.521, "side": "outside",
             "region": {"kind": "sketch", "loops": [1], "sketch": 5, "area": 3436.8,
                        "bounds": [-20, -15, 20, 15]}, "cut": {…}, …}]}}
cam.toolpath.add {"op": "contour", "id": "relief-copy", "setup": "b", "tool": "T1", "depth": 9.521,
                  "side": "outside",
                  "region": {"kind": "sketch", "loops": [1], "sketch": 5, "area": 3436.8,
                             "bounds": [-20, -15, 20, 15]},
                  "cut": {"feed": 800, "plunge": 200, "rpm": 12000, "stepdown": 1.0,
                          "stepover": 0.4536, "stock_to_leave": 0.0}}
```

**Its `tabs` go back the same way.** A contour's `tabs` prints as
`{count, width, height, start_deg, top_z}`; the first four are the request's and `top_z` is where
the plan measured the tabs standing — accepted beside them and read by nothing, so the object is
handed over whole like the region.

What a region refuses, and why — each of these is one message, not a silently smaller cut:

| Refused | Message |
|---|---|
| `loops: [0]` | loops are numbered from 1 (loop 1 is the face's outline) |
| `loops: [7]` on a 2-loop face | the face has 2 loop(s), so there is no loop 7 |
| `region: {}` | `region` names nothing: give `loops` or `polygon`, or leave it out |
| `kind: "face"` beside `loops`/`polygon`/`sketch` | says `kind: "face"`, which is the whole face, and also names loops: the whole face is `{"kind": "face", "loops": []}` |
| `loops` **and** `polygon` | either the face's loops or a boundary you draw, not both |
| a polygon that is a line | enclose no area: a region is an area, not a line |
| a polygon that crosses itself | crosses itself between corner i and corner j |
| a polygon off the face | does not lie on the face: N mm² of it is off the face's material |
| a region on a `face` op | a `face` operation skims the whole blank, so it takes no `region` |

**The cutter stays inside it.** Every planner builds its path by offsetting the area it is given
inwards by the cutter radius (plus any `stock_to_leave`), so a region is not a hint: it is the area
the motion is built from. Before a narrowed operation joins the job its plan is walked against the
region — every cutting move, sampled along the arc where there is one — and a plan whose cutter
comes within the radius of the region's boundary (or crosses it) is refused:
`the plan for pocket-1 leaves the region it was given: cutter at (x, y) mm, … from the region's
boundary, on segment N`. That check lives in `cam-core` (`cam_core::select`), with the ledger of
which loop is inside which, so the region a viewport click binds and the region the planner keeps
the cutter inside are the same object.

**Pick it in the viewport.** The Manufacture viewport draws the face's loops over the stock (the
`region` layer of `cam.view`, on by default); the operation the toolpath panel has selected — its
card's title is a button, and the newest operation by default — draws its own region in amber, over
the toolpaths it has to be distinguishable from. A click inside a loop binds that loop to that operation, and a click on the face's material
inside the outline (loop 1) puts it back on the whole face; the operation's card also carries a
`whole face` button, which is the easy way back when the material left on the face is a thin ring.
Each loop is a handle (`manufacture:loop:<n>`) and the card's button is another
(`manufacture:region_face:<id>`), so a script can click either without guessing pixels:

```text
ui.handles → {"handles": [{"name": "manufacture:loop:2", "x": 812, "y": 431}, …]}
ui.click {"x": 812, "y": 431}
cam.job → {"job": {"operations": [{"id": "pocket-1", "region": {"kind": "loops", "loops": [2], …}}]}}
```

A region belongs to the operation, so it is the document's: it survives a save, a reopen and an
undo with the rest of the setup, and a design reopened elsewhere plans the same sub-region job.

`cam.setup.sheet` prints the page an operator stands at the machine with:

```console
cam.setup.sheet {"path": "/tmp/end-cap.html"}   # the printable A4 page
cam.setup.sheet {"path": "/tmp/end-cap.txt"}    # the same content, fixed-width text
cam.setup.sheet {}                              # no file: the tables and the text come back in the reply
```

Every number on it comes from the job that was planned, so the sheet cannot disagree with the
program beside it: slot, type, diameter, collet, rpm, feed, stepdown and stepover per tool, and the
operations in run order with their depth and time.

### The zero the controller asks for, and the line to resume on

The Carvera's zero entry is **"X/Y distance from anchor 1 or 2"**, not a coordinate: the blank is
clamped into an L-bracket on the plate and the operator types how far the work zero sits from that
bracket's inside corner. `cam.setup.sheet` prints it for both anchors — `anchors[].id`, `corner`,
`on_plate` and the signed `offset` to type — and the program's own header carries the same two
numbers, because the file is what travels to the machine:

```text
( anchor 1 [front-left]: X Offset +46.087  Y Offset +21.587 mm — the number the controller adds to anchor 1 )
( anchor 2 [middle]: X Offset -43.913  Y Offset -24.063 mm — the number the controller adds to anchor 2 )
```

The coordinates below them are already in that zero. The numbers are what makes the same file
re-zeroable at the other anchor, or after a re-clamp, without posting it again. A 4th-axis program
carries none of them: the rotary zero is the chuck end of the centreline and the controller's anchor
entry is an X-only distance there, so there is no X/Y pair to type.

The only recovery this machine sanctions is pause → jog Z up → MDI `goto N` → resume, so the sheet
carries the index to it: `resume` is one row per operation — `line`, `op`, `tool` — with `line`
counted from 1 at the file's first line, as a text editor counts it. The numbers are read off the
posted text itself (a `( resume <op> <kind> :: tool <T>, … )` banner stands immediately before each
operation's first move, quoting the rack's cutter by name, shape, Ø, flutes, flute length and rpm),
so the page and the file cannot disagree; a one-operation program gets a one-row table.

### Where the part sits in the blank

`part_offset` is the placement, in millimetres, measured from the blank:

* **X and Y** — the part's box centre from the blank's centre. `[0, 0]` is the centred part every
  job had before a placement existed; `[20, -5]` shifts it 20 mm toward +X and 5 mm toward −Y, which
  is what leaves a clamp allowance on one side of a larger plate.
* **Z** — the part's bottom above the blank's bottom. `0` stands the part on the blank's floor (the
  historical default); `2` stands it on a 2 mm sacrificial layer so a through profile can cut past
  the part without cutting the table.

Omitted is `[0, 0, 0]`, and the job reports it back rather than leaving the caller to assume it:

```text
cam.job.create {"stock": [120, 80, 12], "part_offset": [20, -10, 0]}
→ {"job": {"stock": {"size": [120.0, 80.0, 12.0], "part_offset": [20.0, -10.0, 0.0],
                     "part_size": [100.0, 60.0, 10.0], …},
           "face_z": -2.0, "region": {"bounds": [-30.0, -40.0, 70.0, 20.0], …}, …}}
```

The machined area is the part's own face, resolved in the blank's frame, so the toolpath and the
posted program both move with it — the blank does not.

### Where the blank sits on the bed

`blank_xy` is where the blank is **clamped**, in millimetres from the bed's front-left corner — the
frame the machine profile's own tapped holes are published in, X to the right and Y away from the
operator:

```text
cam.job.create {"stock": [160, 100, 12], "blank_xy": [96, 120]}
→ {"job": {"stock": {"size": [160.0, 100.0, 12.0], "blank_xy": [96.0, 120.0],
                     "past_edges": [0.0, 0.0, 0.0, 0.0], …}, …}}
```

Omitted is the plate's centre (`bed.x / 2`, `bed.y / 2` — `[180, 120]` on the Carvera's 360 × 240 mm
plate), which is where every job before a placement put it, and the reply always reports the resolved
number. It moves **no toolpath**: the program's X0 Y0 is the blank's own corner
(`Frame::for_stock` in the post), so the same job clamped anywhere posts byte-identical G-code. It is
a fact about the physical setup — saved with the design, replanned when the design is opened again,
and drawn by the viewport as the plate's position under the blank.

A blank that hangs past the plate is **accepted** and reported: that is the setup the picture exists
to warn about. It is measured per edge in `past_edges` (`[-X, -Y, +X, +Y]` millimetres) and said in
words in the job's own `warnings`:

```text
cam.job.create {"stock": [160, 100, 12], "blank_xy": [340, 120]}
→ {"job": {"warnings": ["the blank hangs past the 360 × 240 mm bed: 60.0 mm past +X — clamp only what is on the plate"],
           "stock": {"blank_xy": [340.0, 120.0], "past_edges": [0.0, 0.0, 60.0, 0.0], …}, …}}
```

A blank placed **off the plate altogether** — every millimetre of it in the air, so nothing can be
clamped — is refused, naming the plate field the placement broke:

```text
cam.job.create {"stock": [160, 100, 12], "blank_xy": [600, 120]}
→ engine.execute: invalid parameters for `cam.job.create`: bed.x: a blank placed at 600.00 × 120.00 mm
  on the plate covers 520.00..680.00 mm on X, and the plate is only 0.00..360.00 mm on X: it is off
  the plate, not on it
```

A blank **bigger than the machine** is still refused by `MachineProfile::check_stock`
(`envelope.x` / `envelope.y`) before any placement is looked at: whether a blank is a blank the
machine can take at all is a different question from where an operator clamps it.

The setup sheet prints the placement, including the corner the operator probes — the blank's centre
on the plate, and the program's X0 Y0 in the same frame:

```text
On the bed  centre X 96.00  Y 120.00 mm on the 360.00 × 240.00 mm plate; its bottom-left corner
            (the program's X0 Y0) at X 16.00  Y 70.00 mm on the plate
```

### The second side: two setups and the flip

A job has always been one setup: the blank as clamped, one program. A two-sided part needs two. The
second side is the same body turned over, and `cam.flip.plan` works out where the blank has to sit on
the plate so that both sides are cuttable:

```text
cam.flip.plan {"blank": [160, 160], "part_radius": 73}
```

The plate frame is the one `blank_xy` uses, so the plan's numbers and the profile's hole ids are the
same numbers. The reply is a **sweep of every pair of the plate's holes**, each with a verdict:

| field | meaning |
|---|---|
| `pairs_considered` / `pairs_accepted` | how many pairs were looked at, how many work |
| `pairs[]` | per pair: `pins`, `span`, `angle_deg`, `dowels`, `accepted`, `placements` — how many legal blank centres hold the pair — `blank_xy` — the one placement the plan reports, `wall_mm`/`wall_xy` — the thickest pin wall that placement leaves and the same centre under the wall's name — and `why` — the verdict in words, with its arithmetic; best-first, `limit` long (default 200, `0` = all) |
| `refusals[]` | the same refusals grouped by the sentence that caused them, so two thousand pairs read as a handful of lines: `why` and `pairs` (how many it covered) |
| `defined` | a registration the operator can drill himself, offered **only** when no pair of the plate's holes holds the blank: `pins`, `span`, `wall_mm`, `accepted`, `problems`/`warnings`, and `registration` (see below). `null` when the plate has a pair |
| `setups[]` | setup A and side B: `blank_xy`, `corners`, `pins`, `deepest_z`, `problems`, and the `transform` |
| `advice[]` | the way out when nothing works |

**One placement per answer.** The centre a pair is reported at is that pair's legal placement with the
thickest pin wall — the place an operator would actually clamp the blank — and every number the reply
gives about where the blank goes is read there: `pairs[].blank_xy` and `pairs[].wall_xy` are the same
two numbers, `setups[].blank_xy` is that centre, `pins[].in_blank` is computed from it, `wall_mm` is the
wall at it, the pair's `registration` is priced there, and the advice's *place its centre at … so its
bottom-left corner is at …* names the corner the setup card draws. A pair's `placements` count is still
taken by the sweep that starts at the lowest-Y, lowest-X legal centre, but that centre is a reference
for comparing one pair with another — never a placement anybody is told to clamp.

The deciding constraint is not travel or spindle: the blank must lie wholly on the plate **before and
after** the flip, so a pin line `d` mm from the nearer plate edge supports a blank of side `s` only if

```text
s ≤ 2·d
```

For the E13g job — a 160 × 160 blank, a ⌀146 part — **no pair of the six dowel holes works**, and
each refusal says so with its numbers:

```text
cam.flip.plan {"blank": [160, 160], "part_radius": 73, "dowels_only": true}
→ {"pairs_considered": 15, "pairs_accepted": 0,
   "pairs": [{"pins": ["C2", "Q3"], "accepted": false,
              "why": "the line through C2/Q3 runs parallel to the plate's front edge, 52.50 mm from
                      it: a 160.00 mm blank needs s ≤ 2·d = 105.00 mm there, and its flipped self
                      would hang 27.50 mm off the front of the plate — no pair of the six dowel holes
                      can hold a 160 mm blank"}, …],
   "advice": ["no pair of the plate's six dowel holes can hold this 160.0 × 160.0 mm blank on both
              sides — so drill nothing and pin nothing: cut side A, turn the blank over and re-zero
              X0 Y0 on the corner as the flip leaves it and Z0 on the new top face, then run side B's
              program — `cam.setup.sheet` prints that page once the job exists",
              "none of the plate's dowel holes works for a 160.0 mm blank: they sit at Y = 7.5, 52.5,
              96 and 141 mm, and a blank big enough to hold two of them hangs past the plate's front
              edge when it is turned over. The other way out is a spoilboard screwed to the bed with
              pin holes drilled where the work needs them"]}
```

Because the six dowels sit at Y = 7.5 … 141 mm, any 160 mm blank holding two of them is pushed forward
and its mirror hangs off the front. The plate's other tapped holes do work — **174 of its 1 830 pairs**
accept a 160 × 160 blank — and one of them is the pair worked out by hand for the E13g job: **P1 (30,
7.5) and F5 (170, 165)**, 210.7 mm apart, holding the blank with its centre at **(103, 86)**. The
sweep's own favourite is a different pair (B5/F5, which can place the blank in 8 350 legal positions
against P1/F5's 91), which is why the reply reports every pair rather than one.

```text
cam.flip.plan {"blank": [160, 160], "part_radius": 73, "pins": ["P1", "F5"]}
→ {"pairs_considered": 1, "pairs_accepted": 1,
   "setups": [{"setup": "a", "blank_xy": [103.0, 86.0], "flip": false,
               "corners": [[23.0, 6.0], [183.0, 6.0], [183.0, 166.0], [23.0, 166.0]],
               "pins": [{"id": "P1", "at": [30.0, 7.5], "in_blank": [7.0, 1.5]},
                        {"id": "F5", "at": [170.0, 165.0], "in_blank": [147.0, 159.0]}],
               "deepest_z": null, "problems": [],
               "warnings": ["`P1` is 1.5 mm from the blank's edge: a ⌀5.5 pin wants 6.8 mm of wall",
                            "`F5` is 1.0 mm from the blank's edge: a ⌀5.5 pin wants 6.8 mm of wall"],
               "transform": {"kind": "reflection"}},
              {"setup": "b", "blank_xy": [99.4, 89.2], "flip": true, …}]}
```

P1 sits 1.5 mm from the blank's front edge and F5 1.0 mm from its back edge, both thinner than the 6.75
mm wall a ⌀5.5 pin wants (half the pin plus 4 mm) — so they are **warnings** on that setup, not a
refusal, because a hole with a thin wall is still a hole an operator can drill. Ask for it to be a
refusal with `"strict": true`, and the answer changes as it must: P1/F5 is refused and the sweep keeps
116 of the 1 830 pairs. Strict judges a pair at the **widest wall its own legal placements allow**, not
at the first centre the sweep lists: a pair whose pins graze the blank's edge at one centre and sit well
inside it at another is a registration, and refusing it would send an operator to the clamp route for
nothing. Both rule sets are reported the same way, so an operator never has to guess which one produced
the number.

**The blank keeps the orientation the request names, and a pair that needs it turned is refused.** The
sweep answers about the block as `blank` gives it. A pair whose span will not fit that way round, but
would fit the same blank turned, is refused — and the refusal says which side would hold it: *with the
blank turned 90°, though, it would: … so clamp the blank the other way round and ask again*. It does not
re-orient the block for that one row. Turning the block is the operator's step at the machine, and it
has to happen once for the whole job: the two setups, the corner datum and `pins[].in_blank` — the holes
side A drills — all describe one clamped block, so a sweep that turned the blank per pair would answer
each row of `pairs[]` about a differently clamped job, and the pins' `in_blank` would belong to a block
the setup card does not show. Asking the other way round is a supported request that answers at once: on
the operator's stock, `blank` [177.8, 222.25] accepts **58 of 1 830** pairs, and the same blank turned —
[222.25, 177.8] — accepts **38 of 1 830**: a different question with its own answer, led by a pair the
other orientation cannot hold. An earlier revision turned the blank per pair instead; it answered more
pairs for the request as written, at the cost of a reply whose rows were not all about the same block,
which is why the refusal is the deliberate behaviour and a test pins it.

A pinned flip about a tilted line lands the blank **reflected**, which is a rotated square, so side
B's `corners` are side A's four corners reflected — not a square re-drawn at the mirrored centre.
`pins[].in_blank` is the *same* two numbers on both setups: they are the blank's own registration
holes, and a hole is at the same place in the blank however the blank is lying. (P1/F5's 1.0 mm wall
is why the pinned route is the repeatability option and not the way a 160 mm blank gets two-sided at
all — the clamp-and-re-zero route below needs no pins at all.)

**Two routes, and the plan says which it took.** With `pins`, side B is the reflection about the line
through them — `p' = a + 2((p − a)·û)û − (p − a)` — and the blank lands on the same two pins. With no
pins it is a rotation about the blank's own mid-line, and the registration is the operator: touch off
the corner and the new top face after the flip. The clamp route needs no hardware and always works,
which is why it is what a plan with no pins returns.

A `pins` id that is not on the plate is refused by name, with the holes that are. A pin that is
outside the blank, too close to its edge to be a hole (`pin_d/2 + 4` mm of wall), inside the part's
cut area plus a tool radius, or too close to its partner to be a stable axis (20 mm) is a `problem` on
that setup — reported, not silently dropped.

**A pin need not be a hole of the plate.** The same field takes two positions in the plate's frame —
`[{"x": 106.8, "y": 46.8}, {"x": 253.3, "y": 193.3}]`, or `[[106.8, 46.8], …]` — the holes an
operator drills into a carrier, a sub-plate or a spoilboard screwed to the bed. Once the two points
are known the arithmetic is identical: the blank folds about the line through them, lands reflected,
and both programs are cut in the plate's frame. `["P1", "F5"]` and the same two coordinates produce
the same reflection matrix, the same side-B centre and the same number of legal placements — the
tests pin exactly that. The result's `defined` field is the registration the plan *offers* when no
pair of the plate's holes holds the blank (two positions in the blank's corner waste, on a diagonal),
and its `registration` prices it: the span, the radial play in each hole, the angle the blank can
swing (`2c/s`), and the worst distance a point on the part can land from where side A cut it —
`c + reach·2c/s`. A part that fills its blank is the case this exists for: `{"blank": [160, 160],
"part_radius": 76, "dowels_only": true}` is **0 of 15** dowel pairs, and the plan answers with two
corner points, a 207 mm line and 0.087 mm across the part. Refusals name the point that is wrong:
the same position twice, a position off the plate, a position outside the blank ("`(300.0, 200.0)`
is at … mm in the blank's own frame, which is outside the …blank"), and a position inside the cut
area ("stands 32.0 mm from the blank's centre, and the part's cut area reaches 70.0 mm out").

#### Making the job two-sided

`cam.job.create` takes `placements` — one per setup, each `{blank_xy?, pins?, flip?, flip_axis?}` —
and `cam.job` echoes them back with the plan:

```text
cam.job.create {"face": {"body": "E13g", "index": 0},
                "placements": [{}, {"flip": true}]}
→ {"job": {"setups": [{"setup": "a", "flip": false, "blank_xy": [180.0, 120.0], …},
                      {"setup": "b", "flip": true,  "blank_xy": [180.0, 120.0], …}], …}}
```

Absent (or empty) `placements` is one setup, and nothing about a one-setup job changes: same program,
same estimates, same sheet. `pins` on a placement is the same two spellings `cam.flip.plan` takes —
plate holes by id (`["Q3", "C9"]`) or positions the operator drills (`[{"x": 106.8, "y": 46.8},
{"x": 253.3, "y": 193.3}]`) — and a pair that does not resolve is refused where it is given: an id
that is not a hole of this plate, a position that is not two finite millimetres, or the same
position named twice (two coincident points describe no line, so there is nothing to fold about).
`flip_axis` is `"x"` (turn the blank front-to-back, about an axis along X,
the default) or `"y"` (left-to-right); it is the axis **in the plate's frame**, not the blank's.

A placement that names no `blank_xy` is the blank where the job clamped it: the stock's `blank_xy`
(the older field, and what the viewport draws), else the first placement's centre, else the plate's.
One blank has one place on the plate; a placement only needs its own centre when the flip moves it,
which a pinned flip does and a clamped one does not.

Operations carry their setup: `cam.toolpath.add {"op": "pocket", "depth": 3.5, "setup": 1}` puts the
operation on side B, and the reply tags every operation with `setup: "a"` or `"b"`. Side B's
operations are planned against the **flipped** body — the face that pointed down in side A is the top
of the work — so a downward face is refused in setup A (`… does not face up …`) and cut in setup B.

#### Posting the second side

Each setup is its own program, its own fixture, and its own Z datum:

```text
cam.gcode.export {"path": "e13g-a.nc"}                 → side A
cam.gcode.export {"path": "e13g-b.nc", "setup": "b"}   → side B
```

`setup` takes `"a"` / `"side_a"` / `"0"` and `"b"` / `"side_b"` / `"1"`. Asking a one-setup job for
side B is refused with the way to make one, never silently posted as side A. Each side is posted
through **its own zero**, and each file states that zero in its header and in the anchor offsets
beside it: by default both sides zero on the same physical corner of the block — the front-left one
of side A becomes the back-left one once the blank is turned front-to-back, because the corner
moved with the block — so a two-sided job that registers both sides on one corner needs no hand
edit. A side that cannot be registered that way carries its own choice instead
(`cam.job.origin {setup: "b", corner: "front_left"}`, stored as `placements[1].zero_corner`), and the
posted program realises it: the coordinates, the header's zero sentence and the anchor offsets all
move together. `cam.job` estimates each setup separately and sums them, because each side is a
separate run at the machine.

#### The sheet's side-B page

`cam.setup.sheet` prints a second page for a two-sided job — the registration mechanism, in words:

```text
SIDE B — TURN THE BLANK OVER
  Turn the blank over front-to-back, about an axis along X: lift it off the plate, turn it over,
  and set it back down in the same place.
  Then re-zero X0 Y0 on the blank's **back-left** corner as it now lies — the corner side A was
  zeroed on, now the one at the back — and Z on the new top face. The page states the corner, the
  sign convention every coordinate follows, and the span of numbers the program carries, generated
  from the same zero the file was written through.
  Blank  160.0 × 160.0 mm, centre X 180.00  Y 120.00 mm on the plate
  …
```

The same page is in the HTML sheet, with `break-before: page`, so the operator tears it off and takes
it to the machine with the second program.

### The 4th axis: indexed setups on a rotary blank

The Carvera's 4th axis is **A**, turning about **X**. Its nominal centre is a machine-profile
number, not a job's guess: `rotary.centre_x` is 46.0000 mm on a C1 with the standard module,
11.0000 mm with the harmonic drive, 13.5000 mm on an Air, 14.0000 mm on a Z1 with `rotary_0`
(`crates/engine/machines/*.json`). A profile with no `rotary` block is a 3-axis machine and refuses
a rotary job by name.

This is **3+1 indexing**, which is what Makera's own post does: the part is cut at one angle, the
axis turns, and the next setup is another planar program. It is not simultaneous 4-axis wrapping.

```text
cam.job.create {"rotary": {"diameter": 40, "length": 60},
                "placements": [{"a_deg": 0}, {"a_deg": 90}, {"a_deg": 180}, {"a_deg": 270}]}
→ {"job": {"stock": {"shape": "cylinder", "size": [60, 40, 40]},
          "rotary": {"axis": "A", "about": "x", "centre_x": 46.0, "safe_y": -100.0,
                     "max_diameter": 92.0, "max_length": 240.0,
                     "enable": "enable_4th", "check": "check_4th"},
          "origin": {"kind": "rotary", "zero": [-30, 0, -20]},
          "setups": [{"id": "a", "a_deg": 0, "instructions": [...]}, …]}}
```

* **The blank is the rotary's own shape.** `diameter` and `length`; `shape: "square"` (with
  `side`, or `diameter`) for a square bar held in the vise/chuck instead of a cylinder; and
  `shape: "rect"` with `width` and `height` for a rectangular bar — a 50 × 20 bar is
  `{shape: "rect", width: 50, height: 20, length: 60}` and its `size` is `[60, 50, 20]`. A bar
  stands differently at each index (20 wide and 50 tall a quarter turn from 50 wide and 20 tall),
  so the planner, the fit check and the stock model read it as a **section** rather than as a box:
  a face pass takes the material that is really above the face at that index, and the raster covers
  the bar's own width there. `centre_y` / `centre_z` put the section off the axis, mm — the bar a
  4-jaw chuck holds a little high — and every check follows the measured centre. A cylinder that
  swings past the profile's `max_diameter`, a square whose diagonal does, or a bar whose corners
  do, is refused at creation with the machine's own number and the sweep that broke it in the
  message. A section that is not a circle, a square or a rectangle is refused by name: declare the
  enclosing rectangle instead.
* **The zero is the axis.** X0 at the chuck end, Y0/Z0 on the centreline (`origin.kind:
  "rotary"`, `default: false`). A blank corner would change meaning every time A turns.
* **Every index is a setup with its own operations.** `cam.toolpath.add {"op": "face", "setup": 2}`
  plans that operation against the part **turned to that index** — the existing planner runs on the
  rotated body, so faces, regions, tabs and keep-outs work unchanged. The setups may use any angle
  the operator types, not just right angles.
* **The sheet switches the module on.** The first page says to run `check_4th` then `enable_4th` at
  the console. The post never writes either: a program does not switch hardware on behind the
  operator's back.
* **The program turns A between setups** with the reference post's safe moves — retract Z, lift to
  the machine park, traverse clear of the chuck (`G53 G0 Z-3.000` then `G53 G0 Y-100.000`), then
  turn:

```text
( 4th axis :: A about X, 4 index(es) [A0 A90 A180 A270], safe Y -100.000; the A words below turn the part -- the controller draws this file as 4-AXIS; the program does not switch the module on -- run check_4th, then enable_4th, at the console before this file )
G0 Z25.000
( 4th axis :: index A to A90 )
G53 G0 Z-3.000
G53 G0 Y-100.000
G0 A90.000
```

  The park is two blocks, not one, because `G53 G0 Y… Z…` is a *coordinated* rapid: it would
  descend toward the park height while traversing, and how far it has descended when it passes the
  part depends on the work-zero Z offset, which no document states. Lifting first at the XY the
  retract left and traversing at that height is the order the firmware's own clearance move uses
  (`ATCHandler.cpp:130-131`, then `:134-135`) and leaves nothing to assume. Both numbers are the
  profile's: `park_z` (`rotary.park_z`, −3 on a C1 — the firmware's `coordinate.z_clearance`, a
  setting the operator can change) and `safe_y`.

  **The volumes do not turn with the blank.** A keep-out or a fixture is bolted to the table, and
  the program's coordinates are the table's: the index turns the part, so a jaw declared in the
  machine's own frame is checked against every index as declared — never counter-rotated into the
  blank's A0 frame, which would check it 90° from where the machine has it at A90.

  The header names the two macros because the file goes to the machine without the sheet that
  would otherwise say them: it is a comment, so nothing runs it, and a document whose rotary block
  names no macros (every document written before the fields existed) writes the older line and
  posts the same bytes.

  **The A-word rule:** any `A` or `B` axis word anywhere makes the Carvera classify the whole file
  4-AXIS and draw its preview turned. That line in the header says so, so the operator is not left
  guessing. A job with no rotary block writes no `A`, no `G53` and no such header, byte for byte
  (`tests/rotary.rs`).
* **`cam.verify` reads each index.** The part is turned to the setup's angle and checked against
  that face, not checked as if every move happened at A0. A blank that cannot contain the part
  (`verdict: "STOCK"`) and a part that would sweep through the tailstock on the way round are both
  failures that stop the post.
* **The simulation steps through the indices.** `cam.sim.reset` / `cam.sim.run` take the clock
  through the program in order and the reply's `a_deg` is the index the playhead is inside: `0`,
  `90`, `180`, `270`. The height field is a picture of the face that is up, so it is rebuilt from
  the blank at each turn — at each index you see that face as the cutter leaves it. The Manufacture
  viewport's 3D stock still draws the blank as a box and does not yet turn it with the index; that
  is a separate card.

### Clearance above a clamp

`safe_z` is the height the cutter flies at between cuts, above the top of the stock; `retract_z` is
where it retreats at the end of an operation (default: the larger of 10 and `safe_z`). The post
takes the larger of `safe_z` and its own proven park height (25 mm for both Carvera profiles, the
`Z_CHANGE` Makera's post has always used), because a program that parks lower than the machine has
been proven to park is not a program this engine will write:

```text
cam.job.create {"safe_z": 30}
→ {"job": {"clearance": {"safe_z": 30.0, "retract_z": 30.0, "park_z": 30.0}, …}}

cam.job.create {}
→ {"job": {"clearance": {"safe_z": 5.0, "retract_z": 10.0, "park_z": 25.0}, …}}
```

Unasked, nothing moves: the pinned program's `G0 Z25.000` is still the height it flies at.

### An operation's own numbers

An operation may set `feed`, `plunge`, `rpm`, `stepdown`, `stepover` and `stock_to_leave` for
itself; anything it leaves out is the job's. The reply's `operations[i].cut` reports the numbers it
actually runs at, resolved, so a caller can see what it got without repeating the arithmetic:

```text
cam.toolpath.add {"op": "adaptive", "depth": 2, "feed": 300, "rpm": 6000, "stepdown": 0.5,
                  "stepover": 1, "stock_to_leave": 0.2}
→ {"job": {"operations": [{…, "id": "adapt-1",
                           "cut": {"feed": 300.0, "plunge": 800.0, "rpm": 6000.0,
                                   "stepdown": 0.5, "stepover": 1.0, "stock_to_leave": 0.2}, …}]}}
```

`rpm` is the one number the post has to say out loud: a per-operation speed that differs from the
tool's is written as its own `M3 … S…` (and an `M5`/`M3` pair when the machine is already turning),
so an operation that changes nothing posts byte-for-byte what it always did.

A number the caller types is judged, at both ends of its range, where it is typed — an operation
number in `cam.toolpath.add`, a rack or job number in `cam.job.create`. A `stepover` wider than the
cutter that would make it (1000 mm on a Ø3.175 mm cutter) or under 0.001 mm, and a `stepdown`
deeper than the stock or under 0.001 mm, are refused by name with the value that would be right:
the planner would otherwise cut a 1000 mm stepover at 95 % of the cutter while the job went on
saying 1000 — the caller asked for one cut and got another. `depth` is held the same way: it is
the floor of the cut, so it must be at least 0.001 mm, not merely positive (a 5e-324 mm floor is
finite and positive and plans thousands of moves at z −0.000000). A number the build *fills in* —
the default stepover of a cutter with no material preset — keeps the planner's own clamp, so a
small cutter that names no numbers still cuts as it always has.

### How a hole is entered: the spiral, the ramp, and the plunge that says why

A cutter does not arrive at the bottom of a hole. Whatever it does on the way down is a cut, and a
straight one is the worst of them: the middle of a plunging end mill has no surface speed, so the
chips it makes have nowhere to go and the flutes rub the floor it is standing on. The planner tries
to avoid that, in this order, and **prints what it did on the operation's row**:

* **A helix**, where the hole leaves the cutter's edge room to move. It winds down a circle inside
  the hole — as wide a circle as the wall allows, but never narrower than `MIN_HELIX_RADIUS_MM`,
  because a spiral tighter than the cutter's own relief rubs the shank against the wall it is
  descending past. The pitch (mm per turn) is at most the operation's stepdown, so each turn takes
  what a side cut would take. A Ø2 mm bit in a Ø2.5 mm hole **helixes**: a quarter of a millimetre
  of wall each side is a Ø0.25 mm circle for the cutter's centre, which is inside the range.
* **A ramp**, where the area is a slot or a pocket rather than a hole: a straight descent along a
  run at `ramp_angle` (≤45°). A hole has no run in it, so a hole is never ramped; a narrow slot,
  which has run but no room for a circle, is.
* **A plunge**, and only then. The row's `notes` say `plunged …` and carry the reason and the number
  that forced it: the entry the material's policy forbids (`aluminium is never plunged into`), the
  wall-to-edge clearance that leaves no circle, the stepdown that no 45° ramp fits under, or the
  **tool's own limit** — a row that does not state its flute length and flute count has not told the
  planner the cutter can survive a ramped entry, so it is not assumed to. (An entry that was asked
  for and could not be made is a *refusal*: `entry: "ramp"` in a hole with no run fails the
  operation by name, rather than quietly plunging.)

`entry` is where the operator says so: `cam.toolpath.add {entry}` for one operation,
`cam.job.create {entry}` or `cam.job.set {entry}` for the whole job, and an operation's own word
wins over the job's. `auto` — an empty field — is the planner's policy above, never a silent
plunge.

Every entry is recorded as a number as well as a sentence (`cam.job` reports each operation's
`entries`: mode, where, how deep, the helix's radius and pitch, the angle, the turns), which is what
lets a check ask "did this hole spiral or was it stabbed" without reading English. `cam.verify`'s
`plunge_under` judges the plunge as its own number, and the setup sheet prints the row's sentence, so
the answer to *why did this hole plunge* is on the sheet that goes to the machine.

### Hand-authored paths: a trace, its entry, its leads and manual blocks

Every operation but one cuts an **area**. A `trace` cuts a **line**: `path` is a list of pieces in
the job's stock frame, and the cutter follows them, one after another, in the order they were given:

```text
cam.toolpath.add {"op": "trace", "depth": 1.5, "side": "on",
                  "path": [{"kind": "line", "from": [-20, 0], "to": [20, 0]}]}
cam.toolpath.add {"op": "trace", "depth": 1.5, "side": "left",
                  "path": [{"kind": "arc", "centre": [0, 0], "radius": 15,
                            "start_deg": 0, "sweep_deg": 90}]}
```

A piece is a `line` (`from`, `to`) or an `arc` (`centre`, `radius`, `start_deg`, `sweep_deg`,
degrees counter-clockwise positive). Pieces must meet end to start — a gap would be a rapid through
the part, so it is refused by name — and a path whose last end is its first start is closed.
`side` is where the cutter's centre runs relative to the line: `on` (the default), `left` or
`right` of the direction of travel, offset by the cutter's radius. A trace takes no `region`: its
`path` *is* its region, and the reply's `path` view reports its length and whether it closes.

`entry` is how the cutter gets down: `auto` (the material's own policy — aluminium is ramped,
foam and MDF may be plunged), `helix`, `ramp` or `plunge`. A contour and a trace take `ramp` and
`plunge`; a helix is refused there by name, because neither has an area to spiral down in.
`ramp_angle` sets the angle a ramp descends at (default 2°). `lead_in` and `lead_out` put an arc or
a straight run at the start and end of the cut, at depth, so the wall is entered along a curve
instead of being plunged into:

```text
cam.toolpath.add {"op": "trace", "depth": 1.5, "entry": "ramp", "ramp_angle": 3,
                  "lead_in": {"kind": "arc", "size": 2.0},
                  "path": [{"kind": "line", "from": [-20, 0], "to": [20, 0]}]}
```

`overlap` keeps cutting past the seam of a **closed** path so the witness mark of the entry is
blended out of the wall. It is refused on an open path, and refused together with `lead_out`:
the lead has already taken the cutter off the line rather than round the seam.

`blocks` is the escape hatch: literal lines written into the program at `start` (after the spindle
is running, before the first move) or `end` (after the last move, before the coolant goes off). It
is not a hole in the check — a line that would move the machine (a `G0`/`G1`/`G2`/`G3`, a canned
cycle, a tool change, a `G43`/`G41`/`G42`) is refused where it is typed, naming the block and the
line the caller can count to (`blocks[0].lines[1]`), and nothing joins the job. What is allowed is
what does not move it: a comment, a dwell (`G4`), a documented `M` code, an air blast at the start
of a block.

Every one of these is settable on an operation that already exists: `cam.toolpath.set` takes
`path`, `entry`, `lead_in`/`clear_lead_in`, `lead_out`/`clear_lead_out`, `overlap`, `ramp_angle`
and `blocks`/`clear_blocks`, and replans through the same planner and the same check as the
hand-built one. A path written by hand is posted and verified exactly like one the planner
proposed.

### Rest machining: the pass that finishes what the previous tool left

Every other operation is planned against the **blank**. A `rest` is planned against **what is
still standing**: the material the cutter before it could not reach, taken from the in-process
stock, so the pass is derived from the leftover rather than from the drawing.

```json
cam.toolpath.add {"op": "rest", "tool": 1, "ignore_below": 0.2}
cam.toolpath.add {"op": "rest", "tool": 1, "rest_source": "stock", "reference_tool": 3, "ignore_below": 0.5}
```

* `rest_source` — `previous` (default): the **row before this one**, and the region it was asked to
  clear. `stock`: every row ahead of this one on the same setup, and the union of the areas they
  were asked to clear. Either way the row reports which of the two it used.
* `reference_tool` — the cutter whose work this pass finishes, by ATC slot. Absent, it is the tool
  the previous row ran. It is what makes "what could the big cutter not reach" answerable: the
  reference's **reach** is `inflate(erode(area, R), R)` with `R` its radius — every point some
  position of it could have swept — and material outside that reach is the rest.
* `ignore_below` — **what stops the pass chasing feathers**, mm (default 0.2, a depth and a width).
  Leftover thinner than it is dropped and counted, because a pass that follows every sliver makes
  thousands of moves over material thinner than the cutter can cut cleanly.

The row says what it decided, in one sentence, and so does the note on the operation:

> rest after T3 (6.00 mm), read from the previous operation: 8.00 mm² of material stands above
> z = -5.00 mm inside its region, of which 0.00 mm² was inside the cutter's own reach there (so that
> is its stepover or its depth, not rest, and this pass leaves it); the pass cuts 7.50 mm² to
> z = -5.00 mm in 4 places; it is cut as 4 pencil strokes along each corner's own wall offset —
> 9.9 mm of cutting, 4 descents onto floor the T3 (6.00 mm) already opened (40.0 mm of entry, none of
> it cutting), and no ring inside a corner; of that, 5.44 mm² lies where a Ø3.175 mm cutter can stand
> and 2.06 mm² is in corners narrower than it — a round tool cannot square those, so they will still
> read as missed material after this pass (a smaller cutter or a relieved corner is the fix, not a
> second pass with this one)

**Each leftover is finished at its own scale, in the shape its own width allows.** A piece wider than
the cutter holds a ring: it is planned over a site grown until `site ⊖ r` is non-empty and cleared the
way any pocket is. A piece *narrower* than the cutter holds no disc at all, so the only thing the ring
planner can put inside it is a loop a fraction of a millimetre around the corner, entered by
descending into the column itself — five levels of it on a 1.24 mm lens, twenty descents, the lens
taken on the way down. That piece is a **pencil stroke** instead: the stretch of the pocket's own wall
offset — `erode(source, r)`, the locus whose disc stays inside the pocket — that stands within `r` of
the leftover. Walking it lays the cutter's flank along the corner, which is how the corner is finished
by hand. One stroke per corner, one level (the leftover's own height), one descent onto floor the
reference opened, and no ring inside a corner.

The row reports which shape it chose — `plan` is `rings`, `pencil` or `pencil-and-rings`, `strokes`
and `stroke_mm` the strokes it feeds along — and its engagement block counts the descents:
`descents` is how many times the program goes down below the stock's top, `descent_mm` how far they
travel between them, and `descent_mm3` the material each takes on the way down. "4 descents, 40.0 mm
of entry, 0.000 mm³ between them" is the stroke plan; "20 descents, 7.5 mm³ between them" was the ring
plan it replaced. Both are facts the operator reads before pressing start, not after.

**What the operation's `cutting` total counts.** The line above the note says how long the program is
— `segments` and `cutting` — and `cutting` is *every feed move the operation makes, descents
included*: this pass reads `cutting 49.9 mm` for 9.9 mm along the walls because its four descents
carry it ten millimetres each from the clearance plane to the floor. `feed_mm + descent_mm` is that
total to the millimetre, and the note gives both numbers so the two lines cannot be read as
disagreeing: 9.9 mm along the corner, 40.0 mm of entry, and the material that entry takes is
`descent_mm3` — nothing, on floor the reference opened.

The engagement is measured **by the cutter's disc**, not by the point under its centre: a rest pass
legitimately stands its centre over floor the reference already opened with its flank in the
leftover, and reporting that as air would be a lie about a pass that is cutting. A feed sample is
air only when the whole disc is clear of every point of material. On the corner case the stroke plan
feeds 9.9 mm, 7.9 mm of it with the flank in the leftover and 2.0 mm clear — the quarter millimetre
at each end of each stroke where the flank has left the corner — against the ring plan's 5.5 mm fed
with the lens taken by the descents.

A rest pass **descends on ground an earlier cut opened** — beside the corner, at its own depth, and
for a stroke at the end of its own wall offset that is clearest of material — because its own region
is the leftover, and a plunge into a corner is a plunge into material. It is refused by name when
there is no such ground and no helix or ramp fits. And when there is nothing left to cut it says so
instead of posting an empty program:

> there is nothing left to cut: the T3 (6.00 mm) left no material standing above z = -5.00 mm
> anywhere in the region this pass was pointed at (113.09 mm² searched), so a rest operation there
> would be an empty program

What it cannot fix: an internal corner sharper than a right angle still holds a feather the pass's
own cutter cannot square. The row names that area and says a smaller cutter or a relieved corner is
the answer, and `cam.verify` counts it as `missed_material` — a warning for the corner fillet, not
a claim that the pass failed.

### A contour takes one depth for the whole loop

A `contour` profiles its boundary at **one depth, for every move of the loop**, so a loop that
crosses a step in the part's own surface is refused by name rather than cut through the step. The
pinned E13g face 26 is the case: its outline runs outside the part for most of its length and across
the floor of a 6.00 mm slot cut into that outline (a slot 3.65 mm deep, floor at z = -4.15 mm) for
the rest, and one depth of 9.5 mm — right for the outside, where no material is under the pass — was
5.35 mm through that floor for ~75 mm of cut:

```text
cam.toolpath.add {"op": "contour", "depth": 9.5, "side": "outside"}
→ invalid parameters for `cam.toolpath.add`: `contour-3` would cut 5.35 mm into the part: at
  (-3.28, 35.85) mm its loop runs at z = -9.50 mm, and the part's own surface there is z = -4.15 mm,
  so the cutter is 5.35 mm below it. A contour takes one depth for the whole loop, and this loop
  crosses a step in the part's surface, so one depth cannot be right on both sides of it: the depth
  this floor allows is 4.15 mm (z = -4.15 mm, 3.65 mm below the face at z = -0.50 mm), and this
  operation asks for 9.50 mm. Give it 4.15 mm, or cut the profile in two — a contour cuts the
  boundary it is given, so a `region.polygon` that closes off the step lets the part's outside and
  the floor's own walls each be cut at its own depth
```

and nothing joins the job — a refused operation is not a changed one. The judgement is
`cam.verify`'s own gouge rule applied to one move at a time, on the check's own field at the check's
own cell, so the two commands cannot disagree about where a move goes below the part; the depth in
the sentence is the surface that boundary allows, not a margin around the number that was asked for
(5.15 mm on the same loop is refused as `1.00 mm into the part`, naming the same `4.15 mm`).

The rule is narrow on purpose: **only a loop that spans two surfaces is refused.** A pass that is in
the part over its whole length — an inside profile on a top face, a groove — has one surface under
it, so one depth is right (or wrong) for all of it at once; it plans exactly as it always has and
`cam.verify` supplies the verdict, which is the division of labour the pinning tests state. What no
single number can do is be right in air and right in the part at the same time, and that is what is
refused.

### Coolant: the compressor, one operation at a time

A Carvera has no flood coolant — `M8` has no pump behind it — but it does have four documented
auxiliary outputs, and `M2` (which every program ends on) is the firmware path that also turns the
air off (`GcodeDispatch.cpp:254-266`). Each operation may ask for one of them:

| `coolant` | on | off | what it is |
|---|---|---|---|
| `air` | `M7` | `M9` | compressed air through the machine's pushlock inlet |
| `vacuum` | `M801 S100` | `M802` | the table vacuum at 100 % |
| `auto_vacuum` | `M331` | `M332` | vacuum that follows the spindle |
| `external` | `M851 S100` | `M852` | the external port's PWM at 100 % |
| `off` (the default) | — | — | nothing at all |

The pair brackets the operation that asked for it: the `on` code is written after that operation's
spindle is running and before its first move, and the `off` code at the end of the same operation —
so the next operation starts with whatever it asked for and never inherits an air blast. `off`, and
an operation that says nothing, write no code at all, which is why a job that never sets the field
posts byte for byte the program it posted before. The setup sheet prints the choice against every
operation in the operator's words and with the codes, and its top block says which operations need
the compressor running. The panel's form starts an aluminium or plastic blank on `air` — a chip the
operator can see and change — while the engine and the post still default to `off`, so nothing turns
itself on behind a caller's back.

```text
cam.toolpath.set {"id": "rough", "coolant": "air"}
→ {"job": {"operations": [{…, "coolant": "air",
                           "coolant_codes": "compressed air · M7 … M9", …}]}}

cam.toolpath.set {"id": "rough", "coolant": "flood"}
→ error: `flood` is not a coolant this machine has: use `air` (`M7` … `M9`), `vacuum` …
```

### The run order

The order of `operations` is the order the program runs them, and `cam.toolpath.move` is what
changes it. It is part of the saved setup, so it survives a re-render, an undo that is redone, and a
save:

```text
cam.toolpath.move {"index": 1, "to": 0}
→ {"job": {"operations": [{"id": "adapt-1", …}, {"id": "pocket-1", …}], …}}
```

## Manufacture: run the simulation, then look at it

A CAM job is planned by commands: `cam.job.create` on a horizontal face, `cam.toolpath.add` for
the operations, `cam.path` for the timed motion. The simulator was the one part of the workspace
with no command behind it: a job could be planned and posted, but not run. Three commands close
that gap, and they drive the same height field the Manufacture viewport draws.

| Command | Arguments | What it does |
|---|---|---|
| `cam.sim.reset` | `cell_mm?` (default 0.15), `stock?` (`[x, y, z]` mm, default the job's own) | Builds the field over the stock at that cell size, with the clock at 0. Replies `nx`, `ny`, `cell`, `stock`, `seconds`, `moves`, `removed_pct` (0), `min_z` (0) and the field's `checksum`. |
| `cam.sim.run` | `to?`: seconds, or `{fraction: 0..1}` of the motion (default: the end) | Sweeps the cutter along every move up to that time. Replies `time`, `seconds`, `removed_pct`, `min_z`, `played`, `cut_moves` and the `checksum` of the field at that moment. A time past the end is clamped to it (`clamped: true`). |
| `cam.sim.field` | `stride?`, `z_min?`, `z_max?` | The field at the clock: `checksum`, `cut`, `cut_cells`, `deepest`, one digest and the deepest cut per row, and with `stride` the sampled cell centres and depths. |
| `cam.sim.check` | `cell_mm?` (default 0.15), `setup?` (default 0), `limit?` (default 24, at most 200) | **Is the played-out stock the part?** Sweeps the setup's whole program from the blank to its end and judges the finished field against the design with the same uncut check `cam.verify` refuses a post with. Replies a `verdict` — `complete` (the stock is the part: no place left standing, and the job's plan named nothing it could not cut), `incomplete` (with `places`: one per connected place the program never reached, each with its `bounds` in the stock frame for a viewport to draw, `at`, `into_mm`, `cells`, `area_mm2`, `severity`, the nearest `op`/`line`, and `why`/`fix` — and `skipped`, the plan's own list from the saved job) or `unknown` (with `unknown` saying why: a rotary job, a part that cannot be judged) — plus `places_found`, `cells`, `cell_mm`, `seconds`, `checksum`, `limits`. **This is not `removed_pct`**: a program that took 40 % of the blank off and stopped is 40 %, not the part. |

A pocket on a 100 × 60 × 10 box, from a fresh headless session:

```text
cam.job.create {}
→ face 5 of Body1, stock [105.175, 65.175, 10.5], tool 3.175 mm, depth_available 0.5

cam.toolpath.add {"op": "pocket", "depth": 3}
→ 304 segments, 9040.0 mm of cutting, min_z -3.0, estimate 11m 36s

cam.sim.reset {"cell_mm": 0.15}
→ {"nx":701,"ny":435,"cell":[0.15004,0.14983],"time":0.0,"seconds":695.448,
   "removed_pct":0.0,"min_z":0.0,"moves":304,"played":0,"cut_moves":0,
   "checksum":"c8561d2c66736f66","clamped":false}

cam.sim.run {}
→ {"time":695.4482492701925,"seconds":695.4482492701925,
   "removed_pct":25.049928673323823,"min_z":-3.0,"moves":304,"played":304,
   "cut_moves":296,"nx":701,"ny":435,"checksum":"ce55012d51d2b88d","clamped":false,
   "stock":[105.175,65.175,10.5]}
```

The frame is the CAM frame of `cam.path`: X and Y centred on the stock, Z = 0 at the top of the
stock, cutting negative. `removed_pct` is the share of the stock's own thickness that has come off
(the mean cut over every cell, over the stock's thickness), `min_z` the deepest cut, and
`cam.sim.field`'s `cut` the X and Y the cut cells span, with how many there are, so where a pocket
landed can be checked without listing every cell.

The `checksum` fingerprints the whole field: every cell's depth to 0.1 µm, and the grid it sits on.
The same job, cell size and time give the same checksum — the quantised depth keeps two machines'
last-bit arithmetic from changing it — and one move more, another cell size or another time gives
a different one. It is how a cut is proved: take the checksum before, run, take it after, and
compare `removed_pct` and `min_z` with what the toolpath promised.

Every reply is bounded, and says when it was: at most 4096 samples and 512 rows. A `stride` that
would need more samples is widened to the smallest one that fits, `capped` becomes true and `note`
says which cap was hit; the samples still cover the whole field evenly, not its first few thousand
cells. A field that would need more than 1 500 000 cells (a very fine `cell_mm` over a big stock) is
refused, naming the coarsest cell size that fits — and so is a cell so coarse that the stock is
fewer than four cells across (a 1e12 mm cell over a 160 mm blank is a 2 × 2 field whose
`removed_pct` means nothing), naming a cell that fits. `cam.verify` judges `cell_mm` by the same
rule and builds the field the same way, so the two commands cannot disagree about a cell, and
neither silently replaces one it took with another.

`cam.sim.run` refuses once the job has changed since `cam.sim.reset` — a toolpath added or removed,
another tool — because the field would be of a job that no longer exists: reset, then run again.

Two more pieces make a capture deterministic. `cam.view.set` aims the Manufacture viewport: `yaw`
and `pitch` in **degrees** (the default view is 45 and 30; the viewport stops at 5.16 above the
table), `zoom` on top of the fit (0.2 to 12) and `pan` in points. It is the Manufacture viewport's
own camera, not `view.apply`'s (which is the design viewport, and in radians); the window applies
it, as it applies `view.fit`. The frame itself is the `screenshot` tool (`ui.screenshot`), which
captures the app window and writes the PNG to a path inside the agent's folders. With the
Manufacture workspace showing, `cam.sim.run` puts its viewport at the same clock, so the frame
shows the same moment. The window draws its own field at 0.10 mm cells whatever `cell_mm` was asked
for, so the picture and the reply agree about the shape and the clock, not about the checksum.

There is deliberately no `cam.shot`: the presented frame belongs to the window's control channel,
which `screenshot` already captures and writes to an allowed path. A command in the engine could
only fake it, or duplicate it.

### Reading playback speed: two numbers, and a gap is neither

A playback measurement reports two frame rates, and they answer different questions:

- **Work-limited fps** = `1000 / median(work_ms)` — how fast the app could draw if presenting kept
  up. This is the engineering number: it moves when the solver, the mesher or the encoder changes,
  and it does not move when the display does.
- **Presented fps** = frames over the wall span of the measured run (`perf.frames`' `fps`, and
  `frames / span_s` in `ui.inspect`). This is what the display actually showed: a 60 Hz compositor
  caps it at 60, and a software presenter (a headless X server with no GPU) can hold it far below.

Never report `1 / median(frame_gap_ms)` as fps. egui stops painting an idle window, so a gap
between two frames on a window that is not playing is about a second and "1 s per frame" is not a
frame rate. `perf.frames` computes `fps` from the frame count over the kept frames' wall span for
exactly that reason; `frame_gap_ms` is the wait between one frame's own work ending and the next
starting, useful for pacing, not for speed.

Which present mode the surface took is `app.present.mode` in `ui.inspect` (`fifo`, `mailbox`,
`immediate`, `relaxed`). The app presents with `AutoNoVsync` unless
`SOLIDCRAFT_PRESENT=fifo|mailbox|immediate|relaxed|auto` says otherwise; `AutoNoVsync` is resolved
against the surface's capabilities, so `app.present.mode` names the mode in use — `mailbox` where the
surface offers it, `immediate` where it does not. The reason for the default: a `Fifo` present blocks
until the compositor releases an image, and the app's own work then runs after that wait, so the
interval is `vblank + work` — 16.9 + 4.8 ms on a 60 Hz display, i.e. 46 fps however fast the work
gets. A non-blocking mode lets the next frame's work overlap the vblank. A mode the surface does not
offer is replaced at configure time by that same chain, so a comparison table must quote the mode in
use, not the mode asked for.

### What the viewport draws over the stock: `cam.view`

The Manufacture viewport draws the planned motion (blue cuts) and its own labels — a legend, a chip
naming each operation's cut, the tool, the canvas captions — over the stock. Every one of those can
be turned off, which is what makes a **stock-only frame** possible: the frame every comparison
against a reference is made on.

The machine sits under the stock in that frame: the Carvera's 360 × 240 mm work table (a plate with
a 20 mm grid — its real hole pattern is not published), the work origin with labelled X, Y and Z
arrows, and the firmware travel envelope, 360 × 240 mm by **135 mm** in Z, which is the soft limit
the controller enforces rather than the marketed 140. The blank is drawn at its placement on that
table, centred when the job names none, and a blank that hangs past the table or stands taller than
the envelope is tinted with the warning colour and named in a banner: that frame is wrong before the
first cut. The layer is `table`, and it goes with the stock's: `cam.view {"table": false}` draws the
frame this workspace drew before the machine existed, which is what keeps an old capture comparable.

| Command | Arguments | What it does |
|---|---|---|
| `cam.view` | `toolpaths?`, `stock?`, `table?`, `tool?`, `labels?` (booleans), `ops?` (`{"pocket-1": false}`) | Sets whichever of the flags it names and replies with all of them, plus every operation of the job and whether its toolpath is drawn. With no arguments it reports the state and changes nothing, so a capture can record the frame it was taken in. |

```text
cam.view {"toolpaths": false, "tool": false, "labels": false}
→ {"toolpaths": false, "stock": true, "table": true, "tool": false, "labels": false,
   "ops": {"pocket-1": true, "pocket-2": true, "contour-1": true}, "changed": true}

cam.view {}
→ the same, with "changed": false
```

`labels` also hides the viewport's own Top/Iso buttons and the stock's outline stroke, so nothing is
drawn over the stock but the stock. `ops` takes the operation ids the job reports (`cam.job`), so
one cut can be shown with the others hidden; an id the job does not hold is refused, naming the
ones it has. None of this touches the job, the field or the stock's material: it decides what is
drawn over the stock, never what the stock looks like.

The same flags are checkboxes in the Simulate panel, each with a handle a script can click without
guessing at pixel coordinates: `sim:toolpaths`, `sim:stock`, `sim:table`, `sim:tool`, `sim:labels` and
`sim:op:<id>` (`ui.handles {prefix: "sim:"}`, then `ui.click`). The panel and the command read one
state, so whichever way it is set, `cam.view {}` reports what the frame contains. A click needs the
window to be presenting frames: `ui.click` on a window that presents none (minimised, or covered by
another window) is refused with `{"ok": false, "hidden": true}` rather than silently doing nothing —
`ui.inspect.input.visible` says which state it is in, and `cam.view {...}` sets the same flags
without a frame.

### The cutter the simulation draws: the job's own, at its real lengths

The tool layer used to draw a plausible cutter: flute `radius × 6.5`, shank `radius × 1.18`, a
shank length of `radius × 4`, and a collet wherever those ended. It was the right *shape* and the
wrong *tool* — a 3.175 mm bit was drawn with a 17 mm flute whether it had one or not, so a job whose
5 mm flute could only reach 5 mm deep looked able to reach 20.

The library describes every tool it holds, and a job now carries what it says. Every field is
optional and absent when neither the setup nor the library states it — no default is invented:

| field | meaning | what the drawing does |
|---|---|---|
| `shape` | `flat`, `ball`, `drill`, `engraving`, `chamfer` or `thread_mill` | which tip is ground (see below) |
| `diameter`, `flutes` | cutting diameter and flute count, mm | the fluted body's width, and how many helical lands it shows |
| `flute_length` | usable flute length, mm | how far the flutes run above the tip; the collet is above that |
| `overall_length` | tip to the end of the shank, mm | where the shank ends and the collet nut starts |
| `shank` | the diameter the collet grips, mm | the shank's own width above the flutes |
| `tip_angle` | full included angle, degrees | the point of a drill or V-bit (a drill with none is drawn at the ISO 118° point) |
| `corner_radius` | mm | how far a flat cut's bottom edge is broken |
| `tip_diameter` | mm | the flat a V-bit's point is truncated to |

The tip is always the cut, so the tip sits at the move's own Z and everything is measured up from
it: a `ball`'s deepest point is its hemisphere's pole; a `drill`'s point occupies
`(diameter/2) / tan(angle/2)` above the tip before its cylinder starts; an `engraving` or `chamfer`
bit is a cone, truncated at `tip_diameter`, that takes its whole `flute_length` when it is narrow
enough to (a 90° chamfer reaches full diameter part way up and is a cylinder above that); a
`thread_mill` is a plain cylinder. Above the flutes the neck steps to `shank`, the shank runs to
`overall_length`, and the collet and holder sit on top of that — which is how a 17 mm flute
bottoming out in a 25 mm cut shows with the collet down in the material.

A job that states a diameter and no lengths draws the tip it knows and labels the lengths as `?`:
`T1 · Ø3.175 flat · 1 fl · fl ? · OAL ?`. A tool with no diameter at all (the pack's two lasers are
`diameter: null`) draws nothing and says so in the layer — `T5 · no diameter in the library —
nothing drawn to scale` — rather than standing a default-sized ghost in the spindle.

**The drawn tool follows the operation.** `cam.path` gives every move the ATC `slot` of the tool
making it and that cutter's `radius`, so a rack job's frames change cutter where the program changes
tool, and the label carries the pocket: `T2 · 2 Flute Ball Nose 2*12mm`, `Ø2 ball · 2 fl · fl 12 ·
OAL 38`. The field is swept per move as well, so each pass cuts the disc of the tool that made it.

## Compact replies

`execute` and `batch` default to `verbose: true`, preserving the full command results.
For long modelling sessions, set `verbose: false` at the tool-argument level:

```json
{"name": "execute", "arguments": {"command": "solid.box", "params": {"length": 10, "width": 10, "height": 10}, "verbose": false}}
```

With `verbose: false`, a `created` list of more than 20 ids (a drawing of many curves) is left out and
counted instead: `curve_count`, `constraint_count`, `dimension_count` and `point_count`.
`sketch.inspect` lists every id.

Feature replies omit the full `bodies` list while keeping `feature`, `name`,
`created_bodies`, `changed_bodies` and `removed_bodies`. A cut can therefore report a
changed body even when no body name was added or removed. Sketch replies keep new
IDs under `created` and omit only identical top-level `points`, `curves`,
`constraints` and `dimensions` lists. When a sketch command creates more points than
its new curves have ends (the poles of an offset's splines), `created.points` becomes
`created.point_count`: refer to those curves by their ids. A `sketch.move_points` reply gives
`moved_count` and `reached` (true when every point reached its target) instead of the `moved`
list, and lists only the moves that missed under `not_reached` (`point`, `to`, `at`).
An export's mesh warnings (STL, OBJ and 3MF: faces left short of the smallest angle asked or
off the surface, edges off the curve) are counted. Two or more lines of one kind become one line
that gives how many there were, the bounds or reasons that stopped the mesh, the worst of them and
the bodies they are on, for example
`3 faces short of the 25° asked (stopped by: Corner, Points); the sharpest: smallest angle 3.00°
("Base": face 9); bodies: "Lid" (1), "Base" (2)`. A face past its chord tolerance is never counted with
one within it, and a surface or curve summary gives the chord tolerance of the face or edge it
names. Body names are quoted, and faces that no bound stopped are counted as "nothing stopped
N faces". `warning_count` gives the number of lines that `verbose: true` lists, and is there only
when some lines were counted together. An export with one warning, or with no two warnings of one
kind, keeps its `warnings` list as it is and has no `warning_count`: the length of `warnings` is the
count. A line in a wording the compact reply doesn't know stays as it is.

A `warning` that is null is left out. A null `error` stays, so a client that reads `error` still
finds it. A `display_value` the same as `value` (a new parameter in its own unit) is left out.

`timeline.export_script` with a `path` writes the script and replies with `path` (as given),
`absolute_path` (the file written, in full: a relative `path` resolves against the folder the app
runs in), `bytes` (its size) and `steps`. `absolute_path` is left out when it can't be worked out:
in browser storage, or when the app's folder has a name that isn't valid UTF-8. On Linux and macOS
a `..` stays in it, because removing it from the text alone would name another file when the folder
before it is a symbolic link; Windows removes it, as Windows resolves the path that way itself. The compact reply leaves the script itself out, as it is in the file. An older app
that gives no `bytes` keeps the script in the reply.

All other fields and errors are unchanged;
inspection commands still return their complete results. Compaction uses the
engine's reply directly, without an additional design-inspection request.

## Troubleshooting

- **Check whether you are connected to the live app or headless (`version`).** Call `version {}`:
  it returns `{version, commit, mode}` where `mode` is `"app"` when bridged to the desktop window
  and `"headless"` when running in-process. Remember that `solidcraft-cli mcp` without `--connect`
  or `--headless` automatically bridges only while the headless session has no design work yet—if
  you started creating features before opening SolidCraft (or before turning on **Preferences →
  Assistant → Agents through MCP → Let AI agents connect**), it stays headless. Start SolidCraft
  first with the setting enabled, or configure explicit `--connect 127.0.0.1:PORT`.
- **Stale, busy, or timed-out sessions (`running`, `pending`, `cancel`).** Never blindly resend a
  mutating tool call after a client timeout or a `still running:` error:
  - Call `running {}` to see what the desktop app is currently executing or queuing (it answers
    immediately over a side channel even while a long `batch` is in flight).
  - Call `pending {}` to wait for and retrieve the result of a `still running:` call, or `cancel {}`
    to stop a queued or backgrounded request.
  - If the desktop app closed or restarted mid-call, call `version {}` and `inspect_design` before
    sending another edit. If the app reports it refused a call without running it, you have hit its
    limit of 16 simultaneous control connections—close idle MCP clients or scripts and retry.
- **Units and coordinate conventions.** Engine lengths are in **millimetres** and **Z is up**.
  Bare numbers in modelling commands (such as `solid.move` `angle`) and expressions are in
  **degrees**, whereas `screenshot` and `view.apply` `camera` angles (`yaw`, `pitch`, `roll`,
  `fov`) are in **radians**. A bare number in a feature field stays fixed; pass an expression
  string (such as `"width / 2"`) when a dimension must follow a parameter. If an imported STEP
  model lies on its back, reopen it with `open {"path": "...", "up": "y"}`.
- **Headless vs. desktop GUI differences.**
  - `documents`, `quit_app`, `preferences`, `agent_cursor` and the `assistant_*` tools require a connected desktop app and
    return an error in headless mode.
  - `screenshot` with `source: "window"` and `execute` `view.pick` with `pixels` require a
    connected desktop app (`view.pick` with world `rays` works headless too; headless screenshots
    render offscreen on the GPU or fall back to CPU with `renderer: "cpu"`—run `solidcraft-cli gpu`
    to check available adapters).
  - In bridged desktop mode, a rollback `batch` is confined to one design tab (tab switches,
    `open`, `file.import`, and `new_tab: true` are refused unless `rollback: false`), and relative
    file paths resolve against the app's working directory rather than the MCP server's—always pass
    absolute paths.
  - `--render-gpu` is for headless sessions only and is refused with `--connect`.
- **File path refused (`outside the folders this agent may use`).** The server's working directory
  is not allowed by default, and hidden files or folders (`.git`, `.env`, etc.) inside a design
  folder remain blocked. Verify that every `--allow-path DIR` directory already exists before the
  server starts (missing folders are logged to stderr as `allow-path ... ignored`), and pass
  `--require-allow-path` in scripts to fail fast if none are usable.

## Demo: an enclosure built over MCP

`examples/demo/enclosure_mcp.py` is a small MCP client. It drives a running app (`solidcraft
--control PORT`) through `solidcraft-cli mcp --connect` and builds an electronics enclosure one
`execute` call at a time (`enclosure_steps.json`): a rounded box, shelled open at the top, a
USB port cut through a side wall, four screw bosses, and then a change of the `width`
parameter that the timeline rebuilds. `examples/demo/record.sh` records the run with ffmpeg,
with each step's caption burnt in.

`examples/demo/enclosure_ui_mcp.py` (v2) builds the same part the way a person would: the
modelling goes through the app's UI over its control channel. The pointer glides to toolbar
buttons and faces and clicks them, the real dialogs open, the sketches go on the model's faces,
and the camera follows. The parameters, the sketch dimensions bound to them and two extrudes go
over MCP. With `--story v3` (the default) one standoff is patterned 2 × 2 in the Rectangular
Pattern dialog with spacings from the parameters, and width and wall are then changed in the
Parameters dialog. `record_ui.sh` records it and draws the pointer and the captions.

## A typical session

```text
→ {"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18","capabilities":{},"clientInfo":{"name":"me","version":"1"}}}
→ {"jsonrpc":"2.0","method":"notifications/initialized"}
→ {"jsonrpc":"2.0","id":2,"method":"tools/call","params":{"name":"batch","arguments":{"commands":[
     {"command":"sketch.create","params":{"plane":"XY"}},
     {"command":"sketch.rectangle.two_point","params":{"p0":[0,0],"p1":[40,30]}},
     {"command":"sketch.finish"},
     {"command":"solid.extrude","params":{"distance":20}},
     {"command":"solid.fillet","params":{"edges":[[0,0,10]],"radius":3}},
     {"command":"sketch.create","params":{"plane":"XY"}},
     {"command":"sketch.circle.center","params":{"center":[20,15],"radius":5}},
     {"command":"solid.extrude","params":{"distance":20,"operation":"cut"}}]}}}
← {"jsonrpc":"2.0","id":2,"result":{"content":[{"type":"text","text":"{\"ok\": true, \"completed\": 8, \"results\": [...]}"}]}}
→ {"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"measure","arguments":{}}}
← … "total": {"volume_mm3": 22390.6, …}
→ {"jsonrpc":"2.0","id":4,"method":"tools/call","params":{"name":"screenshot","arguments":{"view":"iso"}}}
← {"jsonrpc":"2.0","id":4,"result":{"content":[{"type":"image","mimeType":"image/png","data":"iVBORw0…"},{"type":"text","text":"{\"source\":\"model\",…}"}]}}
→ {"jsonrpc":"2.0","id":5,"method":"tools/call","params":{"name":"export","arguments":{"path":"/tmp/part.step"}}}
```

The tests in `crates/mcp/src/tests.rs` run sessions like this (box → fillet → hole, parameters,
batch rollback, hostile arguments) and check the results only through MCP.
