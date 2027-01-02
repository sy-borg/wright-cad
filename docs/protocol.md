# Wright CAD wire protocol

This is the contract a **remote client or gateway** can pin against. It covers
the transport framing, envelopes, notifications, error codes, lifecycle and the
filesystem policy of a hosted engine. The command reference (every method and
its parameters) lives in [`README.md`](../README.md); this file is the stable
part around it.

Current version: `PROTOCOL_VERSION` in
[`crates/protocol/src/lib.rs`](../crates/protocol/src/lib.rs).

## Transport and framing

- **TCP** (`wright --tcp PORT`, default port 7860, default bind `127.0.0.1`) or
  **stdio** (`wright`, one client per process).
- One JSON-RPC 2.0 object per line, UTF-8, terminated by `\n`. There is no
  `Content-Length` framing and no length prefix. Message size is bounded only
  by memory; a gateway should cap line length.
- In stdio mode stdout carries protocol lines only; banners and diagnostics go
  to stderr. A TCP connection is the same stream, per connection.
- One TCP process exposes **one document space**. Every connection sees the
  same documents, and one engine serializes commands (one at a time). Isolation
  between tenants is therefore a process boundary, not a parameter.
- Each connection has a bounded outbound queue. Responses apply blocking
  backpressure to that connection only; a connection whose queue fills with
  notifications is disconnected, so a non-reading client cannot exhaust memory
  or stall other connections.

## Requests and responses

```json
{"jsonrpc":"2.0","id":7,"method":"create_document","params":{"name":"bracket"}}
{"jsonrpc":"2.0","id":7,"result":{"document_created":{"doc":1,"name":"bracket"}}}
```

- `id` is a required non-null integer chosen by the client.
- `params` is a JSON object. The engine never uses positional parameters.
- `jsonrpc` is optional on input and always `"2.0"` on output.
- `result` is an **externally tagged** enum: the payload is keyed by the result
  name (`document_created`, `scene`, `stl_exported`, ...), so clients must not
  assume a flat object.
- A failed command returns `error` instead of `result`; `id` is always echoed
  so a client can correlate.

## Errors

| Code | Meaning |
| --- | --- |
| `-32700` | Unparseable request line (the id is recovered when possible, else `0`) |
| `-32601` | Unknown method |
| `-32602` | Invalid parameters: every command-level failure, including policy and I/O errors |
| `-32603` | Internal error (reserved) |

`message` is human-readable and self-contained, often with a `(hint: ...)`
suffix aimed at an agent. Clients should surface it verbatim; it is not a
machine-readable error taxonomy and may change its wording.

## Notifications

After any **mutating** command (modeling, imports, parameter edits, undo/redo,
document lifecycle, `arrange`, `batch`) the engine sends, to every connection
except the caller:

```json
{"jsonrpc":"2.0","method":"scene_changed","params":{"doc":1}}
```

- Notifications have no `id` and must be ignored by request/response matchers.
- `params.doc` names the affected document when it is known; `create_document`
  and `open_document` resolve it from the result, so the notification carries
  the new id.
- Ordering per connection is guaranteed: the caller's response is written
  before other connections see the notification.
- `scene_changed` carries no revision. A connection that stays open cannot
  miss an update (TCP ordering); a reconnecting client must resynchronize with
  `list_documents` + `get_scene`. A gateway that needs a monotonic version can
  count its own forwarded notifications or read the per-document revision from
  `get_scene`.
- **Scene revisions (additive):** every `get_scene` result carries a runtime
  per-document `revision` (monotonic, never persisted; it restarts when the
  document is reopened or the engine restarts). Passing that value back as
  `since` returns an incremental delta when the engine still remembers that
  baseline: `delta: true`, `entities` with only added/changed entities, and
  `removed` with entity ids that left the requested projection (including
  derived-hidden changes). A baseline is keyed by `include_hidden`, so changing
  that flag requires a full fetch. A stale/unknown `since` — or an engine that
  predates revisions — returns a full snapshot with `delta` absent/false. The delta is
  additive; old clients ignore the new fields and continue to receive full
  scenes. Revisions are derived runtime state and never change replay,
  `.wcad` bytes or export geometry.

## Lifecycle and health

- The engine starts with no documents. Documents live in process memory; only
  `save_document` makes them durable. A restart loses unsaved work — the
  supervisor is responsible for saving before it stops an engine.
- No handshake is required or enforced. `initialize` returns
  `{"initialized":{"protocol_version":N,"server":"wright"}}` (plus
  `"workspace_root":"/abs/project"` on a `--workspace` engine) and is the
  recommended **liveness probe**; it is cheap and read-only. Clients and MCP
  adapters use `workspace_root` to tell the agent where relative paths land.
- Commands are serialized by one mutex, so a probe can queue behind a long
  boolean. Treat "no response within timeout" as unhealthy, not as "dead".
- `close_document` removes a document; `clear_document` empties it and keeps
  the id. Ids start at 1 and are never reused within a process.
- A document may carry a display length unit (`set_units`, default `mm`); the
  choice is additive metadata persisted in `.wcad` (omitted at `mm`), while
  program commands, parameters, geometry and report computation stay in
  canonical millimeters. Report results and scene/document info gained an
  optional `units` field; older readers ignore it.
- Expressions, tessellation, and 3MF imports have hard resource bounds;
  exceeding them returns `-32602` and leaves the engine serving.

## Adapter metadata

`mcp_manifest` is a read-only query with no document and no side effects. It
returns the engine-owned Model Context Protocol manifest:

```json
{"jsonrpc":"2.0","id":9,"method":"mcp_manifest","params":{}}
{"jsonrpc":"2.0","id":9,"result":{"mcp_manifest":{"manifest":{...}}}}
```

The manifest carries the `initialize` instructions, the tool definitions
(`wright_help`, `wright_execute`, `wright_scene`, `wright_render`) and the help
guides (index, topics, aliases, inline help method names). Each tool also names
a `handler` kind — `help`, `execute`, `scene` or `render` — telling a remote
adapter which generic behaviour to provide. The `handler` key is not part of
the MCP tool schema; adapters strip it before answering `tools/list`.

The text is generated from the Python adapter
(`python -m wright.mcp_manifest --write`) and embedded in the binary, so the
engine and its local MCP server cannot drift. The hosted gateway fetches this
command instead of carrying a copy. New fields may be added; adapters should
ignore unknown ones. The command is additive and does not change
`PROTOCOL_VERSION`.

## Hosted mode: paths and network

A local engine accepts whatever path the caller sends. A hosted engine is
started with `--workspace DIR`:

- The process `chdir`s into `DIR` (canonicalized).
- Every path-bearing command (`save_document`, `open_document`, imports,
  exports, `render_offscreen`, reference images, `diff_scene` baselines) is
  resolved **relative to `DIR`**.
- Absolute paths and any `..` component are rejected with `-32602`.
- Symlinks that resolve outside `DIR` are rejected. Writes are opened without
  following a final-component symlink (dangling links included), and every
  derived output path (such as numbered multi-sheet drawing exports) is
  validated before any output is written.
- Missing parent directories inside `DIR` are created for writes.
- Results report the resolved absolute path, which is inside `DIR`.
- `initialize` returns `workspace_root: "…/DIR"`. Every path-policy error names
  the effective root too, because MCP hosts may run with a different working
  directory than the engine. MCP tool results carry `workspace_root` so an
  agent knows where relative render/export/save paths land before writing.

A gateway still owns the real boundary: a minuscule container or sandbox
around `DIR`, read-only mounts for everything else, and no network egress from
the engine. The path policy is defence in depth, not the sandbox.

`--bind ADDR` exists for containers (e.g. `--bind 0.0.0.0` on a private
network). **The engine has no authentication**: never publish its port
directly, and keep `127.0.0.1` (the default) unless a trusted gateway is the
only reachable peer.

## Versioning

- `PROTOCOL_VERSION` changes only for **breaking** wire changes (renamed or
  removed methods, changed result shapes, changed semantics).
- Additive changes (new commands, new optional parameters, new result fields
  that older clients can ignore) do not bump it. Clients must tolerate unknown
  result fields.
- `.wcad` files carry their own `DOCUMENT_VERSION`, independent of the wire
  protocol. The engine replays older documents; see `README.md`.
- Method names are the `serde` tags in the `Command` enum and are part of the
  contract. `README.md` is the authoritative per-command reference; an unknown
  method error points at it.

## Release artifact and contract test

- `Dockerfile` builds an unprivileged image of the `wright` binary that runs as
  `--tcp 7860 --bind 0.0.0.0 --workspace /workspace`. Mount one project
  directory at `/workspace` per engine.
- [`crates/server/tests/remote_workspace.rs`](../crates/server/tests/remote_workspace.rs)
  is the contract smoke test: it spawns the real binary over TCP, creates a
  model, saves and reopens it relative to the workspace, proves that escaping
  paths are refused, and checks that `scene_changed` reaches a second
  connection. A client pinning this engine should run an equivalent test
  against the tag it pins.
