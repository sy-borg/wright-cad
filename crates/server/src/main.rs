//! `wright` — the headless server.
//!
//! Speaks line-delimited JSON-RPC 2.0 on **stdio** (default) or **TCP**
//! (`wright --tcp 7860`). `wright up` starts the shared TCP engine and the
//! viewer together for the human/agent loop. Banner and diagnostics go to
//! stderr, so stdout stays a clean protocol channel — pipe-friendly for agents.
//!
//! Engine sharing:
//! - stdio: one engine for the single client (isolated, private).
//! - TCP: ONE shared engine — every connection sees the same documents,
//!   so an agent drawing over MCP is instantly visible to a viewer.
//!   After every mutating command the server broadcasts a `scene_changed`
//!   JSON-RPC notification (no `id`) to all connections; viewers listen
//!   and refresh themselves.
//!
//! Hosted engines pass `--workspace DIR`: commands may then only read and
//! write paths inside that project directory, and the process runs with DIR
//! as its working directory. `--bind ADDR` exists so a container can listen
//! on its private network; the engine has no authentication of its own.

use std::io::{BufRead, BufReader, Write};
use std::net::{IpAddr, Ipv4Addr, TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Command as Process, ExitCode};
use std::sync::{Arc, Mutex, mpsc};

use wright_core::{Engine, Workspace};
use wright_protocol::{
    Command, CommandResult, PROTOCOL_VERSION, RpcError, RpcRequest, RpcResponse,
};
use serde_json::{Map, Value, json};

mod session;

const USAGE: &str = "\
usage:
  wright [--tcp PORT [--bind ADDR]] [--workspace DIR]
  wright up [--port PORT] [--bind ADDR] [--workspace DIR] [--no-view] [--view PATH]
  wright --version

  --tcp PORT       serve the command bus on TCP instead of stdio
  --bind ADDR      listen address for --tcp (default 127.0.0.1)
  --workspace DIR  confine file commands to DIR and run inside it (hosted mode)
  -V, --version    print the engine version and wire protocol version
  -h, --help       print this usage";

fn print_version() {
    println!("Wright CAD {} (protocol {PROTOCOL_VERSION})", env!("CARGO_PKG_VERSION"));
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        Some("up") => return up(&args[1..]),
        Some("--version" | "-V") => {
            print_version();
            return ExitCode::SUCCESS;
        },
        Some("--help" | "-h") => {
            eprintln!("{USAGE}");
            return ExitCode::SUCCESS;
        },
        _ => {},
    }

    let opts = match parse_options(&args) {
        Ok(opts) => opts,
        Err(err) => {
            eprintln!("wright: {err}");
            eprintln!("{USAGE}");
            return ExitCode::from(2);
        },
    };
    if opts.tcp.is_none() && opts.bind.is_some() {
        eprintln!("wright: --bind only applies to --tcp");
        return ExitCode::from(2);
    }

    let workspace = match prepare_workspace(opts.workspace.as_deref()) {
        Ok(workspace) => workspace,
        Err(err) => {
            eprintln!("wright: {err}");
            return ExitCode::FAILURE;
        },
    };

    match opts.tcp {
        Some(port) => serve_tcp(opts.bind.unwrap_or(IpAddr::V4(Ipv4Addr::LOCALHOST)), port, workspace),
        None => serve_stdio(workspace),
    }
}

/// Parsed command-line options for the plain engine modes.
struct Options {
    tcp: Option<u16>,
    bind: Option<IpAddr>,
    workspace: Option<PathBuf>,
}

fn parse_options(args: &[String]) -> Result<Options, String> {
    let mut opts = Options { tcp: None, bind: None, workspace: None };
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--tcp" => {
                let value = args.get(i + 1).ok_or("--tcp needs a port")?;
                opts.tcp = Some(value.parse::<u16>().map_err(|_| format!("invalid port: {value}"))?);
                i += 2;
            },
            "--bind" => {
                let value = args.get(i + 1).ok_or("--bind needs an address")?;
                opts.bind = Some(
                    value.parse::<IpAddr>().map_err(|_| format!("invalid bind address: {value}"))?,
                );
                i += 2;
            },
            "--workspace" => {
                let value = args.get(i + 1).ok_or("--workspace needs a directory")?;
                opts.workspace = Some(PathBuf::from(value));
                i += 2;
            },
            "--help" | "-h" => {
                eprintln!("{USAGE}");
                std::process::exit(0);
            },
            "--version" | "-V" => {
                print_version();
                std::process::exit(0);
            },
            other => return Err(format!("unknown argument: {other}")),
        }
    }
    Ok(opts)
}

/// Create/enter the project directory and build its path policy. Chdir is
/// deliberate: relative paths in diagnostics, the session descriptor and
/// child processes all follow the project the engine is serving.
fn prepare_workspace(dir: Option<&Path>) -> Result<Option<Workspace>, String> {
    let Some(dir) = dir else {
        return Ok(None);
    };
    let workspace = Workspace::rooted(dir).map_err(|e| e.to_string())?;
    let root = workspace.root().expect("rooted workspace has a root").to_path_buf();
    std::env::set_current_dir(&root)
        .map_err(|e| format!("cannot enter workspace '{}': {e}", root.display()))?;
    Ok(Some(workspace))
}

// --- `wright up`: one command for the human/agent loop -------------------------

struct UpOptions {
    port: u16,
    bind: Option<IpAddr>,
    workspace: Option<PathBuf>,
    view: bool,
    view_bin: Option<PathBuf>,
}

fn parse_up(args: &[String]) -> Result<UpOptions, String> {
    let mut opts = UpOptions { port: 7860, bind: None, workspace: None, view: true, view_bin: None };
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--port" | "-p" => {
                let value = args.get(i + 1).ok_or("--port needs a value")?;
                opts.port =
                    value.parse::<u16>().map_err(|_| format!("invalid port: {value}"))?;
                i += 2;
            },
            "--bind" => {
                let value = args.get(i + 1).ok_or("--bind needs an address")?;
                opts.bind = Some(
                    value.parse::<IpAddr>().map_err(|_| format!("invalid bind address: {value}"))?,
                );
                i += 2;
            },
            "--workspace" => {
                let value = args.get(i + 1).ok_or("--workspace needs a directory")?;
                opts.workspace = Some(PathBuf::from(value));
                i += 2;
            },
            "--no-view" => {
                opts.view = false;
                i += 1;
            },
            "--view" => {
                let value = args.get(i + 1).ok_or("--view needs a path")?;
                opts.view_bin = Some(PathBuf::from(value));
                i += 2;
            },
            other => return Err(format!("unknown argument: {other}")),
        }
    }
    Ok(opts)
}

fn print_up_usage() {
    eprintln!(
        "usage: wright up [--port PORT] [--bind ADDR] [--workspace DIR] [--no-view] [--view PATH]\n\
         \n\
         Start the shared engine and (by default) the native viewer in one command.\n\
         The engine publishes this project's session descriptor, so Wright.open()\n\
         and wright-mcp attach to it automatically.\n\
         \n\
         --port PORT     command-bus port (default 7860; 0 picks a free port)\n\
         --bind ADDR     listen address (default 127.0.0.1; containers use 0.0.0.0)\n\
         --workspace DIR confine file commands to DIR and run inside it (hosted mode)\n\
         --no-view       start only the engine (headless or remote)\n\
         --view PATH     viewer binary (default: wright-view next to this binary)"
    );
}

fn up(args: &[String]) -> ExitCode {
    if args.iter().any(|arg| arg == "--help" || arg == "-h") {
        print_up_usage();
        return ExitCode::SUCCESS;
    }
    let opts = match parse_up(args) {
        Ok(opts) => opts,
        Err(err) => {
            eprintln!("wright up: {err}");
            print_up_usage();
            return ExitCode::from(2);
        },
    };

    let workspace = match prepare_workspace(opts.workspace.as_deref()) {
        Ok(workspace) => workspace,
        Err(err) => {
            eprintln!("wright up: {err}");
            return ExitCode::FAILURE;
        },
    };
    let bind = opts.bind.unwrap_or(IpAddr::V4(Ipv4Addr::LOCALHOST));
    let (listener, port) = match bind_tcp(bind, opts.port) {
        Ok(bound) => bound,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::FAILURE;
        },
    };
    announce_tcp(bind, port, workspace.as_ref());
    eprintln!("agent: start OpenCode; wright-mcp now attaches to this engine automatically");
    if port != 7860 {
        let host = if bind.is_loopback() { "127.0.0.1".to_string() } else { bind.to_string() };
        eprintln!(
            "       non-default port: WRIGHT_CONNECT={host}:{port} for clients outside this project"
        );
    }

    // The engine runs on a thread; returning from `up` exits the process and
    // tears it down, which is the supervisor's shutdown path. Ctrl-C reaches
    // the viewer too because both stay in the terminal's process group.
    let engine = std::thread::spawn(move || serve_listener(listener, workspace));

    if !opts.view {
        eprintln!("viewer: skipped (--no-view)");
        let _ = engine.join();
        return ExitCode::SUCCESS;
    }

    let viewer = match opts.view_bin.clone().or_else(default_viewer_bin) {
        Some(path) => path,
        None => {
            eprintln!(
                "viewer: wright-view not found (build it with `cargo build`, pass --view PATH, or use --no-view)"
            );
            return ExitCode::FAILURE;
        },
    };
    eprintln!("viewer: {} --port {port}", viewer.display());
    let mut child = match Process::new(&viewer).arg("--port").arg(port.to_string()).spawn() {
        Ok(child) => child,
        Err(err) => {
            eprintln!("viewer: cannot start {}: {err}", viewer.display());
            return ExitCode::FAILURE;
        },
    };
    match child.wait() {
        Ok(status) if status.success() => eprintln!("viewer closed; stopping engine"),
        Ok(status) => eprintln!("viewer exited with {status}; stopping engine"),
        Err(err) => eprintln!("viewer: wait failed: {err}; stopping engine"),
    }
    ExitCode::SUCCESS
}

fn default_viewer_bin() -> Option<PathBuf> {
    if let Some(path) = std::env::var_os("WRIGHT_VIEW") {
        return Some(PathBuf::from(path));
    }
    if let Ok(exe) = std::env::current_exe() {
        let sibling = exe.with_file_name(viewer_name());
        if sibling.is_file() {
            return Some(sibling);
        }
    }
    find_in_path(viewer_name())
}

fn viewer_name() -> &'static str {
    if cfg!(windows) { "wright-view.exe" } else { "wright-view" }
}

fn find_in_path(name: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    std::env::split_paths(&path).map(|dir| dir.join(name)).find(|candidate| candidate.is_file())
}

// --- notification fan-out ------------------------------------------------------

/// Maximum number of outbound messages queued per TCP connection. The queue
/// is bounded so a client that stops reading can neither make the server
/// allocate without limit nor block other connections.
const OUTBOUND_QUEUE_CAPACITY: usize = 8;

/// One connection's bounded outbound queue plus a shutdown handle. Own
/// responses use blocking `send` (controlled backpressure on that connection
/// only); broadcasts use non-blocking `try_notify` and disconnect a lagging
/// viewer instead of stalling the broadcaster.
struct ConnectionSink {
    tx: mpsc::SyncSender<String>,
    stream: TcpStream,
}

impl ConnectionSink {
    fn send_response(&self, line: String) -> bool {
        self.tx.send(line).is_ok()
    }

    fn try_notify(&self, line: &str) -> bool {
        match self.tx.try_send(line.to_string()) {
            Ok(()) => true,
            Err(mpsc::TrySendError::Full(_)) | Err(mpsc::TrySendError::Disconnected(_)) => {
                self.close();
                false
            },
        }
    }

    fn close(&self) {
        let _ = self.stream.shutdown(std::net::Shutdown::Both);
    }
}

/// Fan-out for `scene_changed` notifications. Sinks are `Arc`'d so dead
/// connections can be removed by identity.
struct Broadcaster {
    sinks: Mutex<Vec<Arc<ConnectionSink>>>,
}

impl Broadcaster {
    fn new() -> Self {
        Self { sinks: Mutex::new(Vec::new()) }
    }

    fn add(&self, sink: Arc<ConnectionSink>) {
        self.sinks.lock().unwrap().push(sink);
    }

    fn remove(&self, sink: &Arc<ConnectionSink>) {
        self.sinks.lock().unwrap().retain(|s| !Arc::ptr_eq(s, sink));
    }

    fn send_except(&self, except: &Arc<ConnectionSink>, line: &str) {
        let mut sinks = self.sinks.lock().unwrap();
        sinks.retain(|sink| Arc::ptr_eq(sink, except) || sink.try_notify(line));
    }
}

fn scene_changed(command: &Command, result: &CommandResult) -> String {
    // Create/open have no doc in their params; the result names the new
    // document, so viewers can react to it without re-listing blindly.
    let doc = command.doc().or_else(|| match result {
        CommandResult::DocumentCreated { doc }
        | CommandResult::DocumentOpened { doc, .. } => Some(*doc),
        _ => None,
    });
    let params = match doc {
        Some(doc) => json!({ "doc": doc }),
        None => json!({}),
    };
    json!({ "jsonrpc": "2.0", "method": "scene_changed", "params": params }).to_string()
}

// --- modes ---------------------------------------------------------------------

fn serve_stdio(workspace: Option<Workspace>) -> ExitCode {
    eprintln!(
        "Wright CAD v{} | protocol: stdio | engine: private to this session",
        env!("CARGO_PKG_VERSION")
    );
    if let Some(ws) = &workspace {
        print_workspace(ws);
    }
    let stdin = std::io::stdin();
    let mut out = std::io::stdout().lock();

    let engine = Mutex::new(build_engine(workspace));
    for line in BufReader::new(stdin).lines() {
        match line {
            Ok(line) => {
                if line.trim().is_empty() {
                    continue;
                }
                if let Some((response, _notify)) = handle_line(&engine, &line, None) {
                    if writeln!(out, "{response}").is_err() {
                        // Client went away.
                        return ExitCode::SUCCESS;
                    }
                    let _ = out.flush();
                }
            },
            Err(err) => {
                eprintln!("stdio read error: {err}");
                return ExitCode::SUCCESS;
            },
        }
    }
    ExitCode::SUCCESS
}

fn bind_tcp(bind: IpAddr, port: u16) -> Result<(TcpListener, u16), String> {
    let listener = TcpListener::bind((bind, port))
        .map_err(|err| format!("cannot bind {bind}:{port}: {err}"))?;
    // `--tcp 0` asks the OS for a free port; report the real one.
    let port = listener.local_addr().map(|addr| addr.port()).unwrap_or(port);
    Ok((listener, port))
}

fn print_workspace(ws: &Workspace) {
    if let Some(root) = ws.root() {
        eprintln!(
            "workspace: {} (command paths are relative to this directory; absolute paths and `..` are rejected)",
            root.display()
        );
    }
}

fn announce_tcp(bind: IpAddr, port: u16, workspace: Option<&Workspace>) {
    eprintln!(
        "Wright CAD v{} | protocol: tcp | listening on {bind}:{port}",
        env!("CARGO_PKG_VERSION")
    );
    eprintln!("docs: one shared document space for every connection; mutations broadcast scene_changed");
    if let Some(ws) = workspace {
        print_workspace(ws);
    }
    if !bind.is_loopback() {
        eprintln!(
            "warning: listening beyond loopback; the engine has no authentication — expose it only on a private network"
        );
    }
    if let Some(path) = session::publish(port) {
        eprintln!("session: {} (Wright.open() discovers this server)", path.display());
    }
}

fn build_engine(workspace: Option<Workspace>) -> Engine {
    match workspace {
        Some(ws) => Engine::new().with_workspace(ws),
        None => Engine::new(),
    }
}

fn serve_tcp(bind: IpAddr, port: u16, workspace: Option<Workspace>) -> ExitCode {
    let (listener, port) = match bind_tcp(bind, port) {
        Ok(bound) => bound,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::FAILURE;
        },
    };
    announce_tcp(bind, port, workspace.as_ref());
    serve_listener(listener, workspace)
}

fn serve_listener(listener: TcpListener, workspace: Option<Workspace>) -> ExitCode {
    let engine = Arc::new(Mutex::new(build_engine(workspace)));
    let bus = Arc::new(Broadcaster::new());

    for stream in listener.incoming() {
        match stream {
            Ok(stream) => {
                let engine = engine.clone();
                let bus = bus.clone();
                std::thread::spawn(move || {
                    if let Err(err) = handle_connection(stream, engine, bus) {
                        eprintln!("connection ended: {err}");
                    }
                });
            },
            Err(err) => eprintln!("accept error: {err}"),
        }
    }
    ExitCode::SUCCESS
}

type SharedEngine = Arc<Mutex<Engine>>;

fn handle_connection(
    stream: TcpStream,
    engine: SharedEngine,
    bus: Arc<Broadcaster>,
) -> Result<(), std::io::Error> {
    let writer = stream.try_clone()?;
    let control = stream.try_clone()?;
    let (tx, rx) = mpsc::sync_channel::<String>(OUTBOUND_QUEUE_CAPACITY);
    let sink = Arc::new(ConnectionSink { tx, stream: control });
    bus.add(sink.clone());

    // Writer thread: serializes responses + notifications onto the socket.
    std::thread::spawn(move || {
        let mut writer = writer;
        for msg in rx {
            if writeln!(writer, "{msg}").is_err() {
                let _ = writer.shutdown(std::net::Shutdown::Both);
                break;
            }
        }
    });

    let mut read_error = None;
    for line in BufReader::new(stream).lines() {
        let line = match line {
            Ok(line) => line,
            Err(err) => {
                read_error = Some(err);
                break;
            },
        };
        if line.trim().is_empty() {
            continue;
        }
        if let Some((response, notify)) = handle_line(&engine, &line, Some(&bus)) {
            // The caller gets its response; other connections get the
            // scene_changed notification. The caller already knows it
            // changed the scene — echoing it back would pollute its stream.
            if !sink.send_response(response) {
                break;
            }
            if let Some(note) = notify {
                bus.send_except(&sink, &note);
            }
        }
    }
    bus.remove(&sink);
    match read_error {
        Some(err) => Err(err),
        None => Ok(()),
    }
}

// --- request handling ------------------------------------------------------------

/// Parse one request line, execute it, serialize the response. Returns
/// the response plus a `scene_changed` notification to fan out on success
/// of a mutating command (so callers can order response-before-notify).
fn handle_line(
    engine: &Mutex<Engine>,
    line: &str,
    _bus: Option<&Broadcaster>,
) -> Option<(String, Option<String>)> {
    let req: RpcRequest = match serde_json::from_str(line) {
        Ok(req) => req,
        Err(err) => {
            // Recover the id if we can, else answer with id 0 so the client
            // learns about the failure instead of hanging.
            let id = serde_json::from_str::<Value>(line)
                .ok()
                .and_then(|v| v.get("id").and_then(Value::as_u64))
                .unwrap_or(0);
            return serde_json::to_string(&RpcResponse::err(
                id,
                RpcError::parse(format!("unparseable request: {err}")),
            ))
            .ok()
            .map(|response| (response, None));
        },
    };

    let response = match to_command(&req) {
        Ok(command) => {
            // Create/open know their document only after they run, so keep a
            // copy of mutating commands and build the notification from the
            // result rather than from the request params.
            let notify_for = command.is_mutating().then(|| command.clone());
            match engine.lock().unwrap().execute(command) {
                Ok(result) => {
                    let notify = notify_for
                        .as_ref()
                        .map(|command| scene_changed(command, &result));
                    (RpcResponse::ok(req.id, result), notify)
                },
                Err(err) => (RpcResponse::err(req.id, RpcError::invalid_params(err.to_string())), None),
            }
        },
        Err(err) => {
            // serde reports unknown methods as "unknown variant".
            let code = if err.to_string().contains("unknown variant") {
                RpcError::method_not_found(format!(
                    "unknown method: {} (hint: the command reference is in README.md; \
                     MCP agents can call wright_help, Python clients cad.help())",
                    req.method
                ))
            } else {
                RpcError::invalid_params(err.to_string())
            };
            (RpcResponse::err(req.id, code), None)
        },
    };

    let (response, notify) = response;
    let response = serde_json::to_string(&response).ok()?;
    // `notify` is already a serialized JSON-RPC line.
    Some((response, notify))
}

/// JSON-RPC `method` + `params` -> [`Command`]. The method tag is merged
/// into the params object so the protocol enum deserializes directly.
fn to_command(req: &RpcRequest) -> Result<Command, serde_json::Error> {
    let mut params = match &req.params {
        Value::Object(map) => map.clone(),
        Value::Null => Map::new(),
        _ => {
            return Err(serde::de::Error::custom(format!(
                "params must be a JSON object (method: {})",
                req.method
            )))
        },
    };
    params.insert("method".into(), Value::String(req.method.clone()));
    serde_json::from_value(Value::Object(params))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn notified_doc(line: &str) -> Option<u64> {
        let value: Value = serde_json::from_str(line).expect("notification json");
        assert_eq!(value["method"], "scene_changed");
        value["params"].get("doc").and_then(Value::as_u64)
    }

    #[test]
    fn unknown_method_error_points_at_the_command_reference() {
        let engine = Mutex::new(Engine::new());
        let line = r#"{"jsonrpc":"2.0","id":1,"method":"help","params":{}}"#;
        let (response, _) = handle_line(&engine, line, None).expect("response");
        let value: Value = serde_json::from_str(&response).expect("json");
        let message = value["error"]["message"].as_str().expect("message");
        assert!(message.contains("unknown method: help"));
        assert!(message.contains("README"));
        assert!(message.contains("wright_help"));
    }

    #[test]
    fn create_and_open_notifications_name_the_new_document() {
        let create = Command::CreateDocument { name: "bracket".into(), doc: None, units: None };
        let created = CommandResult::DocumentCreated { doc: 7 };
        assert_eq!(notified_doc(&scene_changed(&create, &created)), Some(7));

        let open = Command::OpenDocument { path: "/tmp/a.wcad".into(), name: None };
        let opened =
            CommandResult::DocumentOpened {
                doc: 8,
                name: "a".into(),
                commands: 1,
                params: 0,
                entities: 1,
                units: wright_protocol::LengthUnit::Millimeter,
            };
        assert_eq!(notified_doc(&scene_changed(&open, &opened)), Some(8));
    }

    #[test]
    fn clear_document_is_a_document_scoped_mutation() {
        let clear = Command::ClearDocument { doc: 3 };
        assert!(clear.is_mutating());
        assert_eq!(clear.doc(), Some(3));
        let notified = scene_changed(&clear, &CommandResult::Cleared { doc: 3 });
        assert_eq!(notified_doc(&notified), Some(3));
    }

    fn strings(items: &[&str]) -> Vec<String> {
        items.iter().map(|item| item.to_string()).collect()
    }

    #[test]
    fn up_defaults_to_the_conventional_port_and_viewer() {
        let opts = parse_up(&[]).unwrap();
        assert_eq!(opts.port, 7860);
        assert!(opts.view);
        assert!(opts.view_bin.is_none());
        assert!(opts.bind.is_none());
        assert!(opts.workspace.is_none());
    }

    #[test]
    fn options_parse_tcp_bind_and_workspace() {
        let opts = parse_options(&strings(&[
            "--tcp",
            "9000",
            "--bind",
            "0.0.0.0",
            "--workspace",
            "/tmp/project",
        ]))
        .unwrap();
        assert_eq!(opts.tcp, Some(9000));
        assert_eq!(opts.bind, Some("0.0.0.0".parse().unwrap()));
        assert_eq!(opts.workspace.as_deref(), Some(Path::new("/tmp/project")));

        assert!(parse_options(&strings(&["--tcp", "nope"])).is_err());
        assert!(parse_options(&strings(&["--bind", "not-an-addr"])).is_err());
        assert!(parse_options(&strings(&["--workspace"])).is_err());
        assert!(parse_options(&strings(&["--bogus"])).is_err());
    }

    #[test]
    fn up_parses_workspace_bind_and_viewer_flags() {
        let opts = parse_up(&strings(&[
            "--port",
            "0",
            "--bind",
            "0.0.0.0",
            "--workspace",
            "/tmp/project",
            "--no-view",
            "--view",
            "/tmp/wright-view",
        ]))
        .unwrap();
        assert_eq!(opts.port, 0);
        assert_eq!(opts.bind, Some("0.0.0.0".parse().unwrap()));
        assert_eq!(opts.workspace.as_deref(), Some(Path::new("/tmp/project")));
        assert!(!opts.view);
        assert_eq!(opts.view_bin.as_deref(), Some(Path::new("/tmp/wright-view")));
    }

    #[test]
    fn up_parses_port_and_viewer_flags() {
        let opts = parse_up(&strings(&["--port", "0", "--no-view", "--view", "/tmp/wright-view"]))
            .unwrap();
        assert_eq!(opts.port, 0);
        assert!(!opts.view);
        assert_eq!(opts.view_bin.as_deref(), Some(std::path::Path::new("/tmp/wright-view")));
    }

    #[test]
    fn up_rejects_missing_or_invalid_values() {
        assert!(parse_up(&strings(&["--port"])).is_err());
        assert!(parse_up(&strings(&["--port", "not-a-port"])).is_err());
        assert!(parse_up(&strings(&["--view"])).is_err());
        assert!(parse_up(&strings(&["--bogus"])).is_err());
    }
}
