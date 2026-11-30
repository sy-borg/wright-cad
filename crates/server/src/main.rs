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

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::path::PathBuf;
use std::process::{Command as Process, ExitCode};
use std::sync::{Arc, Mutex, mpsc};

use wright_core::Engine;
use wright_protocol::{Command, CommandResult, RpcError, RpcRequest, RpcResponse};
use serde_json::{Map, Value, json};

mod session;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("up") {
        return up(&args[1..]);
    }

    let mut tcp_port: Option<u16> = None;
    let mut args = args.into_iter();
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--tcp" => match args.next().and_then(|v| v.parse::<u16>().ok()) {
                Some(port) => tcp_port = Some(port),
                None => {
                    eprintln!("usage: wright [--tcp PORT] | wright up [--port PORT] [--no-view]");
                    return ExitCode::from(2);
                },
            },
            "--help" | "-h" => {
                eprintln!(
                    "usage: wright [--tcp PORT] | wright up [--port PORT] [--no-view] [--view PATH]"
                );
                return ExitCode::SUCCESS;
            },
            other => {
                eprintln!("unknown argument: {other}");
                return ExitCode::from(2);
            },
        }
    }

    match tcp_port {
        Some(port) => serve_tcp(port),
        None => serve_stdio(),
    }
}

// --- `wright up`: one command for the human/agent loop -------------------------

struct UpOptions {
    port: u16,
    view: bool,
    view_bin: Option<PathBuf>,
}

fn parse_up(args: &[String]) -> Result<UpOptions, String> {
    let mut opts = UpOptions { port: 7860, view: true, view_bin: None };
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--port" | "-p" => {
                let value = args.get(i + 1).ok_or("--port needs a value")?;
                opts.port =
                    value.parse::<u16>().map_err(|_| format!("invalid port: {value}"))?;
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
        "usage: wright up [--port PORT] [--no-view] [--view PATH]\n\
         \n\
         Start the shared engine and (by default) the native viewer in one command.\n\
         The engine publishes this project's session descriptor, so Wright.open()\n\
         and wright-mcp attach to it automatically.\n\
         \n\
         --port PORT   command-bus port (default 7860; 0 picks a free port)\n\
         --no-view     start only the engine (headless or remote)\n\
         --view PATH   viewer binary (default: wright-view next to this binary)"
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

    let (listener, port) = match bind_tcp(opts.port) {
        Ok(bound) => bound,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::FAILURE;
        },
    };
    announce_tcp(port);
    eprintln!("agent: start OpenCode; wright-mcp now attaches to this engine automatically");
    if port != 7860 {
        eprintln!(
            "       non-default port: WRIGHT_CONNECT=127.0.0.1:{port} for clients outside this project"
        );
    }

    // The engine runs on a thread; returning from `up` exits the process and
    // tears it down, which is the supervisor's shutdown path. Ctrl-C reaches
    // the viewer too because both stay in the terminal's process group.
    let engine = std::thread::spawn(move || serve_listener(listener));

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

/// Fan-out for `scene_changed` notifications. Sinks are `Arc`'d so dead
/// connections can be removed by identity.
struct Broadcaster {
    sinks: Mutex<Vec<Arc<mpsc::Sender<String>>>>,
}

impl Broadcaster {
    fn new() -> Self {
        Self { sinks: Mutex::new(Vec::new()) }
    }

    fn add(&self, sink: Arc<mpsc::Sender<String>>) {
        self.sinks.lock().unwrap().push(sink);
    }

    fn remove(&self, sink: &Arc<mpsc::Sender<String>>) {
        self.sinks.lock().unwrap().retain(|s| !Arc::ptr_eq(s, sink));
    }

    fn send_except(&self, except: &Arc<mpsc::Sender<String>>, line: &str) {
        for sink in self.sinks.lock().unwrap().iter() {
            if !Arc::ptr_eq(sink, except) {
                let _ = sink.send(line.to_string());
            }
        }
    }

    #[allow(dead_code)] // kept for future all-client broadcasts
    fn send(&self, line: &str) {
        for sink in self.sinks.lock().unwrap().iter() {
            let _ = sink.send(line.to_string());
        }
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

fn serve_stdio() -> ExitCode {
    eprintln!(
        "Wright CAD v{} | protocol: stdio | engine: private to this session",
        env!("CARGO_PKG_VERSION")
    );
    let stdin = std::io::stdin();
    let mut out = std::io::stdout().lock();

    let engine = Mutex::new(Engine::new());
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

fn bind_tcp(port: u16) -> Result<(TcpListener, u16), String> {
    let listener = TcpListener::bind(("127.0.0.1", port))
        .map_err(|err| format!("cannot bind 127.0.0.1:{port}: {err}"))?;
    // `--tcp 0` asks the OS for a free port; report the real one.
    let port = listener.local_addr().map(|addr| addr.port()).unwrap_or(port);
    Ok((listener, port))
}

fn announce_tcp(port: u16) {
    eprintln!(
        "Wright CAD v{} | protocol: tcp | listening on 127.0.0.1:{port}",
        env!("CARGO_PKG_VERSION")
    );
    eprintln!("docs: one shared document space for every connection; mutations broadcast scene_changed");
    if let Some(path) = session::publish(port) {
        eprintln!("session: {} (Wright.open() discovers this server)", path.display());
    }
}

fn serve_tcp(port: u16) -> ExitCode {
    let (listener, port) = match bind_tcp(port) {
        Ok(bound) => bound,
        Err(err) => {
            eprintln!("{err}");
            return ExitCode::FAILURE;
        },
    };
    announce_tcp(port);
    serve_listener(listener)
}

fn serve_listener(listener: TcpListener) -> ExitCode {
    let engine = Arc::new(Mutex::new(Engine::new()));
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
    let (tx, rx) = mpsc::channel::<String>();
    let tx = Arc::new(tx);
    bus.add(tx.clone());

    // Writer thread: serializes responses + notifications onto the socket,
    // so the read loop never blocks on a slow client.
    std::thread::spawn(move || {
        let mut writer = writer;
        for msg in rx {
            if writeln!(writer, "{msg}").is_err() {
                break;
            }
        }
    });

    for line in BufReader::new(stream).lines() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        if let Some((response, notify)) = handle_line(&engine, &line, Some(&bus)) {
            // The caller gets its response; other connections get the
            // scene_changed notification. The caller already knows it
            // changed the scene — echoing it back would pollute its stream.
            let _ = tx.send(response);
            if let Some(note) = notify {
                bus.send_except(&tx, &note);
            }
        }
    }
    bus.remove(&tx);
    Ok(())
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
        let create = Command::CreateDocument { name: "bracket".into(), doc: None };
        let created = CommandResult::DocumentCreated { doc: 7 };
        assert_eq!(notified_doc(&scene_changed(&create, &created)), Some(7));

        let open = Command::OpenDocument { path: "/tmp/a.wcad".into(), name: None };
        let opened =
            CommandResult::DocumentOpened { doc: 8, name: "a".into(), commands: 1, params: 0, entities: 1 };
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
