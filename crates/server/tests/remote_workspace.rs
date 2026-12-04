//! End-to-end smoke test for a hosted-style engine: spawn `wright --tcp` with
//! `--workspace`, talk the wire protocol, and prove that (a) project-relative
//! file commands land inside the workspace, (b) escaping paths are refused,
//! and (c) a second connection still receives `scene_changed`.
//!
//! This is the contract a cloud gateway pins against: no Rust API, only the
//! binary and line-delimited JSON-RPC.

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::{Child, Command as Process, Stdio};
use std::time::{Duration, Instant};

use serde_json::{Value, json};

struct Engine {
    child: Child,
    port: u16,
    dir: PathBuf,
}

impl Drop for Engine {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
        let _ = std::fs::remove_dir_all(&self.dir);
    }
}

fn free_port() -> u16 {
    let listener = TcpListener::bind(("127.0.0.1", 0)).expect("bind ephemeral port");
    listener.local_addr().expect("local addr").port()
}

/// Start the real binary in a fresh project directory.
fn start(name: &str) -> Engine {
    let dir = std::env::temp_dir().join(format!(
        "wright-remote-{}-{}-{name}",
        std::process::id(),
        free_port()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    let port = free_port();
    let child = Process::new(env!("CARGO_BIN_EXE_wright"))
        .arg("--tcp")
        .arg(port.to_string())
        .arg("--workspace")
        .arg(&dir)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("spawn wright");
    Engine { child, port, dir }
}

struct Client {
    reader: BufReader<TcpStream>,
    writer: TcpStream,
    next_id: u64,
}

impl Client {
    fn connect(engine: &Engine) -> Self {
        let deadline = Instant::now() + Duration::from_secs(10);
        loop {
            match TcpStream::connect(("127.0.0.1", engine.port)) {
                Ok(stream) => {
                    stream.set_read_timeout(Some(Duration::from_secs(10))).unwrap();
                    stream.set_nodelay(true).unwrap();
                    return Self {
                        reader: BufReader::new(stream.try_clone().unwrap()),
                        writer: stream,
                        next_id: 1,
                    };
                },
                Err(err) if Instant::now() < deadline => {
                    let _ = err;
                    std::thread::sleep(Duration::from_millis(20));
                },
                Err(err) => panic!("cannot connect to engine: {err}"),
            }
        }
    }

    /// Call one command and return its response envelope, skipping any
    /// notifications that arrive first.
    fn call(&mut self, method: &str, params: Value) -> Value {
        let id = self.next_id;
        self.next_id += 1;
        let request = json!({
            "jsonrpc": "2.0",
            "id": id,
            "method": method,
            "params": params,
        });
        writeln!(self.writer, "{request}").expect("write request");
        self.writer.flush().expect("flush request");
        loop {
            let line = self.read_line();
            let value: Value = serde_json::from_str(&line).expect("response json");
            if value.get("id").and_then(Value::as_u64) == Some(id) {
                return value;
            }
        }
    }

    fn read_line(&mut self) -> String {
        let mut line = String::new();
        let read = self.reader.read_line(&mut line).expect("read from engine");
        assert!(read > 0, "engine closed the connection");
        line
    }
}

fn ok(response: &Value) -> &Value {
    assert!(
        response.get("error").is_none(),
        "command failed: {}",
        response["error"]
    );
    &response["result"]
}

#[test]
fn hosted_engine_confines_file_commands_to_its_workspace() {
    let engine = start("confine");
    let mut client = Client::connect(&engine);

    let init = client.call("initialize", json!({}));
    let init = ok(&init);
    assert_eq!(init["initialized"]["server"], "wright");

    ok(&client.call("create_document", json!({"name": "bracket"})));
    ok(&client.call(
        "add_box",
        json!({"doc": 1, "name": "box", "center": [0, 0, 0], "size": [10, 10, 10]}),
    ));

    // Relative save: lands in the project, creates the directory, reports the
    // absolute path inside the workspace.
    let saved = client.call("save_document", json!({"doc": 1, "path": "models/part.wcad"}));
    let saved = ok(&saved);
    let saved_path = saved["document_saved"]["path"].as_str().expect("saved path");
    assert!(
        Path::new(saved_path).starts_with(engine.dir.canonicalize().unwrap()),
        "saved outside the workspace: {saved_path}"
    );
    assert!(engine.dir.join("models/part.wcad").is_file());

    // The same policy covers exports.
    ok(&client.call(
        "export_stl",
        json!({"doc": 1, "path": "exports/part.stl"}),
    ));
    assert!(engine.dir.join("exports/part.stl").is_file());

    // Relative open round-trips.
    ok(&client.call("open_document", json!({"path": "models/part.wcad"})));

    // Escapes are refused before any I/O happens.
    for path in ["../escape.wcad", "/tmp/wright-escape.wcad", "models/../../escape.wcad"] {
        let denied = client.call("save_document", json!({"doc": 1, "path": path}));
        let message = denied["error"]["message"].as_str().unwrap_or("");
        assert!(
            message.contains("workspace") || message.contains("absolute path"),
            "unexpected error for '{path}': {denied}"
        );
    }
    assert!(!engine.dir.parent().unwrap().join("escape.wcad").exists());
    assert!(!Path::new("/tmp/wright-escape.wcad").exists());
}

#[test]
fn a_hosted_engine_broadcasts_scene_changed_to_other_connections() {
    let engine = start("notify");

    // `initialize` is a full round-trip, so the second connection is
    // registered with the broadcaster before the mutation below.
    let mut writer = Client::connect(&engine);
    let mut watcher = Client::connect(&engine);
    ok(&writer.call("initialize", json!({})));
    ok(&watcher.call("initialize", json!({})));

    ok(&writer.call("create_document", json!({"name": "watched"})));

    let note: Value =
        serde_json::from_str(&watcher.read_line()).expect("scene_changed notification");
    assert_eq!(note["method"], "scene_changed");
    assert_eq!(note["params"]["doc"], 1);
}
