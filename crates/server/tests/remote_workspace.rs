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
    let root = engine.dir.canonicalize().unwrap();
    assert_eq!(init["initialized"]["workspace_root"], root.to_string_lossy().as_ref());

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
        assert!(
            message.contains(root.to_string_lossy().as_ref()),
            "path error for '{path}' should name the effective workspace root: {denied}"
        );
    }
    assert!(!engine.dir.parent().unwrap().join("escape.wcad").exists());
    assert!(!Path::new("/tmp/wright-escape.wcad").exists());
}

#[cfg(unix)]
fn scratch(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "wright-remote-extra-{}-{}-{name}",
        std::process::id(),
        free_port()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

#[cfg(unix)]
#[test]
fn hosted_engine_refuses_symlink_write_targets() {
    use std::os::unix::fs::symlink;

    let engine = start("links");
    std::fs::create_dir_all(&engine.dir).unwrap();
    let outside = scratch("links-outside");
    let mut client = Client::connect(&engine);
    ok(&client.call("initialize", json!({})));
    ok(&client.call("create_document", json!({"name": "links"})));
    ok(&client.call(
        "add_box",
        json!({"doc": 1, "name": "box", "center": [0, 0, 0], "size": [10, 10, 10]}),
    ));

    let victim = outside.join("victim.wcad");
    std::fs::write(&victim, b"original").unwrap();
    let created = outside.join("created-by-save.wcad");
    symlink(&created, engine.dir.join("dangling.wcad")).unwrap();
    symlink(&victim, engine.dir.join("alias.wcad")).unwrap();
    symlink(&outside, engine.dir.join("outdir")).unwrap();
    let created_stl = outside.join("created.stl");
    symlink(&created_stl, engine.dir.join("dangling.stl")).unwrap();

    for path in ["dangling.wcad", "alias.wcad", "outdir/new.wcad"] {
        let response = client.call("save_document", json!({"doc": 1, "path": path}));
        let message = response["error"]["message"].as_str().unwrap_or("");
        assert!(
            message.contains("workspace") || message.contains("symlink"),
            "unexpected error for '{path}': {response}"
        );
    }
    let response = client.call("export_stl", json!({"doc": 1, "path": "dangling.stl"}));
    assert!(response.get("error").is_some(), "export followed symlink: {response}");

    assert!(!created.exists(), "write followed a dangling symlink outside the workspace");
    assert!(!created_stl.exists(), "export followed a dangling symlink outside the workspace");
    assert_eq!(std::fs::read(&victim).unwrap(), b"original");
    assert!(!outside.join("new.wcad").exists());
    let _ = std::fs::remove_dir_all(&outside);
}

#[cfg(unix)]
#[test]
fn hosted_engine_validates_all_derived_drawing_sheet_paths_before_writing() {
    use std::os::unix::fs::symlink;

    let engine = start("sheets");
    std::fs::create_dir_all(&engine.dir).unwrap();
    let outside = scratch("sheets-outside");
    let mut client = Client::connect(&engine);
    ok(&client.call("initialize", json!({})));
    ok(&client.call("create_document", json!({"name": "sheets"})));
    ok(&client.call(
        "add_box",
        json!({"doc": 1, "name": "box", "center": [0, 0, 0], "size": [10, 10, 10]}),
    ));

    let victim = outside.join("victim.svg");
    std::fs::write(&victim, b"original").unwrap();
    symlink(&victim, engine.dir.join("sheet-2.svg")).unwrap();
    let response = client.call(
        "export_drawing",
        json!({
            "doc": 1,
            "path": "sheet.svg",
            "format": "svg",
            "sheets": [
                {"title": "one", "views": [{"view": "front"}]},
                {"title": "two", "views": [{"view": "top"}]}
            ]
        }),
    );
    assert!(response.get("error").is_some(), "derived link accepted: {response}");
    assert_eq!(std::fs::read(&victim).unwrap(), b"original");
    assert!(
        !engine.dir.join("sheet-1.svg").exists(),
        "sheet-1.svg was written before sheet-2.svg was validated"
    );

    // A dangling derived path is rejected before any output too (DXF).
    let dangling = outside.join("created-2.dxf");
    symlink(&dangling, engine.dir.join("sheet-2.dxf")).unwrap();
    let response = client.call(
        "export_drawing",
        json!({
            "doc": 1,
            "path": "sheet.dxf",
            "format": "dxf",
            "sheets": [
                {"title": "one", "views": [{"view": "front"}]},
                {"title": "two", "views": [{"view": "top"}]}
            ]
        }),
    );
    assert!(response.get("error").is_some(), "derived dangling link accepted: {response}");
    assert!(!dangling.exists());
    assert!(!engine.dir.join("sheet-1.dxf").exists());
    let _ = std::fs::remove_dir_all(&outside);
}

#[cfg(unix)]
fn session_key(path: &str) -> String {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for byte in path.bytes() {
        hash ^= u64::from(byte);
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{hash:016x}")
}

#[cfg(unix)]
#[test]
fn hosted_engine_does_not_follow_predictable_session_temp_symlinks() {
    use std::os::unix::fs::PermissionsExt;

    let base = scratch("session");
    let dir = base.join("project");
    std::fs::create_dir_all(&dir).unwrap();
    let dir = dir.canonicalize().unwrap();
    let sessions = base.join("sessions");
    std::fs::create_dir_all(&sessions).unwrap();
    std::fs::set_permissions(&sessions, std::fs::Permissions::from_mode(0o700)).unwrap();
    let sentinel = base.join("sentinel.txt");
    std::fs::write(&sentinel, b"original").unwrap();
    let key = session_key(&dir.to_string_lossy());
    let port = free_port();

    // The shell keeps its PID across exec, so the pre-placed predictable
    // `session-<hash>.tmp<PID>` link names the exact process that will run
    // the engine.
    let script = concat!(
        "mkdir -p \"$WRIGHT_SESSION_DIR\" && chmod 700 \"$WRIGHT_SESSION_DIR\" && ",
        "ln -s \"$SENTINEL\" \"$WRIGHT_SESSION_DIR/session-$KEY.tmp$$\" && ",
        "exec \"$WRIGHT_BIN\" --tcp \"$PORT\" --workspace \"$WORKSPACE\""
    );
    let child = Process::new("sh")
        .arg("-c")
        .arg(script)
        .env("WRIGHT_BIN", env!("CARGO_BIN_EXE_wright"))
        .env("WRIGHT_SESSION_DIR", &sessions)
        .env("SENTINEL", &sentinel)
        .env("KEY", &key)
        .env("PORT", port.to_string())
        .env("WORKSPACE", &dir)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .expect("spawn wright via shell");
    let engine = Engine { child, port, dir: dir.clone() };
    let mut client = Client::connect(&engine);
    ok(&client.call("initialize", json!({})));

    assert_eq!(
        std::fs::read(&sentinel).unwrap(),
        b"original",
        "session publication followed a predictable temp symlink"
    );
    let descriptor = sessions.join(format!("session-{key}.json"));
    let meta = std::fs::symlink_metadata(&descriptor).expect("published descriptor");
    assert!(!meta.file_type().is_symlink());
    let value: Value =
        serde_json::from_str(&std::fs::read_to_string(&descriptor).unwrap()).unwrap();
    assert_eq!(value["port"], port);
    let dir_mode = std::fs::symlink_metadata(&sessions).unwrap().permissions().mode() & 0o077;
    assert_eq!(dir_mode, 0, "session directory is not private");
    let _ = std::fs::remove_dir_all(&base);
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

#[test]
fn hostile_resource_inputs_return_errors_and_the_engine_keeps_serving() {
    let engine = start("limits");
    let mut client = Client::connect(&engine);
    ok(&client.call("initialize", json!({})));
    ok(&client.call("create_document", json!({"name": "limits"})));

    let nested = format!("{}1{}", "(".repeat(50_000), ")".repeat(50_000));
    let flat = format!("{}1", "1+".repeat(50_000));
    for expression in [nested, flat, "1e999".to_string()] {
        let response = client.call(
            "add_box",
            json!({
                "doc": 1,
                "name": "bad",
                "center": [0, 0, 0],
                "size": [expression, 1, 1],
            }),
        );
        assert!(response.get("error").is_some(), "accepted hostile expression: {response}");
    }

    for (method, params) in [
        (
            "add_sphere",
            json!({"doc": 1, "name": "big", "center": [0, 0, 0], "radius": 5, "segments": 100_000}),
        ),
        (
            "add_cylinder",
            json!({
                "doc": 1,
                "name": "big",
                "center": [0, 0, 0],
                "radius": 5,
                "height": 10,
                "segments": 100_000,
            }),
        ),
    ] {
        let response = client.call(method, params);
        assert!(response.get("error").is_some(), "accepted huge tessellation: {response}");
    }

    std::fs::create_dir_all(&engine.dir).unwrap();
    std::fs::write(engine.dir.join("bomb.3mf"), zip_with_huge_declared_entry()).unwrap();
    let response = client.call("import_mesh", json!({"doc": 1, "path": "bomb.3mf"}));
    let message = response["error"]["message"].as_str().unwrap_or("");
    assert!(message.contains("limit") || message.contains("uncompressed"), "unexpected: {response}");

    // The engine is still healthy after every hostile command.
    ok(&client.call(
        "add_box",
        json!({"doc": 1, "name": "good", "center": [0, 0, 0], "size": [10, 10, 10]}),
    ));
    let scene = client.call("get_scene", json!({"doc": 1}));
    let scene = ok(&scene);
    assert_eq!(scene["scene"]["entities"].as_array().unwrap().len(), 1);
}

#[test]
fn scene_projection_over_tcp_omits_meshes_and_hidden_operands() {
    let engine = start("projection");
    let mut client = Client::connect(&engine);
    ok(&client.call("initialize", json!({})));
    ok(&client.call("create_document", json!({"name": "projected"})));
    ok(&client.call(
        "add_box",
        json!({"doc": 1, "name": "a", "center": [0, 0, 5], "size": [10, 10, 10]}),
    ));
    ok(&client.call(
        "add_box",
        json!({"doc": 1, "name": "b", "center": [5, 0, 5], "size": [10, 10, 10]}),
    ));
    ok(&client.call(
        "boolean",
        json!({"doc": 1, "op": "union", "entities": [1, 2], "name": "fused"}),
    ));

    let projected = client.call(
        "get_scene",
        json!({"doc": 1, "include_meshes": false, "include_hidden": false}),
    );
    let projected = ok(&projected);
    let entities = projected["scene"]["entities"].as_array().unwrap();
    assert_eq!(entities.len(), 1, "hidden operands must be omitted");
    assert_eq!(entities[0]["id"], 3);
    assert!(entities[0].get("mesh").is_none(), "raw mesh must be omitted");
    assert!(entities[0].get("mesh_stats").is_some(), "mesh_stats must be present");
    assert!(entities[0]["mesh_stats"]["verts"].as_u64().unwrap() > 0);
    assert!(entities[0]["mesh_stats"]["tris"].as_u64().unwrap() > 0);
    assert!(entities[0]["mesh_stats"].get("local_bbox").is_some());

    let full = client.call("get_scene", json!({"doc": 1}));
    let full = ok(&full);
    let entities = full["scene"]["entities"].as_array().unwrap();
    assert_eq!(entities.len(), 3, "default scene keeps hidden operands");
    assert!(entities.iter().all(|e| e.get("mesh").is_some()));
    assert!(entities.iter().all(|e| e.get("mesh_stats").is_none()));
}

fn zip_with_huge_declared_entry() -> Vec<u8> {
    let name = b"3D/3dmodel.model";
    let data = b"<model/>";
    let mut out = Vec::new();
    out.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
    out.extend_from_slice(&20u16.to_le_bytes());
    out.extend_from_slice(&0x0800u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0x0021u16.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&(name.len() as u16).to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(name);
    out.extend_from_slice(data);
    let central_offset = out.len() as u32;

    out.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
    out.extend_from_slice(&20u16.to_le_bytes());
    out.extend_from_slice(&20u16.to_le_bytes());
    out.extend_from_slice(&0x0800u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0x0021u16.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&(data.len() as u32).to_le_bytes());
    out.extend_from_slice(&0x4000_0000u32.to_le_bytes());
    out.extend_from_slice(&(name.len() as u16).to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(&0u32.to_le_bytes());
    out.extend_from_slice(name);
    let central_size = out.len() as u32 - central_offset;

    out.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&central_size.to_le_bytes());
    out.extend_from_slice(&central_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out
}

#[test]
fn a_non_reading_tcp_client_cannot_exhaust_or_block_the_engine() {
    let engine = start("backpressure");
    let mut client = Client::connect(&engine);
    ok(&client.call("initialize", json!({})));
    ok(&client.call("create_document", json!({"name": "slow"})));
    ok(&client.call(
        "add_sphere",
        json!({"doc": 1, "name": "ball", "center": [0, 0, 0], "radius": 10, "segments": 150}),
    ));

    let mut slow = TcpStream::connect(("127.0.0.1", engine.port)).unwrap();
    slow.set_nodelay(true).unwrap();
    let request = r#"{"jsonrpc":"2.0","id":1,"method":"get_scene","params":{"doc":1}}"#;
    let mut batch = String::new();
    for _ in 0..100 {
        batch.push_str(request);
        batch.push('\n');
    }
    slow.write_all(batch.as_bytes()).unwrap();
    slow.flush().unwrap();

    // Let the server start writing responses into the stalled connection.
    std::thread::sleep(Duration::from_millis(200));

    // Another connection still gets prompt service (the bounded queue and
    // blocking send only stall the non-reading connection).
    let response = client.call(
        "add_box",
        json!({"doc": 1, "name": "ok", "center": [0, 0, 0], "size": [5, 5, 5]}),
    );
    assert!(response.get("error").is_none(), "engine blocked by slow client: {response}");
    let scene = client.call("get_scene", json!({"doc": 1}));
    let scene = ok(&scene);
    assert_eq!(scene["scene"]["entities"].as_array().unwrap().len(), 2);
    drop(slow);
}

#[test]
fn scene_revisions_and_deltas_travel_over_the_wire() {
    let engine = start("deltas");
    let mut client = Client::connect(&engine);
    ok(&client.call("create_document", json!({"name": "deltas"})));
    ok(&client.call(
        "add_box",
        json!({"doc": 1, "name": "a", "center": [0, 0, 5], "size": [10, 10, 10]}),
    ));
    let full = client.call("get_scene", json!({"doc": 1}));
    let scene = &ok(&full)["scene"];
    let revision = scene["revision"].as_u64().expect("scene revision");
    assert_eq!(revision, 1);
    assert!(scene.get("delta").is_none());
    assert!(scene.get("removed").is_none());
    assert_eq!(scene["entities"].as_array().unwrap().len(), 1);

    ok(&client.call(
        "add_box",
        json!({"doc": 1, "name": "b", "center": [20, 0, 5], "size": [10, 10, 10]}),
    ));
    let delta = client.call("get_scene", json!({"doc": 1, "since": revision}));
    let scene = &ok(&delta)["scene"];
    assert_eq!(scene["revision"], revision + 1);
    assert_eq!(scene["delta"], true);
    assert!(scene.get("removed").is_none());
    let entities = scene["entities"].as_array().unwrap();
    assert_eq!(entities.len(), 1, "only the added entity is transferred");
    assert_eq!(entities[0]["name"], "b");

    let stale = client.call("get_scene", json!({"doc": 1, "since": 9999}));
    let scene = &ok(&stale)["scene"];
    assert!(scene.get("delta").is_none(), "stale since falls back to full");
    assert_eq!(scene["entities"].as_array().unwrap().len(), 2);
}
