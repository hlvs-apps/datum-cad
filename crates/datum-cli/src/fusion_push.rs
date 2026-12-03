//! `datum fusion-push`: run a `datum export --target fusion` export in cloud Fusion over the
//! Fusion MCP server, and optionally save the result into a Fusion project.
//!
//! The export's scripts are written for `MCP.ExecuteTypeScript`. An agent has to retype every
//! byte of a script it sends, which caps a call at ~30 KB (`DATUM_FUSION_CALL_BYTES`) and
//! makes an assembly with many frozen bodies impractical to run by hand. This command sends the
//! files itself: the frozen-data and stage scripts in the order the main script's header
//! lists, then the main script, each as one `invoke_fusion` call (a long call is collected with
//! `fusion_call_result`). A script that reports `ok: false` stops the run (`E0925`); one whose
//! build fails the scripts' datum check — a part or an occurrence that is not what datum
//! builds (docs/targets/FUSION.md §12) — is `E0926`. Each passing part check is printed.
//! `--only <part>` builds and saves only those parts of a documents export.
//!
//! Transport: MCP Streamable HTTP (JSON-RPC over POST; a reply is JSON or an SSE stream).
//! Authentication: a bearer token for the Fusion MCP server's resource, from
//! `DATUM_FUSION_TOKEN` (an MCP client's Autodesk login for that server); when it expires
//! mid-run, `DATUM_FUSION_TOKEN_CMD` (a shell command printing a fresh one) is asked again. The server URL is
//! `DATUM_FUSION_MCP_URL`, default Autodesk's.
//!
//! With `--project <name>` the built document is saved as `--name` (default: the export's
//! design name) into the root folder of the project of that name in the active hub; the
//! project is created when the hub has none of that name.

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::Duration;

use serde_json::{json, Value};

const DEFAULT_URL: &str = "https://developer.api.autodesk.com/da/v3/mcp/fusion";
const PROTOCOL: &str = "2025-06-18";

/// What a script's error starts with when its build does not match datum's geometry.
const CHECK_MARK: &str = "datum check: ";

/// What a refusal starts with when the target folder holds a document datum did not make
/// under a name the push would save (`E0928`).
const FOREIGN_MARK: &str = "name taken: ";

/// The script that lists which of `names` a document in folder `folder` already has that is
/// NOT a datum document (its design carries no `datum` / `export` or `datum` / `parameters`
/// attribute, the stamps every datum build script writes): each such file is opened
/// invisibly, read and closed. `adsk.result` = `{ ok, foreign: [names] }`.
fn foreign_script(folder: &str, names: &[String]) -> String {
    let list: Vec<String> = names.iter().map(|n| js_str(n)).collect();
    format!(
        "function run() {{ const app = adsk.core.Application.get(); const f = \
         app.data.findFolderById({folder}); if (!f) throw new Error('no folder'); const want: \
         string[] = [{names}]; const foreign: string[] = []; for (let i = 0; i < \
         f.dataFiles.count; i++) {{ const file = f.dataFiles.item(i); if (want.indexOf(file.name) \
         < 0) continue; let datum = false; const doc = app.documents.open(file, false); if (doc) \
         {{ const d = doc.products.itemByProductType('DesignProductType') as adsk.fusion.Design; \
         if (d && (d.attributes.itemByName('datum', 'export') || d.attributes.itemByName('datum', \
         'parameters'))) datum = true; doc.close(false); }} if (!datum && foreign.indexOf(file.name) \
         < 0) foreign.push(file.name); }} adsk.result = JSON.stringify({{ ok: true, foreign }}); }} \
         run();",
        folder = js_str(folder),
        names = list.join(", ")
    )
}

/// Refuse (`E0928`) when folder `folder` holds a non-datum document named like one of
/// `names` (LANGUAGE.md §7.5: a part name never replaces a document datum did not make).
fn refuse_foreign(mcp: &mut Mcp, session: &str, folder: &str, names: &[String]) -> Result<(), PushError> {
    if names.is_empty() {
        return Ok(());
    }
    let res = small(
        mcp,
        session,
        "could not read the target folder",
        &foreign_script(folder, names),
    )?;
    let foreign: Vec<String> = res
        .get("foreign")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_str).map(str::to_string).collect())
        .unwrap_or_default();
    if foreign.is_empty() {
        return Ok(());
    }
    Err(PushError(format!(
        "{FOREIGN_MARK}the target folder already holds {} not made by datum: {} — datum never \
         saves over a document it did not make; rename or move {} in Fusion (or push into \
         another folder)",
        if foreign.len() == 1 { "a document" } else { "documents" },
        foreign.iter().map(|n| format!("`{n}`")).collect::<Vec<_>>().join(", "),
        if foreign.len() == 1 { "it" } else { "them" }
    )))
}

/// One line per part check a script's reply reports (`result.checks`): the measured values
/// next to datum's.
fn print_checks(reply: &Value) {
    if let Some(jo) = reply.pointer("/result/joint_origins") {
        let origin: Vec<&str> = jo
            .get("origin")
            .and_then(Value::as_array)
            .map(|a| a.iter().filter_map(Value::as_str).collect())
            .unwrap_or_default();
        let (c, p) = (
            jo.get("circle").and_then(Value::as_u64).unwrap_or(0),
            jo.get("plane").and_then(Value::as_u64).unwrap_or(0),
        );
        if c + p > 0 || !origin.is_empty() {
            println!(
                "joint origins: {c} on a circular edge, {p} on a planar face, {} on the component \
                 origin{}",
                origin.len(),
                if origin.is_empty() {
                    String::new()
                } else {
                    format!(" (no matching geometry: {})", origin.join(", "))
                }
            );
        }
    }
    let Some(checks) = reply.pointer("/result/checks").and_then(Value::as_array) else {
        return;
    };
    for c in checks {
        let g = |k: &str| c.get(k).cloned().unwrap_or(Value::Null);
        let d = |k: &str| c.pointer(&format!("/datum/{k}")).cloned().unwrap_or(Value::Null);
        println!(
            "check `{}`: OK — {} solid(s) in {} bod(ies) (datum {}), volume {} mm³ (datum {}), \
             area {} mm² (datum {}), box {} .. {} mm (datum {} .. {})",
            c.get("part").and_then(Value::as_str).unwrap_or("?"),
            g("solids"),
            g("bodies"),
            d("solids"),
            g("volume_mm3"),
            d("volume_mm3"),
            g("area_mm2"),
            d("area_mm2"),
            g("min"),
            g("max"),
            d("min"),
            d("max"),
        );
    }
}

/// `datum fusion-push`'s arguments.
pub struct PushArgs<'a> {
    /// The main script `<design>.fusion.ts`.
    pub script: &'a Path,
    /// An engine session to reuse (else one is started and stopped at the end).
    pub session: Option<&'a str>,
    /// Save into this project (created if missing) of the active hub.
    pub project: Option<&'a str>,
    /// The saved document's name.
    pub name: Option<&'a str>,
    /// Keep a session this command started running.
    pub keep_session: bool,
    /// Resume: skip the scripts before this one (1-based, in run order) — they ran in the
    /// session's active document already. For a documents export: the first PART to build
    /// (the earlier ones are saved in `--folder` already).
    pub start_at: usize,
    /// A documents export: save into this folder (an id) instead of a new one.
    pub folder: Option<&'a str>,
    /// A documents export: only these parts (none: every part and the assembly).
    pub only: &'a [String],
    /// A documents export: save a part whose datum check fails and go on (E0926 at the end).
    pub keep_going: bool,
    /// A documents export saved in `folder`: only its parameter checks, from `start_at`.
    pub checks_only: bool,
}

/// A push failure: one line, printed as `[E0925] Error: …`.
struct PushError(String);

impl<T: std::fmt::Display> From<T> for PushError {
    fn from(e: T) -> Self {
        PushError(e.to_string())
    }
}

pub fn run(args: &PushArgs<'_>) -> ExitCode {
    match push(args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(PushError(m)) => {
            // A build that ran but does not match datum's own geometry (the scripts' `datum
            // check`, docs/targets/FUSION.md §12) is its own code: the export is wrong, not
            // the transport.
            let code = if m.contains(CHECK_MARK) {
                "E0926"
            } else if m.contains(FOREIGN_MARK) {
                "E0928"
            } else {
                "E0925"
            };
            eprintln!("[{code}] Error: fusion-push: {m}");
            ExitCode::FAILURE
        }
    }
}

/// The scripts to run, in order: the data scripts the main script's header lists, then it.
fn run_order(script: &Path) -> Result<Vec<PathBuf>, PushError> {
    let text = std::fs::read_to_string(script)
        .map_err(|e| PushError(format!("cannot read `{}`: {e}", script.display())))?;
    let first = text.lines().next().unwrap_or("");
    if !first.starts_with("// datum export ") {
        return Err(PushError(format!(
            "`{}` is no `datum export --target fusion` script (its first line is not the \
             `// datum export` mark)",
            script.display()
        )));
    }
    let dir = script.parent().unwrap_or(Path::new("."));
    let mut out = Vec::new();
    let mut in_list = false;
    for line in text.lines() {
        if !line.starts_with("//") {
            break;
        }
        if line.contains("scripts FIRST, in this order") {
            in_list = true;
            continue;
        }
        if in_list {
            // `//   12. <file>`
            let rest = line.trim_start_matches('/').trim();
            match rest.split_once(". ") {
                Some((n, file)) if n.chars().all(|c| c.is_ascii_digit()) && !n.is_empty() => {
                    out.push(dir.join(file.trim()));
                }
                // A range `a–b. <stem>.data-01.ts … <stem>.data-NN.ts`: every number.
                Some((n, files)) if n.contains('–') => {
                    let (a, b) = n.split_once('–').unwrap_or(("", ""));
                    let (Ok(a), Ok(b)) = (a.parse::<usize>(), b.parse::<usize>()) else {
                        in_list = false;
                        continue;
                    };
                    let first = files.split(" … ").next().unwrap_or("").trim();
                    let Some((stem, _)) = first.rsplit_once('-') else {
                        in_list = false;
                        continue;
                    };
                    for k in 1..=(b + 1).saturating_sub(a) {
                        out.push(dir.join(format!("{stem}-{k:02}.ts")));
                    }
                }
                _ => in_list = false,
            }
        }
    }
    out.push(script.to_path_buf());
    for p in &out {
        if !p.is_file() {
            return Err(PushError(format!(
                "`{}` (listed in the main script's run order) does not exist",
                p.display()
            )));
        }
    }
    Ok(out)
}

/// A minimal MCP Streamable-HTTP client.
struct Mcp {
    agent: ureq::Agent,
    url: String,
    token: String,
    session: Option<String>,
    next_id: u64,
}

impl Mcp {
    fn connect() -> Result<Mcp, PushError> {
        let token = std::env::var("DATUM_FUSION_TOKEN").map_err(|_| {
            PushError(
                "no Autodesk login: set `DATUM_FUSION_TOKEN` to a bearer token for the Fusion \
                 MCP server (an MCP client's login for it)"
                    .into(),
            )
        })?;
        let url = std::env::var("DATUM_FUSION_MCP_URL").unwrap_or_else(|_| DEFAULT_URL.into());
        let agent: ureq::Agent = ureq::Agent::config_builder()
            .timeout_global(Some(Duration::from_secs(900)))
            .http_status_as_error(false)
            .build()
            .into();
        let mut mcp = Mcp {
            agent,
            url,
            token,
            session: None,
            next_id: 1,
        };
        mcp.request(
            "initialize",
            json!({
                "protocolVersion": PROTOCOL,
                "capabilities": {},
                "clientInfo": { "name": "datum", "version": env!("CARGO_PKG_VERSION") },
            }),
        )?;
        mcp.post(&json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }), None)?;
        Ok(mcp)
    }

    /// POST one JSON-RPC message; for a request (`id`), its response message. A refused login
    /// (HTTP 401) with `DATUM_FUSION_TOKEN_CMD` set runs that command for a fresh token and
    /// sends again — waiting (20 s steps, up to 15 minutes) while it still prints the old one.
    fn post(&mut self, msg: &Value, id: Option<u64>) -> Result<Option<Value>, PushError> {
        let mut waited = 0;
        loop {
            match self.post_once(msg, id) {
                Err(PushError(m)) if m.contains("refused the login (HTTP 401)") => {
                    let Ok(cmd) = std::env::var("DATUM_FUSION_TOKEN_CMD") else {
                        return Err(PushError(m));
                    };
                    let fresh = std::process::Command::new("sh")
                        .arg("-c")
                        .arg(&cmd)
                        .output()
                        .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
                        .unwrap_or_default();
                    if !fresh.is_empty() && fresh != self.token {
                        eprintln!("note: the login expired; took a fresh token");
                        self.token = fresh;
                        continue;
                    }
                    if waited >= 45 {
                        return Err(PushError(m));
                    }
                    if waited == 0 {
                        eprintln!("note: the login expired; waiting for a fresh token …");
                    }
                    waited += 1;
                    std::thread::sleep(Duration::from_secs(20));
                }
                other => return other,
            }
        }
    }

    fn post_once(&mut self, msg: &Value, id: Option<u64>) -> Result<Option<Value>, PushError> {
        let mut req = self
            .agent
            .post(&self.url)
            .header("Authorization", &format!("Bearer {}", self.token))
            .header("Content-Type", "application/json")
            .header("Accept", "application/json, text/event-stream")
            .header("MCP-Protocol-Version", PROTOCOL);
        if let Some(s) = &self.session {
            req = req.header("Mcp-Session-Id", s);
        }
        let mut resp = req.send(msg.to_string())?;
        let status = resp.status().as_u16();
        if let Some(s) = resp.headers().get("mcp-session-id").and_then(|v| v.to_str().ok()) {
            self.session = Some(s.to_string());
        }
        let ctype = resp
            .headers()
            .get("content-type")
            .and_then(|v| v.to_str().ok())
            .unwrap_or("")
            .to_string();
        let body = resp
            .body_mut()
            .with_config()
            .limit(256 * 1024 * 1024)
            .read_to_string()?;
        if status == 401 || status == 403 {
            return Err(PushError(format!(
                "the Fusion MCP server refused the login (HTTP {status}): `DATUM_FUSION_TOKEN` \
                 is missing, expired or for another server"
            )));
        }
        if !(200..300).contains(&status) {
            return Err(PushError(format!(
                "the Fusion MCP server answered HTTP {status}: {}",
                body.chars().take(400).collect::<String>()
            )));
        }
        let Some(id) = id else { return Ok(None) };
        let messages: Vec<Value> = if ctype.starts_with("text/event-stream") {
            // SSE: each event's `data:` lines joined.
            let mut out = Vec::new();
            let mut data = String::new();
            for line in body.lines().chain(std::iter::once("")) {
                if let Some(d) = line.strip_prefix("data:") {
                    if !data.is_empty() {
                        data.push('\n');
                    }
                    data.push_str(d.strip_prefix(' ').unwrap_or(d));
                } else if line.is_empty() && !data.is_empty() {
                    if let Ok(v) = serde_json::from_str::<Value>(&data) {
                        out.push(v);
                    }
                    data.clear();
                }
            }
            out
        } else {
            vec![serde_json::from_str::<Value>(&body)?]
        };
        let found = messages
            .into_iter()
            .find(|m| m.get("id").and_then(Value::as_u64) == Some(id))
            .ok_or_else(|| PushError(format!("no reply to request {id} from the server")))?;
        if let Some(e) = found.get("error") {
            return Err(PushError(format!("the server refused the request: {e}")));
        }
        Ok(Some(found.get("result").cloned().unwrap_or(Value::Null)))
    }

    fn request(&mut self, method: &str, params: Value) -> Result<Value, PushError> {
        let id = self.next_id;
        self.next_id += 1;
        let msg = json!({ "jsonrpc": "2.0", "id": id, "method": method, "params": params });
        Ok(self.post(&msg, Some(id))?.unwrap_or(Value::Null))
    }

    /// Call a tool; its structured content (else its first text content parsed as JSON, else
    /// that text as a string). A tool error is an `Err`.
    fn tool(&mut self, name: &str, args: Value) -> Result<Value, PushError> {
        let r = self.request("tools/call", json!({ "name": name, "arguments": args }))?;
        let text: String = r
            .get("content")
            .and_then(Value::as_array)
            .map(|c| {
                c.iter()
                    .filter_map(|x| x.get("text").and_then(Value::as_str))
                    .collect::<Vec<_>>()
                    .join("\n")
            })
            .unwrap_or_default();
        if r.get("isError").and_then(Value::as_bool) == Some(true) {
            return Err(PushError(format!(
                "`{name}` failed: {}",
                text.chars().take(2000).collect::<String>()
            )));
        }
        if let Some(s) = r.get("structuredContent").filter(|s| !s.is_null()) {
            return Ok(s.clone());
        }
        Ok(serde_json::from_str(&text).unwrap_or(Value::String(text)))
    }
}

/// Start (or reuse) an engine session; its id.
fn start(mcp: &mut Mcp) -> Result<String, PushError> {
    loop {
        let r = mcp.tool("start_fusion", json!({ "toolMode": "Execute" }))?;
        if let Some(id) = r.get("engine_session_id").and_then(Value::as_str) {
            return Ok(id.to_string());
        }
        let queued = r.pointer("/queuedStart/status").and_then(Value::as_str);
        if queued == Some("queued") {
            eprintln!("note: Fusion start queued, waiting …");
            std::thread::sleep(Duration::from_secs(15));
            continue;
        }
        return Err(PushError(format!("start_fusion returned no session: {r}")));
    }
}

/// Run one inline script in the session: the parsed `MCP.ExecuteTypeScript` reply.
fn execute(mcp: &mut Mcp, session: &str, code: &str) -> Result<Value, PushError> {
    // Sent `async`: the reply is a call id at once, collected in waits of at most 40 s — no
    // connection is held open for a long build (a dropped one loses only a wait, which is
    // retried: the result stays readable for 20 minutes).
    let mut r = mcp.tool(
        "invoke_fusion",
        json!({
            "engine_session_id": session,
            "tool": "MCP.ExecuteTypeScript",
            "arguments": { "code": code },
            "async": true,
        }),
    )?;
    let mut retries = 0;
    let t0 = std::time::Instant::now();
    while r.get("status").and_then(Value::as_str) == Some("working") {
        // Fusion ends a call after 300 s and the engine with it: a call this old is stuck.
        if t0.elapsed() > Duration::from_secs(STUCK_SECS) {
            return Err(PushError(format!("{STUCK}: the call ran over {STUCK_SECS} s")));
        }
        let call = r
            .get("callId")
            .and_then(Value::as_str)
            .ok_or_else(|| PushError(format!("a `working` reply without a callId: {r}")))?
            .to_string();
        match mcp.tool(
            "fusion_call_result",
            json!({ "callId": call, "engine_session_id": session, "waitSeconds": 40 }),
        ) {
            Ok(next) => {
                r = next;
                retries = 0;
            }
            Err(PushError(m)) if retries < 5 && !m.contains("failed:") => {
                retries += 1;
                eprintln!("note: waiting for call {call} again after: {m}");
                std::thread::sleep(Duration::from_secs(5));
            }
            Err(PushError(m)) => return Err(PushError(format!("{STUCK}: {m}"))),
        }
    }
    Ok(r)
}

/// What a call error starts with when the engine is stuck or gone (a fresh session may do).
const STUCK: &str = "the Fusion session is stuck";
/// How long one call may run before the session counts as stuck.
const STUCK_SECS: u64 = 240;

/// The script reply's failure, if it reports one.
fn script_failure(r: &Value) -> Option<String> {
    if r.get("ok").and_then(Value::as_bool) == Some(false) {
        let e = r.get("error").map(|e| e.to_string()).unwrap_or_default();
        return Some(format!("{e} {}", r.get("logs").map(|l| l.to_string()).unwrap_or_default()));
    }
    if let Some(res) = r.get("result") {
        if res.get("ok").and_then(Value::as_bool) == Some(false) {
            return Some(res.to_string());
        }
    }
    None
}

/// A JavaScript string literal.
fn js_str(s: &str) -> String {
    Value::String(s.to_string()).to_string()
}

/// Run `order`'s scripts from the `start_at`-th (1-based) on, `subst` replaced in each; the
/// last script's reply.
fn run_scripts(
    mcp: &mut Mcp,
    session: &str,
    order: &[PathBuf],
    start_at: usize,
    subst: Option<(&str, &str)>,
) -> Result<Value, PushError> {
    let n = order.len();
    if start_at > n {
        return Err(PushError(format!(
            "--start-at {start_at} is past the last of the {n} scripts"
        )));
    }
    let mut last = Value::Null;
    for (k, path) in order.iter().enumerate() {
        if k + 1 < start_at {
            continue;
        }
        let mut code = std::fs::read_to_string(path)?;
        if let Some((from, to)) = subst {
            code = code.replace(from, to);
        }
        let name = path.file_name().and_then(|n| n.to_str()).unwrap_or("?");
        let t = std::time::Instant::now();
        let r = execute(mcp, session, &code)?;
        if let Some(f) = script_failure(&r) {
            return Err(PushError(format!(
                "`{name}` failed in Fusion: {}",
                f.chars().take(4000).collect::<String>()
            )));
        }
        println!(
            "ran {}/{n} {name} ({} KB, {:.1} s)",
            k + 1,
            code.len() / 1024,
            t.elapsed().as_secs_f64()
        );
        last = r;
    }
    Ok(last)
}

/// Run a short inline script; its parsed `adsk.result`.
fn small(mcp: &mut Mcp, session: &str, what: &str, code: &str) -> Result<Value, PushError> {
    let r = execute(mcp, session, code)?;
    if let Some(f) = script_failure(&r) {
        return Err(PushError(format!("{what}: {f}")));
    }
    Ok(r.get("result").cloned().unwrap_or(Value::Null))
}

/// The root folder of project `project` of the active hub (created when missing).
fn project_folder(mcp: &mut Mcp, session: &str, project: &str) -> Result<String, PushError> {
    let code = format!(
        "function run() {{ const app = adsk.core.Application.get(); const hub = \
         app.data.activeHub; const ps = hub.dataProjects; let p: any = null; for (let i = 0; i \
         < ps.count; i++) {{ if (ps.item(i).name === {name}) p = ps.item(i); }} const created = \
         !p; if (!p) p = ps.add({name}); adsk.result = JSON.stringify({{ ok: !!p, hub: hub.name, \
         folder: p ? p.rootFolder.id : null, created }}); }} run();",
        name = js_str(project)
    );
    let res = small(mcp, session, "could not find or create the project", &code)?;
    let folder = res
        .get("folder")
        .and_then(Value::as_str)
        .ok_or_else(|| PushError(format!("the project has no root folder: {res}")))?
        .to_string();
    println!(
        "project `{project}` in hub `{}`{}",
        res.get("hub").and_then(Value::as_str).unwrap_or("?"),
        if res.get("created").and_then(Value::as_bool) == Some(true) {
            " (created)"
        } else {
            ""
        }
    );
    Ok(folder)
}

/// A NEW folder `name` (else `name 2`, `name 3`, …) in folder `parent`; its id and name.
fn new_folder(
    mcp: &mut Mcp,
    session: &str,
    parent: &str,
    name: &str,
) -> Result<(String, String), PushError> {
    let code = format!(
        "function run() {{ const app = adsk.core.Application.get(); const p = \
         app.data.findFolderById({parent}); if (!p) throw new Error('no folder'); const taken: \
         any = Object.create(null); for (let i = 0; i < p.dataFolders.count; i++) \
         taken[p.dataFolders.item(i).name] = true; let n = {name}; for (let k = 2; taken[n]; \
         k++) n = {name} + ' ' + k; const f = p.dataFolders.add(n); adsk.result = \
         JSON.stringify({{ ok: !!f, id: f ? f.id : null, name: n }}); }} run();",
        parent = js_str(parent),
        name = js_str(name)
    );
    let res = small(mcp, session, "could not create the folder", &code)?;
    let id = res.get("id").and_then(Value::as_str);
    let n = res.get("name").and_then(Value::as_str);
    match (id, n) {
        (Some(id), Some(n)) => Ok((id.to_string(), n.to_string())),
        _ => Err(PushError(format!("no folder created: {res}"))),
    }
}

/// Close the frozen-data library document (unsaved) when the export has one.
fn close_library(mcp: &mut Mcp, session: &str, has: bool) -> Result<(), PushError> {
    if !has {
        return Ok(());
    }
    small(
        mcp,
        session,
        "could not close the library document",
        "function run() { const ds = adsk.core.Application.get().documents; let n = 0; \
         for (let i = ds.count - 1; i >= 0; i--) { const d = ds.item(i); const p: any = \
         d.products.itemByProductType('DesignProductType'); if (p && \
         p.attributes.itemByName('datum', 'library')) { d.close(false); n++; } } \
         adsk.result = JSON.stringify({ ok: true, closed: n }); } run();",
    )?;
    Ok(())
}

/// Close every open document stamped `datum` / `attr` (unsaved changes dropped).
fn close_marked(mcp: &mut Mcp, session: &str, attr: &str) -> Result<(), PushError> {
    small(
        mcp,
        session,
        "could not close a document",
        &format!(
            "function run() {{ const ds = adsk.core.Application.get().documents; let n = 0; for \
             (let i = ds.count - 1; i >= 0; i--) {{ const d = ds.item(i); const p: any = \
             d.products.itemByProductType('DesignProductType'); if (p && \
             p.attributes.itemByName('datum', {a})) {{ d.close(false); n++; }} }} adsk.result = \
             JSON.stringify({{ ok: true, closed: n }}); }} run();",
            a = js_str(attr)
        ),
    )?;
    Ok(())
}

/// Save the active document as `name` into `folder`.
fn save_as(mcp: &mut Mcp, session: &str, name: &str, folder: &str) -> Result<Value, PushError> {
    mcp.tool(
        "invoke_fusion",
        json!({
            "engine_session_id": session,
            "tool": "MCP.Documents",
            "arguments": { "mode": "saveAs", "name": name, "targetFolderUrn": folder },
        }),
    )
}

/// The library scripts, parts (`name`, main script), assembly scripts and motion checks a
/// DOCUMENTS export's main script lists (`//   LIBRARY <k>: <file>`, `//   PART <name>:
/// <file>`, `//   ASSEMBLY <k>: <file>`, `//   MOTION <k>: <file>`), or `None`.
type Documents = (Vec<PathBuf>, Vec<(String, PathBuf)>, Vec<PathBuf>, Vec<PathBuf>);

/// The PARAMETERS script (`//   PARAMETERS: <file>`) and the parameter-check steps
/// (`//   PCHECK <k> <what> <step>: <file>`) a DOCUMENTS export's main script lists.
struct Shared {
    parameters: Option<PathBuf>,
    checks: Vec<(String, PathBuf)>,
}

fn shared(script: &Path) -> Result<Shared, PushError> {
    let text = std::fs::read_to_string(script)?;
    let dir = script.parent().unwrap_or(Path::new("."));
    let mut out = Shared {
        parameters: None,
        checks: Vec::new(),
    };
    // The check steps are listed in the PARAMETERS script's header (or the main one's).
    let read = |text: &str, out: &mut Shared| {
        for l in text.lines().take_while(|l| l.starts_with("//")) {
            let r = l.trim_start_matches('/').trim();
            if let Some(file) = r.strip_prefix("PARAMETERS: ") {
                out.parameters = Some(dir.join(file.trim()));
            } else if let Some(r) = r.strip_prefix("PCHECK ") {
                if let Some((what, file)) = r.rsplit_once(": ") {
                    out.checks.push((what.to_string(), dir.join(file.trim())));
                }
            }
        }
    };
    read(&text, &mut out);
    if let Some(p) = out.parameters.clone() {
        if let Ok(t) = std::fs::read_to_string(&p) {
            read(&t, &mut out);
        }
    }
    for p in out.parameters.iter().chain(out.checks.iter().map(|(_, p)| p)) {
        if !p.is_file() {
            return Err(PushError(format!("`{}` (listed) does not exist", p.display())));
        }
    }
    Ok(out)
}

/// Run the parameter-check steps (`shared.checks`) on the saved documents: each script with
/// the folder and the document names put in; a part whose derived parameter has not caught
/// up with the saved PARAMETERS document yet (`datum: reference not updated`) is tried again
/// after a pause. Prints every step's result; the first failure ends the run.
fn run_checks(
    mcp: &mut Mcp,
    session: &str,
    checks: &[(String, PathBuf)],
    marks: &[(&str, &str)],
    start_at: usize,
) -> Result<(), PushError> {
    let n = checks.len();
    let mut missed: Vec<String> = Vec::new();
    for (k, (what, path)) in checks.iter().enumerate() {
        if k + 1 < start_at {
            continue;
        }
        let mut code = std::fs::read_to_string(path)?;
        for (from, to) in marks {
            code = code.replace(from, to);
        }
        let t = std::time::Instant::now();
        let mut tries = 0;
        let r = loop {
            let r = execute(mcp, session, &code)?;
            match script_failure(&r) {
                Some(f) if f.contains("reference not updated") && tries < 12 => {
                    tries += 1;
                    std::thread::sleep(Duration::from_secs(10));
                }
                Some(f) => {
                    return Err(PushError(format!(
                        "parameter check {what} failed in Fusion: {}",
                        f.chars().take(4000).collect::<String>()
                    )))
                }
                None => break r,
            }
        };
        println!(
            "check {}/{n} {what} ({:.1} s{}): {}",
            k + 1,
            t.elapsed().as_secs_f64(),
            if tries > 0 {
                format!(", {tries} retries")
            } else {
                String::new()
            },
            r.get("result").unwrap_or(&Value::Null)
        );
        print_checks(&r);
        if r.pointer("/result/followed").and_then(Value::as_bool) == Some(false) {
            missed.push(what.clone());
        }
    }
    if missed.is_empty() {
        Ok(())
    } else {
        Err(PushError(format!(
            "{CHECK_MARK}{} parameter-check step(s) did not follow datum (every step ran, the \
             documents are back at the exported values): {}",
            missed.len(),
            missed.join("; ")
        )))
    }
}

fn documents(script: &Path) -> Result<Option<Documents>, PushError> {
    let text = std::fs::read_to_string(script)?;
    if !text.lines().any(|l| l.starts_with("// DOCUMENTS:")) {
        return Ok(None);
    }
    let dir = script.parent().unwrap_or(Path::new("."));
    let (mut lib, mut parts, mut asm, mut motion) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for l in text.lines().take_while(|l| l.starts_with("//")) {
        let r = l.trim_start_matches('/').trim();
        if let Some(r) = r.strip_prefix("LIBRARY ") {
            if let Some((_, file)) = r.split_once(": ") {
                lib.push(dir.join(file.trim()));
            }
        } else if let Some(r) = r.strip_prefix("PART ") {
            if let Some((name, file)) = r.rsplit_once(": ") {
                parts.push((name.to_string(), dir.join(file.trim())));
            }
        } else if let Some(r) = r.strip_prefix("ASSEMBLY ") {
            if let Some((_, file)) = r.split_once(": ") {
                asm.push(dir.join(file.trim()));
            }
        } else if let Some(r) = r.strip_prefix("MOTION ") {
            if let Some((_, file)) = r.split_once(": ") {
                motion.push(dir.join(file.trim()));
            }
        }
    }
    for p in lib.iter().chain(parts.iter().map(|(_, p)| p)).chain(&asm).chain(&motion) {
        if !p.is_file() {
            return Err(PushError(format!("`{}` (listed) does not exist", p.display())));
        }
    }
    Ok(Some((lib, parts, asm, motion)))
}

fn push(args: &PushArgs<'_>) -> Result<(), PushError> {
    let docs = documents(args.script)?;
    let order = if docs.is_none() {
        run_order(args.script)?
    } else {
        Vec::new()
    };
    if docs.is_none() && !args.only.is_empty() {
        return Err(PushError(
            "--only selects parts of a documents export (`datum export --documents`)".into(),
        ));
    }
    if let Some((_, parts, _, _)) = &docs {
        if let Some(bad) = args.only.iter().find(|o| !parts.iter().any(|(n, _)| n == *o)) {
            let names: Vec<&str> = parts.iter().map(|(n, _)| n.as_str()).collect();
            return Err(PushError(format!(
                "--only `{bad}` is no part of this export (its parts: {})",
                names.join(", ")
            )));
        }
    }
    if docs.is_some() && args.project.is_none() && args.folder.is_none() {
        return Err(PushError(
            "a documents export saves every part: pass --project (or --folder)".into(),
        ));
    }
    let design = args
        .script
        .file_name()
        .and_then(|n| n.to_str())
        .and_then(|n| n.strip_suffix(".fusion.ts"))
        .unwrap_or("design")
        .to_string();
    let mut mcp = Mcp::connect()?;
    let started = args.session.is_none();
    let mut session = match args.session {
        Some(s) => s.to_string(),
        None => start(&mut mcp)?,
    };
    println!("fusion session {session}");
    let result = (|| -> Result<(), PushError> {
        let doc = args.name.unwrap_or(&design).to_string();
        if args.checks_only {
            let (Some(folder), Some(_)) = (args.folder, &docs) else {
                return Err(PushError(
                    "--checks-only needs a documents export and its --folder".into(),
                ));
            };
            let shared = shared(args.script)?;
            let params_doc = format!("{doc} parameters");
            return run_checks(
                &mut mcp,
                &session,
                &shared.checks,
                &[
                    (datum_param::targets::fusion::documents::FOLDER_MARK, folder),
                    (
                        datum_param::targets::fusion::documents::PARAMETERS_DOC_MARK,
                        params_doc.as_str(),
                    ),
                    (datum_param::targets::fusion::documents::ASSEMBLY_DOC_MARK, doc.as_str()),
                ],
                args.start_at,
            );
        }
        if let Some((lib, parts, asm, motion)) = &docs {
            // Every part in its own document, saved into one new folder; then the assembly.
            let folder = match (args.folder, args.project) {
                (Some(f), _) => f.to_string(),
                (None, Some(project)) => {
                    let root = project_folder(&mut mcp, &session, project)?;
                    let (id, name) = new_folder(&mut mcp, &session, &root, &doc)?;
                    println!("folder `{name}` ({id})");
                    id
                }
                (None, None) => unreachable!("checked above"),
            };
            // An existing folder (`--folder`): no name this push saves may be a document
            // datum did not make (E0928). A new folder is empty.
            if args.folder.is_some() {
                let shared = shared(args.script)?;
                let mut names: Vec<String> = parts
                    .iter()
                    .filter(|(n, _)| args.only.is_empty() || args.only.contains(n))
                    .map(|(n, _)| n.clone())
                    .collect();
                if args.only.is_empty() {
                    names.push(doc.clone());
                    if shared.parameters.is_some() {
                        names.push(format!("{doc} parameters"));
                    }
                }
                refuse_foreign(&mut mcp, &session, &folder, &names)?;
            }
            // The frozen-data library first: one document the part scripts read, open until
            // the end (unsaved).
            if !lib.is_empty() {
                run_scripts(&mut mcp, &session, lib, 1, None)?;
                println!("library: {} script(s)", lib.len());
            }
            // The PARAMETERS document every part derives its free parameters from: saved
            // first, open while the parts build (FUSION.md §13.6).
            let shared = shared(args.script)?;
            let params_doc = format!("{doc} parameters");
            let run_parameters = |mcp: &mut Mcp, session: &str| -> Result<(), PushError> {
                if let Some(p) = &shared.parameters {
                    let r = run_scripts(mcp, session, std::slice::from_ref(p), 1, None)?;
                    println!("parameters: {}", r.get("result").unwrap_or(&Value::Null));
                }
                Ok(())
            };
            if shared.parameters.is_some() && args.start_at <= 1 && args.only.is_empty() {
                run_parameters(&mut mcp, &session)?;
                save_as(&mut mcp, &session, &params_doc, &folder)?;
                println!("saved `{params_doc}`");
            } else if shared.parameters.is_some() {
                // Resuming: open the saved one again.
                small(
                    &mut mcp,
                    &session,
                    "could not open the parameters document",
                    &format!(
                        "function run() {{ const app = adsk.core.Application.get(); const f = \
                         app.data.findFolderById({folder}); if (!f) throw new Error('no folder'); \
                         let file: any = null; for (let i = 0; i < f.dataFiles.count; i++) if \
                         (f.dataFiles.item(i).name === {name}) file = f.dataFiles.item(i); if \
                         (!file) throw new Error('no parameters document'); \
                         app.documents.open(file, true); adsk.result = JSON.stringify({{ ok: true \
                         }}); }} run();",
                        folder = js_str(&folder),
                        name = js_str(&params_doc)
                    ),
                )?;
                println!("opened `{params_doc}`");
            }
            let n = parts.len();
            let mut failed: Vec<String> = Vec::new();
            let failures = |failed: &[String]| {
                if failed.is_empty() {
                    Ok(())
                } else {
                    Err(PushError(format!(
                        "{CHECK_MARK}{} part(s) do not match datum's geometry (saved anyway, \
                         --keep-going): {}",
                        failed.len(),
                        failed.join(", ")
                    )))
                }
            };
            for (k, (name, main)) in parts.iter().enumerate() {
                if k + 1 < args.start_at || !(args.only.is_empty() || args.only.contains(name)) {
                    continue;
                }
                println!("part {}/{n} `{name}`", k + 1);
                let order = run_order(main)?;
                let built = match run_scripts(&mut mcp, &session, &order, 1, None) {
                    // `--keep-going`: a part that is built but not datum's geometry is saved
                    // anyway (the assembly needs every document) and named at the end.
                    Err(PushError(m)) if args.keep_going && m.contains(CHECK_MARK) => {
                        eprintln!("[E0926] Error: fusion-push: part `{name}`: {m}");
                        failed.push(name.clone());
                        Value::Null
                    }
                    // A session this command started that got stuck (a call over the
                    // engine's limit, a lost engine) is replaced ONCE per part: a fresh one,
                    // the library again, the part from its first script.
                    Err(PushError(m)) if started && m.contains(STUCK) => {
                        eprintln!("note: {m} — restarting it for part `{name}`");
                        let _ = mcp.tool("stop_fusion", json!({ "engine_session_id": session }));
                        session = start(&mut mcp)?;
                        println!("fusion session {session}");
                        if !lib.is_empty() {
                            run_scripts(&mut mcp, &session, lib, 1, None)?;
                        }
                        if shared.parameters.is_some() {
                            return Err(PushError(format!(
                                "{m} — part `{name}`: restart with --session and --start-at \
                                 (the parameters document is saved)"
                            )));
                        }
                        run_scripts(&mut mcp, &session, &order, 1, None)?
                    }
                    r => r?,
                };
                print_checks(&built);
                save_as(&mut mcp, &session, name, &folder)?;
                small(
                    &mut mcp,
                    &session,
                    "could not close the part document",
                    "function run() { adsk.core.Application.get().activeDocument.close(false); \
                     adsk.result = JSON.stringify({ ok: true }); } run();",
                )?;
                println!("saved part `{name}`");
            }
            // The parameters document closes before the assembly (a document whose references
            // are updated later reads it from its saved version).
            close_marked(&mut mcp, &session, "parameters")?;
            if !args.only.is_empty() {
                close_library(&mut mcp, &session, !lib.is_empty())?;
                println!("--only: the assembly is not built");
                return failures(&failed);
            }
            let last = run_scripts(
                &mut mcp,
                &session,
                asm,
                1,
                Some((
                    datum_param::targets::fusion::documents::FOLDER_MARK,
                    folder.as_str(),
                )),
            )?;
            println!("assembly: {}", last.get("result").unwrap_or(&Value::Null));
            // The motion checks: the mechanism moved by its driving joints, every occurrence
            // against datum's solve there; each sets the joints back (the document is saved
            // at the exported pose).
            for (k, m) in motion.iter().enumerate() {
                let r = run_scripts(&mut mcp, &session, std::slice::from_ref(m), 1, None)?;
                println!(
                    "motion {}/{}: {}",
                    k + 1,
                    motion.len(),
                    r.get("result").unwrap_or(&Value::Null)
                );
            }
            let saved = save_as(&mut mcp, &session, &doc, &folder)?;
            println!("saved `{doc}`: {saved}");
            close_library(&mut mcp, &session, !lib.is_empty())?;
            failures(&failed)?;
            // The parameter checks, on the saved documents: each parameter changed in the
            // parameters document, the parts and the assembly updated and checked, set back.
            if !shared.checks.is_empty() {
                small(
                    &mut mcp,
                    &session,
                    "could not close the assembly",
                    "function run() { adsk.core.Application.get().activeDocument.close(false); \
                     adsk.result = JSON.stringify({ ok: true }); } run();",
                )?;
                run_checks(
                    &mut mcp,
                    &session,
                    &shared.checks,
                    &[
                        (datum_param::targets::fusion::documents::FOLDER_MARK, folder.as_str()),
                        (
                            datum_param::targets::fusion::documents::PARAMETERS_DOC_MARK,
                            params_doc.as_str(),
                        ),
                        (datum_param::targets::fusion::documents::ASSEMBLY_DOC_MARK, doc.as_str()),
                    ],
                    1,
                )?;
            }
            return Ok(());
        }
        let last = run_scripts(&mut mcp, &session, &order, args.start_at, None)?;
        print_checks(&last);
        if let Some(res) = last.get("result") {
            let summary = json!({
                "parameters": res.get("params").and_then(Value::as_array).map(Vec::len),
                "bodies": res.get("bodies").and_then(Value::as_array).map(Vec::len),
            });
            println!("built: {summary}");
        }
        if let Some(project) = args.project {
            let folder = project_folder(&mut mcp, &session, project)?;
            refuse_foreign(&mut mcp, &session, &folder, std::slice::from_ref(&doc))?;
            let saved = save_as(&mut mcp, &session, &doc, &folder)?;
            println!("saved `{doc}`: {saved}");
        }
        Ok(())
    })();
    if started && !args.keep_session {
        if let Err(PushError(m)) = mcp.tool("stop_fusion", json!({ "engine_session_id": session }))
        {
            eprintln!("warning: could not stop the Fusion session {session}: {m}");
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_run_order_is_the_header_list_then_the_main_script() {
        let dir = tempfile::tempdir().unwrap();
        let main = dir.path().join("m.fusion.ts");
        std::fs::write(
            &main,
            "// datum export m.fusion 0123\n// Model: m\n// SPLIT …: Run these data scripts \
             FIRST, in this order, …:\n//   1. m.fusion.data-01.ts\n//   2. \
             m.fusion.data-02.ts\n// then this one\nfunction run() {}\n",
        )
        .unwrap();
        for f in ["m.fusion.data-01.ts", "m.fusion.data-02.ts"] {
            std::fs::write(dir.path().join(f), "// datum export m.fusion 0123\n").unwrap();
        }
        let names: Vec<String> = run_order(&main)
            .ok()
            .unwrap()
            .iter()
            .map(|p| p.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert_eq!(
            names,
            ["m.fusion.data-01.ts", "m.fusion.data-02.ts", "m.fusion.ts"]
        );
    }

    #[test]
    fn the_parameters_document_and_the_checks_are_read_from_the_header() {
        let dir = tempfile::tempdir().unwrap();
        let main = dir.path().join("m.fusion.ts");
        std::fs::write(
            &main,
            "// datum export m.fusion 0123\n// DOCUMENTS: …\n//   PARAMETERS: \
             m.fusion.parameters.ts\n//   PART a: m.a.fusion.ts\n//   PCHECK 1 c.tb=4mm set: \
             m.fusion.pcheck-01-01.ts\n//   PCHECK 1 c.tb=4mm part a: \
             m.fusion.pcheck-01-02.ts\nfunction run() {}\n",
        )
        .unwrap();
        for f in ["m.fusion.parameters.ts", "m.fusion.pcheck-01-01.ts", "m.fusion.pcheck-01-02.ts"] {
            std::fs::write(dir.path().join(f), "// datum export m.fusion 0123\n").unwrap();
        }
        let s = shared(&main).ok().unwrap();
        assert_eq!(
            s.parameters.unwrap().file_name().unwrap(),
            "m.fusion.parameters.ts"
        );
        let checks: Vec<&str> = s.checks.iter().map(|(w, _)| w.as_str()).collect();
        assert_eq!(checks, ["1 c.tb=4mm set", "1 c.tb=4mm part a"]);
        std::fs::remove_file(dir.path().join("m.fusion.pcheck-01-02.ts")).unwrap();
        assert!(shared(&main).is_err(), "a listed script that is missing is refused");
    }

    #[test]
    fn a_range_lists_every_numbered_script() {
        let dir = tempfile::tempdir().unwrap();
        let main = dir.path().join("m.fusion.ts");
        std::fs::write(
            &main,
            "// datum export m.fusion 0123\n// SPLIT …: Run these scripts FIRST, in this order, \
             …:\n//   1–2. m.fusion.data-01.ts … m.fusion.data-02.ts\n//   3–3. \
             m.fusion.stage-01.ts … m.fusion.stage-01.ts\nfunction run() {}\n",
        )
        .unwrap();
        for f in ["m.fusion.data-01.ts", "m.fusion.data-02.ts", "m.fusion.stage-01.ts"] {
            std::fs::write(dir.path().join(f), "// datum export m.fusion 0123\n").unwrap();
        }
        let names: Vec<String> = run_order(&main)
            .ok()
            .unwrap()
            .iter()
            .map(|p| p.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert_eq!(
            names,
            [
                "m.fusion.data-01.ts",
                "m.fusion.data-02.ts",
                "m.fusion.stage-01.ts",
                "m.fusion.ts"
            ]
        );
    }

    #[test]
    fn the_foreign_name_check_reads_only_the_named_files_and_the_datum_stamps() {
        let s = super::foreign_script("urn:f", &["3-BS-A-2001_Kopf".to_string(), "a'b".to_string()]);
        assert!(s.contains("findFolderById(\"urn:f\")"), "{s}");
        assert!(s.contains("[\"3-BS-A-2001_Kopf\", \"a'b\"]"), "{s}");
        assert!(s.contains("itemByName('datum', 'export')"));
        assert!(s.contains("itemByName('datum', 'parameters')"));
        assert!(s.contains("doc.close(false)"));
    }

    #[test]
    fn a_file_that_is_no_export_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("x.fusion.ts");
        std::fs::write(&p, "function run() {}\n").unwrap();
        assert!(run_order(&p).is_err());
    }
}
