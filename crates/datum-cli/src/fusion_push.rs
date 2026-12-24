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
//! project is created when the hub has none of that name. With `--tree <root>` a documents
//! export goes into a folder TREE under that folder of the project's root, each document into
//! the folder the export's `[tree]` rules give it, moved there when it lies elsewhere
//! (docs/targets/FUSION.md §15).

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::rc::Rc;
use std::time::Duration;

use datum_param::targets::fusion::sync::{LEFTOVER_FN, WORK_FN};
use serde_json::{json, Value};

mod desktop;
mod files;
mod scan_cache;

use files::Files;

const DEFAULT_URL: &str = "https://developer.api.autodesk.com/da/v3/mcp/fusion";
const PROTOCOL: &str = "2025-06-18";

/// What a script's error starts with when its build does not match datum's geometry.
const CHECK_MARK: &str = "datum check: ";

/// What a refusal starts with when the target folder holds a document datum did not make
/// under a name the push would save (`E0928`).
const FOREIGN_MARK: &str = "name taken: ";

/// What a refusal of an update into an existing folder starts with (`E0929`): a datum document
/// there was edited in Fusion, or the folder's datum documents are ambiguous.
const SYNC_MARK: &str = datum_param::targets::fusion::sync::UNSAVED_MARK;

/// What an expired login starts with (`E0930`).
const LOGIN_MARK: &str = "login expired: ";

/// A tree push: a document the folder rules place nowhere (`E0951`).
const NOFOLDER_MARK: &str = "no folder: ";

/// A tree push of an export made without folder rules (`E0952`).
const NOTREE_MARK: &str = "no folder rules: ";

/// A tree push: the tree is ambiguous or a name would lie twice in a folder (`E0953`).
const TREE_CONFLICT_MARK: &str = "tree conflict: ";

/// `--hub`: no hub of that name (`E0955`).
const NOHUB_MARK: &str = "no hub: ";

/// `--hub`: the hub has no project of that name — never created there (`E0956`).
const NOPROJECT_MARK: &str = "no project: ";

/// The script that lists which of `names` a document in folder `folder` already has that is
/// NOT a datum document (its design carries no `datum` / `export` or `datum` / `parameters`
/// attribute, the stamps every datum build script writes): each such file is opened
/// invisibly, read and closed — a copy already open in the session is read as it is and left
/// open (closing it would discard its unsaved changes). `adsk.result` = `{ ok, foreign: [names] }`.
fn foreign_script(folder: &str, names: &[String]) -> String {
    let list: Vec<String> = names.iter().map(|n| js_str(n)).collect();
    format!(
        "function run() {{ const app = adsk.core.Application.get(); const f = \
         app.data.findFolderById({folder}); if (!f) throw new Error('no folder'); const want: \
         string[] = [{names}]; const foreign: string[] = []; for (let i = 0; i < \
         f.dataFiles.count; i++) {{ const file = f.dataFiles.item(i); if (want.indexOf(file.name) \
         < 0) continue; let datum = false; let open: any = null; for (let k = 0; k < \
         app.documents.count; k++) {{ const x = app.documents.item(k); if (x.dataFile && \
         x.dataFile.id === file.id) open = x; }} const doc = open || app.documents.open(file, \
         false); if (doc) {{ const d = doc.products.itemByProductType('DesignProductType') as \
         adsk.fusion.Design; if (d && (d.attributes.itemByName('datum', 'export') || \
         d.attributes.itemByName('datum', 'parameters'))) datum = true; if (!open) \
         doc.close(false); }} if (!datum && foreign.indexOf(file.name) < 0) \
         foreign.push(file.name); }} adsk.result = JSON.stringify({{ ok: true, foreign }}); }} \
         run();",
        folder = js_str(folder),
        names = list.join(", ")
    )
}

/// Wait `secs` seconds between two tries (no wait in unit tests: they test the loops, not the
/// clock).
fn pause(secs: u64) {
    #[cfg(not(test))]
    std::thread::sleep(Duration::from_secs(secs));
    #[cfg(test)]
    let _ = secs;
}

/// Refuse (`E0928`) when folder `folder` holds a non-datum document named like one of
/// `names` (LANGUAGE.md §7.5: a part name never replaces a document datum did not make).
fn refuse_foreign(
    mcp: &mut Mcp,
    session: &str,
    folder: &str,
    names: &[String],
) -> Result<(), PushError> {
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
        .map(|a| {
            a.iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default();
    if foreign.is_empty() {
        return Ok(());
    }
    Err(PushError(format!(
        "{FOREIGN_MARK}the target folder already holds {} not made by datum: {} — datum never \
         saves over a document it did not make; rename or move {} in Fusion (or push into \
         another folder)",
        if foreign.len() == 1 {
            "a document"
        } else {
            "documents"
        },
        foreign
            .iter()
            .map(|n| format!("`{n}`"))
            .collect::<Vec<_>>()
            .join(", "),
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
        let d = |k: &str| {
            c.pointer(&format!("/datum/{k}"))
                .cloned()
                .unwrap_or(Value::Null)
        };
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
    /// A documents export: update the existing folder of this name in `project`'s root.
    pub into: Option<&'a str>,
    /// Update a datum document edited in Fusion anyway (rebuilt).
    pub force: bool,
    /// Update into an existing folder: only print the plan.
    pub dry_run: bool,
    /// A documents export: place every document into the folder TREE under this folder of
    /// `project`'s root (made when missing), by the export's `[tree]` rules (FUSION.md §15).
    pub tree: Option<&'a str>,
    /// Find `project` in the hub of this name (never created there) instead of the active hub.
    pub hub: Option<&'a str>,
    /// `--printed-threads`: the export must carry the printed thread geometry (else Fusion's
    /// ISO thread features) — checked against the main script's `// threads:` line.
    pub printed_threads: bool,
    /// `--local`: through the Fusion running on this machine, not a cloud engine.
    pub local: bool,
}

/// A push failure: one line, printed as `[E0925] Error: …`.
struct PushError(String);

impl<T: std::fmt::Display> From<T> for PushError {
    fn from(e: T) -> Self {
        PushError(e.to_string())
    }
}

pub fn run(args: &PushArgs<'_>) -> ExitCode {
    let files = Rc::new(Files::default());
    if let Err(msg) = check_threads(args, &files) {
        eprintln!("error: fusion-push: {msg}");
        return ExitCode::from(2);
    }
    let start = std::time::Instant::now();
    let result = push(args, &files);
    eprintln!(
        "fusion-push elapsed: {:.1} s",
        start.elapsed().as_secs_f64()
    );
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(PushError(m)) => {
            // A build that ran but does not match datum's own geometry (the scripts' `datum
            // check`, docs/targets/FUSION.md §12) is its own code: the export is wrong, not
            // the transport.
            let code = if m.contains(LOGIN_MARK) {
                "E0930"
            } else if m.contains(CHECK_MARK) {
                "E0926"
            } else if m.contains(FOREIGN_MARK) {
                "E0928"
            } else if m.contains(SYNC_MARK) {
                "E0929"
            } else if m.contains(NOFOLDER_MARK) {
                "E0951"
            } else if m.contains(NOTREE_MARK) {
                "E0952"
            } else if m.contains(TREE_CONFLICT_MARK) {
                "E0953"
            } else if m.contains(NOHUB_MARK) {
                "E0955"
            } else if m.contains(NOPROJECT_MARK) {
                "E0956"
            } else {
                "E0925"
            };
            eprintln!("[{code}] Error: fusion-push: {m}");
            ExitCode::FAILURE
        }
    }
}

/// `--printed-threads` against the export: the main script's header line `// threads: iso` /
/// `// threads: printed` (written when the design has a printed thread) must say what the flag
/// says. An export without the line (no printed thread) is the same either way. `Err`: the
/// refusal (a usage error, exit 2); an unreadable script is left to the push to report.
fn check_threads(args: &PushArgs<'_>, files: &Files) -> Result<(), String> {
    use datum_param::targets::fusion::THREADS_LINE;
    let Ok(text) = files.text(args.script) else {
        return Ok(());
    };
    let Some(mode) = text
        .lines()
        .take_while(|l| l.starts_with("//"))
        .find_map(|l| l.strip_prefix(THREADS_LINE))
    else {
        return Ok(());
    };
    let printed = mode.trim().starts_with("printed");
    match (printed, args.printed_threads) {
        (true, false) => Err(format!(
            "`{}` was exported with `--printed-threads` (its threads are the printed helix \
             solids): push it with `--printed-threads`, or export again without it for \
             Fusion's ISO thread features",
            args.script.display()
        )),
        (false, true) => Err(format!(
            "`{}` carries Fusion's ISO thread features, not the printed threads: export it \
             again with `datum export --target fusion --printed-threads`, or push it without \
             `--printed-threads`",
            args.script.display()
        )),
        _ => Ok(()),
    }
}

/// The scripts to run, in order: the data scripts the main script's header lists, then it.
fn run_order(files: &Files, script: &Path) -> Result<Vec<PathBuf>, PushError> {
    let text = files.text(script)?;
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
                Some((n, range)) if n.contains('–') => {
                    let (a, b) = n.split_once('–').unwrap_or(("", ""));
                    let (Ok(a), Ok(b)) = (a.parse::<usize>(), b.parse::<usize>()) else {
                        in_list = false;
                        continue;
                    };
                    let first = range.split(" … ").next().unwrap_or("").trim();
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
    files.read(&out)?;
    Ok(out)
}

/// A minimal MCP Streamable-HTTP client.
struct Mcp {
    agent: ureq::Agent,
    url: String,
    token: String,
    session: Option<String>,
    next_id: u64,
    /// `--local`: the server of a Fusion on this machine ([`desktop`]).
    desktop: bool,
}

impl Mcp {
    fn connect(desktop: bool) -> Result<Mcp, PushError> {
        let (token, url) = if desktop {
            let url = std::env::var("DATUM_FUSION_LOCAL_URL");
            (
                String::new(),
                url.unwrap_or_else(|_| desktop::DEFAULT_URL.into()),
            )
        } else {
            let token = std::env::var("DATUM_FUSION_TOKEN").map_err(|_| {
                PushError(
                    "no Autodesk login: set `DATUM_FUSION_TOKEN` to a bearer token for the \
                     Fusion MCP server (an MCP client's login for it), or push through a Fusion \
                     running on this machine with `--local`"
                        .into(),
                )
            })?;
            let url = std::env::var("DATUM_FUSION_MCP_URL");
            (token, url.unwrap_or_else(|_| DEFAULT_URL.into()))
        };
        Mcp::open(desktop, url, token)
    }

    fn open(desktop: bool, url: String, token: String) -> Result<Mcp, PushError> {
        let mut config = ureq::Agent::config_builder()
            .timeout_global(Some(Duration::from_secs(900)))
            .http_status_as_error(false);
        if desktop {
            // Fusion closes a connection after 5 requests: a reused one would drop a call.
            config = config.max_idle_connections(0);
        }
        let agent: ureq::Agent = config.build().into();
        let mut mcp = Mcp {
            agent,
            url,
            token,
            session: None,
            next_id: 1,
            desktop,
        };
        let hello = mcp.request(
            "initialize",
            json!({
                "protocolVersion": PROTOCOL,
                "capabilities": {},
                "clientInfo": { "name": "datum", "version": env!("CARGO_PKG_VERSION") },
            }),
        );
        if let (true, Err(PushError(m))) = (desktop, &hello) {
            return Err(PushError(format!(
                "no Fusion answers at {}: {m} — start Fusion and turn on Preferences → General → \
                 API → Fusion MCP Server",
                mcp.url
            )));
        }
        hello?;
        mcp.post(
            &json!({ "jsonrpc": "2.0", "method": "notifications/initialized" }),
            None,
        )?;
        if desktop {
            desktop::check_server(&mut mcp)?;
        }
        Ok(mcp)
    }

    /// POST one JSON-RPC message; for a request (`id`), its response message. A refused login
    /// (HTTP 401) with `DATUM_FUSION_TOKEN_CMD` set runs that command for a fresh token and
    /// sends again — waiting (20 s steps, up to 15 minutes) while it still prints the old one,
    /// and at most [`MAX_FRESH_TOKENS`] fresh tokens for one message ([`relogin`]).
    fn post(&mut self, msg: &Value, id: Option<u64>) -> Result<Option<Value>, PushError> {
        let (mut waited, mut taken) = (0u32, 0u32);
        loop {
            match self.post_once(msg, id) {
                Err(PushError(m)) if m.contains("refused the login (HTTP 401)") => {
                    let fresh = std::env::var("DATUM_FUSION_TOKEN_CMD").ok().map(|cmd| {
                        std::process::Command::new("sh")
                            .arg("-c")
                            .arg(&cmd)
                            .output()
                            .map(|o| String::from_utf8_lossy(&o.stdout).trim().to_string())
                            .unwrap_or_default()
                    });
                    match relogin(&m, fresh.as_deref(), &self.token, taken, waited) {
                        Relogin::Take(t) => {
                            eprintln!("note: the login expired; took a fresh token");
                            self.token = t;
                            taken += 1;
                        }
                        Relogin::Wait => {
                            if waited == 0 {
                                eprintln!("note: the login expired; waiting for a fresh token …");
                            }
                            waited += 1;
                            pause(TOKEN_WAIT_SECS);
                        }
                        Relogin::Fail(e) => return Err(PushError(e)),
                    }
                }
                other => return other,
            }
        }
    }

    fn post_once(&mut self, msg: &Value, id: Option<u64>) -> Result<Option<Value>, PushError> {
        let mut req = self
            .agent
            .post(&self.url)
            .header("Content-Type", "application/json")
            .header("Accept", "application/json, text/event-stream")
            .header("MCP-Protocol-Version", PROTOCOL);
        if !self.desktop {
            req = req.header("Authorization", &format!("Bearer {}", self.token));
        }
        if let Some(s) = &self.session {
            req = req.header("Mcp-Session-Id", s);
        }
        let mut resp = req.send(msg.to_string())?;
        let status = resp.status().as_u16();
        if let Some(s) = resp
            .headers()
            .get("mcp-session-id")
            .and_then(|v| v.to_str().ok())
        {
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

    /// Which server's documents it reads: a desktop Fusion's are the same whatever port its
    /// server took (it is not always the default one).
    fn files_of(&self) -> &str {
        if self.desktop {
            desktop::DEFAULT_URL
        } else {
            &self.url
        }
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

/// How many fresh tokens one refused message takes before the login counts as lost (`E0930`):
/// a token command that keeps printing new tokens the server refuses never loops.
const MAX_FRESH_TOKENS: u32 = 3;
/// How many [`TOKEN_WAIT_SECS`] waits for a fresh token (15 minutes).
const MAX_TOKEN_WAITS: u32 = 45;
const TOKEN_WAIT_SECS: u64 = 20;

/// What to do after the server refused the login (HTTP 401).
#[derive(Debug, PartialEq)]
enum Relogin {
    /// Send again with this fresh token.
    Take(String),
    /// Wait for the token command to print a fresh one.
    Wait,
    /// Give up: the `E0930` message.
    Fail(String),
}

/// The next step after the refusal `m`: `fresh` is what `DATUM_FUSION_TOKEN_CMD` printed
/// (`None`: it is not set), `token` the one refused, `taken` the fresh tokens this message took
/// already, `waited` the waits done.
fn relogin(m: &str, fresh: Option<&str>, token: &str, taken: u32, waited: u32) -> Relogin {
    let Some(fresh) = fresh else {
        return Relogin::Fail(format!(
            "{LOGIN_MARK}{m} — log in to the Fusion MCP server again (an MCP client's call to it \
             refreshes the login), set `DATUM_FUSION_TOKEN` to the fresh token (or \
             `DATUM_FUSION_TOKEN_CMD` to a command printing it) and run the same command again: \
             an update into the folder goes on where it stopped"
        ));
    };
    if !fresh.is_empty() && fresh != token {
        if taken >= MAX_FRESH_TOKENS {
            return Relogin::Fail(format!(
                "{LOGIN_MARK}{m} — the server refused {taken} fresh tokens of \
                 `DATUM_FUSION_TOKEN_CMD` in a row (a token for another server?): log in to the \
                 Fusion MCP server again and run the same command again"
            ));
        }
        return Relogin::Take(fresh.to_string());
    }
    if waited >= MAX_TOKEN_WAITS {
        return Relogin::Fail(format!(
            "{LOGIN_MARK}{m} — `DATUM_FUSION_TOKEN_CMD` printed no fresh token in 15 minutes: log \
             in to the Fusion MCP server again and run the same command again"
        ));
    }
    Relogin::Wait
}

/// How many [`QUEUED_WAIT_SECS`] waits for a queued engine start (15 minutes).
const MAX_QUEUED_WAITS: u32 = 60;
const QUEUED_WAIT_SECS: u64 = 15;

/// Start (or reuse) an engine session; its id.
fn start(mcp: &mut Mcp) -> Result<String, PushError> {
    if mcp.desktop {
        return Ok(desktop::SESSION.into());
    }
    start_with(|| mcp.tool("start_fusion", json!({ "toolMode": "Execute" })))
}

/// [`start`] with `call` the `start_fusion` call: a queued start is waited for, at most 15
/// minutes (`E0925` then).
fn start_with(mut call: impl FnMut() -> Result<Value, PushError>) -> Result<String, PushError> {
    let mut waits = 0u32;
    loop {
        let r = call()?;
        if let Some(id) = r.get("engine_session_id").and_then(Value::as_str) {
            return Ok(id.to_string());
        }
        let queued = r.pointer("/queuedStart/status").and_then(Value::as_str);
        if queued == Some("queued") {
            if waits >= MAX_QUEUED_WAITS {
                return Err(PushError(
                    "the Fusion engine start is still queued after 15 minutes (no engine became \
                     free) — run the same command again later"
                        .into(),
                ));
            }
            if waits == 0 {
                eprintln!("note: Fusion start queued, waiting (at most 15 minutes) …");
            }
            waits += 1;
            pause(QUEUED_WAIT_SECS);
            continue;
        }
        return Err(PushError(format!("start_fusion returned no session: {r}")));
    }
}

/// Run one inline script in the session: the parsed `MCP.ExecuteTypeScript` reply.
fn execute(mcp: &mut Mcp, session: &str, code: &str) -> Result<Value, PushError> {
    if mcp.desktop {
        return desktop::execute(mcp, code);
    }
    // Sent `async`: the reply is a call id at once, collected in waits of at most 15 s — no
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
            return Err(PushError(format!(
                "{STUCK}: the call ran over {STUCK_SECS} s"
            )));
        }
        let call = r
            .get("callId")
            .and_then(Value::as_str)
            .ok_or_else(|| PushError(format!("a `working` reply without a callId: {r}")))?
            .to_string();
        match mcp.tool(
            "fusion_call_result",
            json!({ "callId": call, "engine_session_id": session, "waitSeconds": 15 }),
        ) {
            Ok(next) => {
                r = next;
                retries = 0;
            }
            Err(PushError(m)) if retries < 5 && !m.contains("failed:") => {
                retries += 1;
                eprintln!("note: waiting for call {call} again after: {m}");
                pause(1);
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
        return Some(format!(
            "{e} {}",
            r.get("logs").map(|l| l.to_string()).unwrap_or_default()
        ));
    }
    if let Some(res) = r.get("result") {
        if res.get("ok").and_then(Value::as_bool) == Some(false) {
            return Some(res.to_string());
        }
    }
    None
}

/// A JavaScript string literal (in `"`s).
fn js_str(s: &str) -> String {
    js_quoted(s, '"')
}

/// `s` as a JavaScript string literal in `quote`s: the quote and `\` escaped, every control
/// character (the newlines too) and the line terminators U+2028 / U+2029 as `\uXXXX` — a name
/// put into a script ends neither its string nor its line.
fn js_quoted(s: &str, quote: char) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    out.push(quote);
    for c in s.chars() {
        match c {
            '\\' => out.push_str("\\\\"),
            c if c == quote => {
                out.push('\\');
                out.push(c);
            }
            c if (c as u32) < 0x20 || c == '\u{2028}' || c == '\u{2029}' => {
                out.push_str(&format!("\\u{:04x}", c as u32));
            }
            c => out.push(c),
        }
    }
    out.push(quote);
    out
}

/// `code` with every placeholder of `marks` — written as a string literal of its own,
/// `'<mark>'`, `"<mark>"` or, as the minifier writes some, `` `<mark>` `` — replaced by its value
/// as a COMPLETE escaped literal in `'` or `"` (a document named `O'Brien` neither ends the string nor injects code). One pass: a
/// value is never searched for another placeholder. A placeholder anywhere else is an error
/// (the script was not written by this datum).
fn fill_literals(code: &str, marks: &[(&str, &str)]) -> Result<String, String> {
    let lits: Vec<(String, String)> = marks
        .iter()
        .flat_map(|(m, v)| {
            [('\'', '\''), ('"', '"'), ('`', '"')]
                .into_iter()
                .map(move |(q, to)| (format!("{q}{m}{q}"), js_quoted(v, to)))
        })
        .collect();
    let mut out = String::with_capacity(code.len());
    let mut rest = code;
    'scan: while let Some(c) = rest.chars().next() {
        if matches!(c, '\'' | '"' | '`') {
            for (lit, value) in &lits {
                if let Some(r) = rest.strip_prefix(lit.as_str()) {
                    out.push_str(value);
                    rest = r;
                    continue 'scan;
                }
            }
        }
        if let Some((m, _)) = marks.iter().find(|(m, _)| rest.starts_with(m)) {
            return Err(format!(
                "its placeholder `{m}` is not a string literal of its own — re-export with this \
                 datum"
            ));
        }
        out.push(c);
        rest = &rest[c.len_utf8()..];
    }
    Ok(out)
}

/// Run `order`'s scripts from the `start_at`-th (1-based) on, `subst` replaced in each; the
/// last script's reply.
fn run_scripts(
    mcp: &mut Mcp,
    session: &str,
    files: &Files,
    order: &[PathBuf],
    start_at: usize,
    subst: &[(&str, &str)],
) -> Result<Value, PushError> {
    run_guarded(mcp, session, files, order, start_at, subst, ("", ""))
}

/// [`run_scripts`] with `ours` (JavaScript, [`Conn::ours`]) at the start of every script that
/// goes on with a document an earlier call opened or made (all of them, or those after the one
/// that makes it, [`NEW_DOC`]), and `then` at the end of the last one: a script that throws — a
/// failed datum check — never gets to it.
///
/// [`NEW_DOC`]: datum_param::targets::fusion::sync::NEW_DOC
fn run_guarded(
    mcp: &mut Mcp,
    session: &str,
    files: &Files,
    order: &[PathBuf],
    start_at: usize,
    subst: &[(&str, &str)],
    (ours, then): (&str, &str),
) -> Result<Value, PushError> {
    use datum_param::targets::fusion::sync::NEW_DOC;
    let n = order.len();
    if start_at > n {
        return Err(PushError(format!(
            "--start-at {start_at} is past the last of the {n} scripts"
        )));
    }
    let mut last = Value::Null;
    let codes = order.iter().map(|file| Ok(files.text(file)?.to_string()));
    let codes = codes.collect::<Result<Vec<String>, PushError>>()?;
    let makes = codes.iter().position(|code| code.contains(NEW_DOC));
    for (k, (path, mut code)) in order.iter().zip(codes).enumerate() {
        if k + 1 < start_at {
            continue;
        }
        for (from, to) in subst {
            code = code.replace(from, to);
        }
        if makes.is_none_or(|m| k > m) {
            code.insert_str(0, ours);
        }
        if k + 1 == n {
            code.push_str(then);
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

/// The script finding project `project`: in hub `hub` (by name; the active hub is never
/// switched — `E0955` when no hub has that name, `E0956` when the hub has no such project:
/// never created there), else in the active hub — made there when missing only with `create`
/// (a push that really writes into it; never a dry run or a lookup such as `--into`).
fn project_code(project: &str, hub: Option<&str>, create: bool) -> String {
    let (find_hub, missing) = match hub {
        Some(h) => (
            format!(
                "let hub: any = null; const names: string[] = []; for (let i = 0; i < \
                 app.data.dataHubs.count; i++) {{ const x = app.data.dataHubs.item(i); \
                 names.push(x.name); if (x.name === {h}) hub = x; }} if (!hub) throw new \
                 Error('{NOHUB_MARK}no hub named ' + {h} + ' (hubs: ' + names.join(', ') + ')'); \
                 if (app.data.activeHub.id !== hub.id) app.data.activeHub = hub;",
                h = js_str(h)
            ),
            format!(
                "if (!p) throw new Error('{NOPROJECT_MARK}hub ' + hub.name + ' has no project ' \
                 + {name}); const created = false;",
                name = js_str(project)
            ),
        ),
        None if create => (
            "const hub = app.data.activeHub;".to_string(),
            format!(
                "const created = !p; if (!p) p = ps.add({name});",
                name = js_str(project)
            ),
        ),
        None => (
            "const hub = app.data.activeHub;".to_string(),
            "const created = false;".to_string(),
        ),
    };
    format!(
        "function run() {{ const app = adsk.core.Application.get(); {find_hub} const ps = \
         hub.dataProjects; let p: any = null; for (let i = 0; i < ps.count; i++) {{ if \
         (ps.item(i).name === {name}) p = ps.item(i); }} {missing} adsk.result = \
         JSON.stringify({{ ok: {ok}, hub: hub.name, folder: p ? p.rootFolder.id : null, created \
         }}); }} run();",
        name = js_str(project),
        ok = if create { "!!p" } else { "true" }
    )
}

/// The root folder of project `project` of hub `hub` (else the active hub, made there when
/// missing only with `create`). `None`: there is no such project (and `create` is off).
fn project_folder(
    mcp: &mut Mcp,
    session: &str,
    project: &str,
    hub: Option<&str>,
    create: bool,
) -> Result<Option<String>, PushError> {
    let code = project_code(project, hub, create);
    let what = if create {
        "could not find or create the project"
    } else {
        "could not find the project"
    };
    let res = small(mcp, session, what, &code)?;
    let Some(folder) = res.get("folder").and_then(Value::as_str) else {
        if create {
            return Err(PushError(format!("the project has no root folder: {res}")));
        }
        return Ok(None);
    };
    println!(
        "project `{project}` in hub `{}`{}",
        res.get("hub").and_then(Value::as_str).unwrap_or("?"),
        if res.get("created").and_then(Value::as_bool) == Some(true) {
            " (created)"
        } else {
            ""
        }
    );
    Ok(Some(folder.to_string()))
}

/// The root folder of project `project` that a LOOKUP needs (`--into`): never made — a missing
/// project is `E0956`.
fn existing_project(
    mcp: &mut Mcp,
    session: &str,
    project: &str,
    hub: Option<&str>,
) -> Result<String, PushError> {
    project_folder(mcp, session, project, hub, false)?.ok_or_else(|| {
        PushError(format!(
            "{NOPROJECT_MARK}the active hub has no project `{project}` — --into names a folder of \
             an existing project (a lookup never makes one)"
        ))
    })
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

/// Which open documents are THIS export's (FUSION.md §14.2, `fusion_sync::owner`): their
/// `DataFile.id`s the plan matched, else the export stamp's root `<stem>.<tag>` — in a tree
/// push the scope first.
#[derive(Clone, Debug, Default, PartialEq)]
struct Own {
    ids: Vec<String>,
    root: Option<(String, String)>,
    scope: Option<String>,
}

impl Own {
    /// This export of `wanted` in tree `scope`, the documents `found[i]` the plan `p` matched.
    fn of(
        wanted: &[crate::fusion_sync::Wanted],
        found: &[crate::fusion_sync::Found],
        p: &crate::fusion_sync::Plan,
        scope: Option<&str>,
    ) -> Own {
        Own {
            ids: p
                .steps
                .iter()
                .filter_map(|s| s.found.map(|i| found[i].id.clone()))
                .collect(),
            root: wanted.iter().find_map(|w| {
                crate::fusion_sync::export_root(&w.identity)
                    .map(|(s, t)| (s.to_string(), t.to_string()))
            }),
            scope: scope.map(str::to_string),
        }
    }
}

/// The script closing every open document stamped `datum` / `attr` that is THIS export's
/// ([`Own`]; another export's — of another design, open elsewhere in the session — is never
/// touched) and that has no unsaved changes, or whose changes are datum's: `held` (the ids datum
/// itself opened in this run) or its own unfinished work (`sync::LEFTOVER_FN`). A copy of this
/// export with anyone else's unsaved changes is never closed: it is named (`unsaved`, refused
/// `E0929`), and so is one never saved (no file: nothing tells whose its changes are).
/// `adsk.result` = `{ ok, closed, unsaved: [names], other }`.
fn close_marked_js(attr: &str, own: &Own, held: &[String], dirty: &[(String, String)]) -> String {
    let list = |v: &[String]| v.iter().map(|i| js_str(i)).collect::<Vec<_>>().join(", ");
    let (stem, tag) = own.root.clone().unwrap_or_default();
    format!(
        "{LEFTOVER_FN}{opened}function run() {{ const ds = \
         adsk.core.Application.get().documents; const IDS: string[] = [{ids}], HELD: string[] = [{held}]; const STEM: string = {stem}, TAG: \
         string = {tag}; const SCOPE: string | null = {scope}; const shut: any[] = [], unsaved: \
         string[] = []; let \
         other = 0; for (let i = 0; i < ds.count; i++) {{ const d = ds.item(i); const p: any = \
         d.products.itemByProductType('DesignProductType'); const a = p ? \
         p.attributes.itemByName('datum', {a}) : null; if (!a) continue; const id = d.dataFile ? \
         d.dataFile.id : null; const f = String(a.value).split(' (')[0].split('.'); const stamp = \
         (f.length === 2 || f.length === 3) && STEM !== '' && f[0] === STEM && f[f.length - 1] === \
         TAG; const sc = p.attributes.itemByName('datum', 'scope'); const ours = (id !== null && \
         IDS.indexOf(id) >= 0) || (SCOPE !== null && sc ? sc.value === SCOPE : stamp); if \
         (!ours) {{ other++; continue; }} if (!d.isModified || (id !== null && HELD.indexOf(id) >= \
         0) || datumLeftover(d) || datumAsOpened(d)) shut.push(d); else unsaved.push(d.dataFile ? d.dataFile.name : \
         d.name + ' (never saved)'); }} for (const d of shut) d.close(false); adsk.result = \
         JSON.stringify({{ ok: true, closed: shut.length, unsaved, other }}); }} run();",
        opened = as_opened_js(dirty),
        ids = list(&own.ids),
        held = list(held),
        stem = js_str(&stem),
        tag = js_str(&tag),
        scope = own.scope.as_deref().map_or("null".to_string(), js_str),
        a = js_str(attr)
    )
}

/// Close this export's open document(s) stamped `datum` / `attr` ([`close_marked_js`]; `held`:
/// the ids datum opened in this run); one with someone's unsaved changes is refused (`E0929`),
/// never closed — that would discard them.
fn close_marked(c: &mut Conn, attr: &str, held: &[String]) -> Result<(), PushError> {
    // (in the user's own Fusion a document datum held open may have been changed meanwhile)
    let held = if c.mcp.desktop { &[] } else { held };
    let code = close_marked_js(attr, &c.own, held, &c.dirty);
    let r = c.small("could not close a document", &code)?;
    refuse_marked(&unsaved_names(&r))
}

/// `datumAsOpened(x)`: whether open document `x` holds only the changes Fusion made as it opened
/// it (`dirty`, [`Conn::dirty`]) — JavaScript, with [`SIG_JS`].
fn as_opened_js(dirty: &[(String, String)]) -> String {
    let list: Vec<String> = dirty
        .iter()
        .map(|(id, sig)| format!("[{}, {}]", js_str(id), js_str(sig)))
        .collect();
    format!(
        "{SIG_JS} function datumAsOpened(x: any): boolean {{ const DIRTY: string[][] = [{}]; const \
         q = DIRTY.find((p) => x.dataFile && p[0] === x.dataFile.id); const d: any = \
         x.products.itemByProductType('DesignProductType'); return !!q && !!d && datumSig(d) === \
         q[1]; }}\n",
        list.join(", ")
    )
}

/// `E0929` when [`close_marked_js`] names a document of this export it left open because of
/// someone's unsaved changes (`unsaved`: their names).
fn refuse_marked(unsaved: &[String]) -> Result<(), PushError> {
    if unsaved.is_empty() {
        return Ok(());
    }
    Err(PushError(format!(
        "{SYNC_MARK}this export's document `{}` is open in the session with unsaved changes — \
         save or close it in Fusion, then run the same command again (datum never closes a \
         document with unsaved changes: that would discard them; what this run saved so far \
         stays)",
        unsaved.join("`, `")
    )))
}

/// Save the active document — `ours` ([`activate_new_js`]) makes it that — as `name` into
/// `folder`.
fn save_as(
    mcp: &mut Mcp,
    session: &str,
    name: &str,
    folder: &str,
    ours: &str,
) -> Result<Value, PushError> {
    if mcp.desktop {
        let up = desktop::save_as(mcp, name, folder, ours)?;
        let done = desktop::settle(mcp, &[up])?;
        return Ok(json!({ "id": done[0].id }));
    }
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
type Documents = (
    Vec<PathBuf>,
    Vec<(String, PathBuf)>,
    Vec<PathBuf>,
    Vec<PathBuf>,
);

/// The PARAMETERS script (`//   PARAMETERS: <file>`) and the parameter-check steps
/// (`//   PCHECK <k> <what> <step>: <file>`) a DOCUMENTS export's main script lists.
struct Shared {
    parameters: Option<PathBuf>,
    checks: Vec<(String, PathBuf)>,
}

fn shared(files: &Files, script: &Path) -> Result<Shared, PushError> {
    let text = files.text(script)?;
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
        read(&files.text(&p)?, &mut out);
    }
    files.read(out.checks.iter().map(|(_, p)| p))?;
    Ok(out)
}

/// Run the parameter-check steps (`checks`) on the saved documents, from the `start_at`-th
/// on: each script with the folder and the document names put in (as escaped string literals,
/// [`fill_literals`]), run by [`check_step`] (a transient failure run again, a part whose
/// derived parameter has not caught up yet tried again after a pause); the run itself is
/// [`check_steps`] — after a failure that left the documents at a check value, they are set
/// back. `params_doc` is the parameters document's name (for the messages).
fn run_checks(
    c: &mut Conn,
    checks: &[(String, PathBuf)],
    marks: &[(&str, &str)],
    params_doc: &str,
    start_at: usize,
) -> Result<(), PushError> {
    // Every script read and filled in first: a bad one stops the checks before any runs.
    let mut codes: Vec<String> = Vec::with_capacity(checks.len());
    for (what, path) in checks {
        let code = c.files.text(path)?;
        codes.push(fill_literals(&code, marks).map_err(|m| {
            PushError(format!(
                "parameter check {what} (`{}`): {m}",
                path.display()
            ))
        })?);
    }
    let whats: Vec<String> = checks.iter().map(|(w, _)| w.clone()).collect();
    // Each step closes an open copy of what it opens (by NAME) before it opens the saved one:
    // a copy with unsaved changes is refused first, never discarded.
    let mut names: Vec<String> = vec![params_doc.to_string()];
    names.extend(
        marks
            .iter()
            .filter(|(m, _)| *m == datum_param::targets::fusion::documents::ASSEMBLY_DOC_MARK)
            .map(|(_, v)| v.to_string()),
    );
    for w in &whats {
        if let Some(p) = check_label(w).2.strip_prefix("part ") {
            names.push(p.strip_suffix(" back").unwrap_or(p).to_string());
        }
    }
    names.sort();
    names.dedup();
    let r = retry(c, "looking for unsaved changes", |c| {
        c.small(
            "could not read the open documents",
            &unsaved_js(&names, true, false),
        )
    })?;
    check_unsaved(&r)?;
    let of = |mark: &str| {
        marks
            .iter()
            .find(|(m, _)| *m == mark)
            .map_or("", |(_, v)| v)
    };
    let assembly = of(datum_param::targets::fusion::documents::ASSEMBLY_DOC_MARK);
    let mut saves = CheckSaves::default();
    if c.mcp.desktop {
        let folders = of(datum_param::targets::fusion::documents::FOLDER_MARK);
        saves.files = files_named(c, folders, &names)?;
    }
    let r = check_steps(&whats, start_at, params_doc, |k| {
        let (code, label) = (&codes[k], check_label(&whats[k]).2);
        let doc = step_doc(label, params_doc, assembly);
        // What the step opens, and the parameters document a part reads: closed in a call of
        // their own before every try (a step that failed left its document open, and closing
        // and opening in one call can crash Fusion).
        let ids: Vec<String> = [doc, params_doc]
            .into_iter()
            .filter_map(|n| saves.files.get(n).map(|(id, _)| id.clone()))
            .collect();
        // a part reads the parameters document, the assembly every part: as uploaded
        if !label.starts_with("part ") {
            saves.settle(c)?;
        }
        let r = check_step(c, &whats[k], |c| {
            if !ids.is_empty() {
                let js = close_copies_js(&ids, true, &c.dirty);
                c.small("could not close a document", &js)?;
            }
            execute(&mut c.mcp, &c.session, code)
        })?;
        // (the step `assembly` only looks at it)
        if label != "assembly" {
            saves.add(doc);
        }
        if doc == params_doc {
            saves.settle(c)?;
        }
        Ok(r)
    });
    // (a failed check says more than an upload that did not arrive)
    let up = saves.settle(c);
    r.and(up)
}

/// The document a parameter-check step `label` ([`check_label`]) opens; it saves it, except
/// `assembly`.
fn step_doc<'a>(label: &'a str, params_doc: &'a str, assembly: &'a str) -> &'a str {
    match label {
        "set" | "reset" => params_doc,
        "assembly" | "assembly back" => assembly,
        l => {
            let part = l.strip_prefix("part ").unwrap_or(l);
            part.strip_suffix(" back").unwrap_or(part)
        }
    }
}

/// The saves of the parameter checks that a desktop Fusion still uploads (empty with a cloud
/// session, whose saves are there when they return).
#[derive(Default)]
struct CheckSaves {
    /// By name: the id and the version it has, or gets with the save under way.
    files: std::collections::BTreeMap<String, (String, u64)>,
    open: Vec<desktop::Upload>,
}

impl CheckSaves {
    /// A step saved document `name`.
    fn add(&mut self, name: &str) {
        if let Some((id, version)) = self.files.get_mut(name) {
            self.open.push(desktop::Upload::Version {
                id: id.clone(),
                before: *version,
            });
            *version += 1;
        }
    }

    fn settle(&mut self, c: &mut Conn) -> Result<(), PushError> {
        if self.open.is_empty() {
            return Ok(());
        }
        let done = desktop::settle(&mut c.mcp, &std::mem::take(&mut self.open))?;
        for (id, version) in self.files.values_mut() {
            // (a step run again after a lost reply saved twice)
            let there = done.iter().filter(|d| d.id == *id).map(|d| d.version);
            *version = there.max().unwrap_or(*version);
        }
        Ok(())
    }
}

/// The designs `names` in `folders` (ids, a space between them): by name, their ids and latest
/// versions. The one a check script would open (`documents::parameter_check_scripts`).
fn files_named(
    c: &mut Conn,
    folders: &str,
    names: &[String],
) -> Result<std::collections::BTreeMap<String, (String, u64)>, PushError> {
    let names: Vec<String> = names.iter().map(|n| js_str(n)).collect();
    let js = format!(
        "function run() {{ const app = adsk.core.Application.get(); const NAMES: string[] = \
         [{names}]; const files: any[] = []; for (const id of {folders}.split(' ')) {{ const f = \
         app.data.findFolderById(id); if (!f) throw new Error('no target folder ' + id); for (let \
         i = 0; i < f.dataFiles.count; i++) {{ const x = f.dataFiles.item(i); if \
         (NAMES.indexOf(x.name) >= 0) files.push([x.id, x.name, x.latestVersionNumber, \
         x.fileExtension, id]); }} }} adsk.result = JSON.stringify({{ ok: true, files }}); }} \
         run();",
        names = names.join(", "),
        folders = js_str(folders),
    );
    let list = listed(c, "reading the folders", |c| {
        c.small("could not read the target folders", &js)
    })?;
    let mut out = std::collections::BTreeMap::new();
    for f in list["files"].as_array().into_iter().flatten() {
        if let (Some(id), Some(name), Some("f3d")) = (f[0].as_str(), f[1].as_str(), f[3].as_str()) {
            out.insert(name.into(), (id.into(), f[2].as_u64().unwrap_or(0)));
        }
    }
    Ok(out)
}

/// One parameter-check step `what`, run by `run`: a transient failure — a dropped connection,
/// a transport error, `An API Object refers to a deleted Object` on the first part after a
/// `set` (measured 2026-12-04), a lost engine — is run again by [`retry`] like every other step
/// (§14.5: each step opens what it checks afresh); a part whose derived parameter has not caught
/// up with the saved PARAMETERS document yet (`datum: reference not updated`) after a pause.
fn check_step(
    c: &mut Conn,
    what: &str,
    mut run: impl FnMut(&mut Conn) -> Result<Value, PushError>,
) -> Result<Value, PushError> {
    let mut tries = 0;
    loop {
        let r = retry(c, &format!("parameter check {what}"), |c| {
            let r = run(c)?;
            match script_failure(&r) {
                Some(f) => Err(PushError(format!(
                    "parameter check {what} failed in Fusion: {}",
                    f.chars().take(4000).collect::<String>()
                ))),
                None => Ok(r),
            }
        });
        match r {
            Err(PushError(m)) if m.contains("reference not updated") && tries < 12 => {
                tries += 1;
                eprintln!(
                    "note: parameter check {what}: a reference not updated yet — again ({tries}/12)"
                );
                pause(10);
            }
            other => return other,
        }
    }
}

/// A parameter-check step's parameter (its number in the export's list), `<param>=<value>` and
/// what it does: `set`, `part <name>`, `assembly`, `reset`, `part <name> back`, `assembly back`
/// (`// PCHECK <k> <param>=<value> <label>: <file>`, `documents::parameter_check_scripts`).
fn check_label(what: &str) -> (&str, &str, &str) {
    let mut it = what.splitn(3, ' ');
    let k = it.next().unwrap_or("");
    let pv = it.next().unwrap_or("");
    (k, pv, it.next().unwrap_or(""))
}

/// What the parameter checks left at a CHECK value: the parameter whose `set` took effect and
/// whose `assembly back` has not run, whether the parameters document is still saved at its
/// check value (until `reset`), and the parts saved at it (until their `back` step).
#[derive(Debug, Default)]
struct Held {
    group: Option<String>,
    value: String,
    params: bool,
    parts: Vec<String>,
}

impl Held {
    /// Step `what` ran.
    fn ran(&mut self, what: &str) {
        let (k, pv, label) = check_label(what);
        match label {
            "set" => {
                *self = Held {
                    group: Some(k.to_string()),
                    value: pv.to_string(),
                    params: true,
                    parts: Vec::new(),
                };
            }
            "reset" => self.params = false,
            // the parameter is done once nothing holds its value any more
            "assembly back" if !self.params && self.parts.is_empty() => *self = Held::default(),
            "assembly back" => {}
            l => {
                if let Some(p) = l.strip_prefix("part ") {
                    match p.strip_suffix(" back") {
                        Some(p) => self.parts.retain(|x| x != p),
                        None if !self.parts.iter().any(|x| x == p) => {
                            self.parts.push(p.to_string())
                        }
                        None => {}
                    }
                }
            }
        }
    }
}

/// The parameter checks `whats` from the `start_at`-th on, each run by `step` (its reply);
/// every step's result printed. The first failure ends the run — but when a `set` had taken
/// effect (the PARAMETERS document saved at the check value, parts updated to it), that
/// parameter's `reset` and `… back` steps run first, best-effort (each opens what it sets
/// afresh), so the team's documents do not stay at a check value; the error then names what
/// may still hold it (`params_doc`, the parts) and the `--start-at` that sets it back.
fn check_steps(
    whats: &[String],
    start_at: usize,
    params_doc: &str,
    mut step: impl FnMut(usize) -> Result<Value, PushError>,
) -> Result<(), PushError> {
    let n = whats.len();
    let mut missed: Vec<String> = Vec::new();
    let mut held = Held::default();
    for (k, what) in whats.iter().enumerate() {
        if k + 1 < start_at {
            // ran in an earlier run: what it left
            held.ran(what);
            continue;
        }
        let t = std::time::Instant::now();
        match step(k) {
            Ok(r) => {
                held.ran(what);
                println!(
                    "check {}/{n} {what} ({:.1} s): {}",
                    k + 1,
                    t.elapsed().as_secs_f64(),
                    r.get("result").unwrap_or(&Value::Null)
                );
                print_checks(&r);
                if r.pointer("/result/followed").and_then(Value::as_bool) == Some(false) {
                    missed.push(what.clone());
                }
            }
            Err(PushError(m)) => {
                let back = set_back(whats, params_doc, &mut held, &mut step);
                return Err(PushError(format!("{m}{back}")));
            }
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

/// After a failed check step: the held parameter's `reset` and `… back` steps run again,
/// best-effort; what they leave, for the error message (empty when nothing was held).
fn set_back(
    whats: &[String],
    params_doc: &str,
    held: &mut Held,
    step: &mut impl FnMut(usize) -> Result<Value, PushError>,
) -> String {
    let Some(g) = held.group.clone() else {
        return String::new();
    };
    let Some(reset) = whats.iter().position(|w| {
        let (k, _, l) = check_label(w);
        k == g && l == "reset"
    }) else {
        return format!(
            " — the documents may still hold {}: the export lists no `reset` step for it",
            held.value
        );
    };
    for (j, what) in whats.iter().enumerate().skip(reset) {
        let (k, _, l) = check_label(what);
        if k != g {
            break;
        }
        if l != "reset" && !l.ends_with(" back") {
            continue;
        }
        // the assembly is saved by its `back` step: only once every part is back
        if l == "assembly back" && !held.parts.is_empty() {
            continue;
        }
        eprintln!("note: setting the documents back: {what}");
        match step(j) {
            Ok(_) => held.ran(what),
            Err(PushError(m)) => {
                let short: String = m.chars().take(300).collect();
                eprintln!("note: {what} did not run: {short}");
                // the parameters document still at the check value: a `back` step would only
                // read it again
                if l == "reset" {
                    break;
                }
            }
        }
    }
    let mut still: Vec<String> = Vec::new();
    if held.params {
        still.push(format!("`{params_doc}`"));
    }
    still.extend(held.parts.iter().map(|p| format!("`{p}`")));
    if still.is_empty() {
        " — the documents were set back to the exported values (its `reset` and `back` steps ran \
         again)"
            .to_string()
    } else {
        format!(
            " — these documents may still hold {} (saved at the check value; a push refuses \
             them as edited in Fusion, E0929, until they are back): {} — set them back with the \
             same command and `--checks-only --start-at {}`",
            held.value,
            still.join(", "),
            reset + 1
        )
    }
}

fn documents(files: &Files, script: &Path) -> Result<Option<Documents>, PushError> {
    let text = files.text(script)?;
    if !text.lines().any(|l| l.starts_with("// DOCUMENTS:")) {
        return Ok(None);
    }
    let dir = script.parent().unwrap_or(Path::new("."));
    let (mut lib, mut parts, mut asm, mut motion) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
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
    files.read(lib.iter().chain(&asm).chain(&motion))?;
    files.read(parts.iter().map(|(_, p)| p))?;
    Ok(Some((lib, parts, asm, motion)))
}

/// The arguments checked before anything connects to Fusion (`docs`: the script is a
/// documents export, with its lists). `--dry-run` changes nothing in Fusion, so it is refused
/// where it has no plan to print: a single-document export (it would build and save) and
/// `--checks-only` (the checks save new versions).
fn check_args(args: &PushArgs<'_>, docs: Option<&Documents>) -> Result<(), PushError> {
    if docs.is_none() && !args.only.is_empty() {
        return Err(PushError(
            "--only selects parts of a documents export (`datum export --documents`)".into(),
        ));
    }
    if let Some((_, parts, _, _)) = docs {
        if let Some(bad) = args
            .only
            .iter()
            .find(|o| !parts.iter().any(|(n, _)| n == *o))
        {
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
    if args.tree.is_some() {
        if docs.is_none() {
            return Err(PushError(
                "--tree places the documents of a documents export (`datum export --documents`)"
                    .into(),
            ));
        }
        if args.project.is_none()
            || args.folder.is_some()
            || args.into.is_some()
            || !args.only.is_empty()
            || args.checks_only
        {
            return Err(PushError(
                "--tree <root> needs --project (the tree root is a folder of its root folder) \
                 and goes with neither --folder, --into, --only nor --checks-only"
                    .into(),
            ));
        }
    }
    if args.dry_run && docs.is_none() {
        return Err(PushError(
            "--dry-run prints the plan of a documents export's update (`datum export \
             --documents`): this export is one document — it would be built and saved, so \
             nothing ran; leave --dry-run off to push it"
                .into(),
        ));
    }
    if args.dry_run && args.checks_only {
        return Err(PushError(
            "--dry-run goes without --checks-only: the parameter checks save new versions of the \
             documents (set, reset) — nothing ran; `--dry-run` alone prints the plan"
                .into(),
        ));
    }
    Ok(())
}

fn push(args: &PushArgs<'_>, files: &Rc<Files>) -> Result<(), PushError> {
    files.read_export(args.script)?;
    let docs = documents(files, args.script)?;
    let order = if docs.is_none() {
        run_order(files, args.script)?
    } else {
        Vec::new()
    };
    check_args(args, docs.as_ref())?;
    // A push into a folder TREE: the export's placement checked before anything runs.
    let tree_header = match args.tree {
        None => None,
        Some(_) => Some(tree_precheck(files, args.script)?),
    };
    let design = args
        .script
        .file_name()
        .and_then(|n| n.to_str())
        .and_then(|n| n.strip_suffix(".fusion.ts"))
        .unwrap_or("design")
        .to_string();
    let mut mcp = Mcp::connect(args.local)?;
    // The user's own Fusion is never stopped or replaced.
    let started = args.session.is_none() && !args.local;
    let mut session = match args.session {
        Some(s) => s.to_string(),
        None => start(&mut mcp)?,
    };
    println!("fusion session {session}");
    let result = (|| -> Result<(), PushError> {
        let doc = args.name.unwrap_or(&design).to_string();
        if args.checks_only {
            let (Some(folder), Some(d)) = (args.folder, &docs) else {
                return Err(PushError(
                    "--checks-only needs a documents export and its --folder".into(),
                ));
            };
            let shared = shared(files, args.script)?;
            let params_doc = format!("{doc} parameters");
            let mut conn = Conn {
                mcp: std::mem::replace(&mut mcp, Mcp::placeholder()),
                session: session.clone(),
                started,
                lib: d.0.clone(),
                lib_open: false,
                params_open: None,
                own: Own::default(),
                hub: args.hub.map(str::to_string),
                uploads: Vec::new(),
                run: run_mark(),
                dirty: Vec::new(),
                temp: None,
                files: files.clone(),
            };
            let r = run_checks(
                &mut conn,
                &shared.checks,
                &[
                    (datum_param::targets::fusion::documents::FOLDER_MARK, folder),
                    (
                        datum_param::targets::fusion::documents::PARAMETERS_DOC_MARK,
                        params_doc.as_str(),
                    ),
                    (
                        datum_param::targets::fusion::documents::ASSEMBLY_DOC_MARK,
                        doc.as_str(),
                    ),
                ],
                &params_doc,
                args.start_at,
            )
            .and_then(|()| {
                // The checks gave the parameters document new versions: every reference
                // brought up to date (FUSION.md §15.7). Several folders (a tree): its push
                // does it.
                if folder.contains(' ') {
                    println!(
                        "note: the documents lie in several folders — run the `--tree` push once \
                         more to bring every reference up to date"
                    );
                    return Ok(());
                }
                finalize(
                    &mut conn,
                    args,
                    d,
                    &doc,
                    &Target::Flat(folder.to_string()),
                    folder,
                )
            });
            mcp = conn.mcp;
            session = conn.session;
            return r;
        }
        if let Some(d) = &docs {
            if args.start_at > 1 {
                return Err(PushError(
                    "--start-at applies to a documents export only with --checks-only: run the same \
                     command with --folder (or --into) again — an update goes on where it stopped"
                        .into(),
                ));
            }
            // An existing folder is brought up to date; else every document goes into a new
            // folder — the same run, every document new (FUSION.md §14).
            let mut conn = Conn {
                mcp: std::mem::replace(&mut mcp, Mcp::placeholder()),
                session: session.clone(),
                started,
                lib: d.0.clone(),
                lib_open: false,
                params_open: None,
                own: Own::default(),
                hub: args.hub.map(str::to_string),
                uploads: Vec::new(),
                run: run_mark(),
                dirty: Vec::new(),
                temp: None,
                files: files.clone(),
            };
            let mut tree_run: Option<TreeRun> = None;
            let folder = match (args.folder, args.into, args.project) {
                (None, None, Some(project)) if tree_header.is_some() => {
                    let name = args.tree.unwrap_or_default();
                    let dry = args.dry_run;
                    retry(&mut conn, "finding the tree", |c| {
                        // a dry run makes nothing: no project, no tree root
                        match project_folder(&mut c.mcp, &c.session, project, args.hub, !dry)? {
                            Some(root) => tree_root(c, &root, name, !dry),
                            None => {
                                println!("--dry-run: the project `{project}` does not exist yet");
                                Ok(None)
                            }
                        }
                    })
                    .map(|root| {
                        if root.is_none() {
                            println!("--dry-run: the tree `{name}` does not exist yet");
                        }
                        let root = root.unwrap_or_default();
                        tree_run = Some(TreeRun {
                            root: root.clone(),
                            header: tree_header.clone().unwrap_or_default(),
                            ids: std::collections::BTreeMap::new(),
                            created: Vec::new(),
                        });
                        root
                    })
                }
                (Some(f), _, _) => Ok(f.to_string()),
                // a lookup: the project is never made for it (a mistyped one stays an error)
                (None, Some(into), Some(project)) => retry(&mut conn, "finding the folder", |c| {
                    let root = existing_project(&mut c.mcp, &c.session, project, args.hub)?;
                    find_folder(&mut c.mcp, &c.session, &root, into)
                }),
                (None, None, Some(_)) if args.dry_run => {
                    println!("--dry-run: a new folder — every document new; nothing changed");
                    Err(PushError(String::new()))
                }
                (None, None, Some(project)) => {
                    let root = retry(&mut conn, "finding the project", |c| {
                        project_folder(&mut c.mcp, &c.session, project, args.hub, true)?
                            .ok_or_else(|| PushError(format!("no project `{project}` made")))
                    });
                    root.and_then(|root| {
                        let (id, name) = new_folder(&mut conn.mcp, &conn.session, &root, &doc)?;
                        println!("folder `{name}` ({id})");
                        Ok(id)
                    })
                }
                (None, _, None) => Err(PushError(
                    "a documents export saves every part: pass --project (or --folder)".into(),
                )),
            };
            let r = match folder {
                Ok(folder) => incremental(&mut conn, args, d, &folder, &doc, tree_run.as_mut()),
                Err(PushError(m)) if m.is_empty() => Ok(()),
                Err(e) => Err(e),
            };
            if r.is_err() {
                clean_up(&mut conn, args);
            }
            mcp = conn.mcp;
            session = conn.session;
            return r;
        }
        // Marked to be saved: as it is made or, when an earlier run made it, by the last script,
        // which has checked that it is this export's.
        let run = run_mark();
        let start_at = args.start_at;
        let marked = mcp.desktop && args.project.is_some();
        let new = new_doc_js(marked && start_at <= 1, &run);
        let new = [(datum_param::targets::fusion::sync::NEW_DOC, new.as_str())];
        let ours = if marked {
            activate_new_js(&run)
        } else {
            String::new()
        };
        let (guard, then) = if marked && start_at > 1 {
            ("", format!("\n{}", mark_js("run", &run)))
        } else {
            (ours.as_str(), String::new())
        };
        let around = (guard, then.as_str());
        let last = run_guarded(&mut mcp, &session, files, &order, start_at, &new, around)?;
        print_checks(&last);
        if let Some(res) = last.get("result") {
            let summary = json!({
                "parameters": res.get("params").and_then(Value::as_array).map(Vec::len),
                "bodies": res.get("bodies").and_then(Value::as_array).map(Vec::len),
            });
            println!("built: {summary}");
        }
        if let Some(project) = args.project {
            let folder = project_folder(&mut mcp, &session, project, args.hub, true)?
                .ok_or_else(|| PushError(format!("no project `{project}` made")))?;
            refuse_foreign(&mut mcp, &session, &folder, std::slice::from_ref(&doc))?;
            let saved = save_as(&mut mcp, &session, &doc, &folder, &ours)?;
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

// ---------------------------------------------------------------------------------------
// INCREMENTAL push: an existing folder brought up to date (docs/targets/FUSION.md §14)
// ---------------------------------------------------------------------------------------

impl Mcp {
    /// A client that is never used (taken out while a `Conn` holds the real one).
    fn placeholder() -> Mcp {
        Mcp {
            agent: ureq::Agent::config_builder().build().into(),
            url: String::new(),
            token: String::new(),
            session: None,
            next_id: 1,
            desktop: false,
        }
    }
}

/// The connection of an incremental push and what a fresh engine session must restore.
struct Conn {
    mcp: Mcp,
    session: String,
    /// The command started the session (it may replace a stuck one).
    started: bool,
    /// The frozen-data library scripts, and whether the library is open.
    lib: Vec<PathBuf>,
    lib_open: bool,
    /// The parameters document kept open (its id) while parts are rebuilt.
    params_open: Option<String>,
    /// This export's documents: what [`close_marked`] may close (another export's never).
    own: Own,
    /// `--hub`: made the session's active hub again in a fresh session (a session's active
    /// hub is its own — measured: a fresh session starts in the user's default hub).
    hub: Option<String>,
    /// The saves a desktop Fusion still uploads ([`settle`]).
    uploads: Vec<(desktop::Upload, Value)>,
    /// What marks the documents THIS run makes until it saves them ([`Conn::new_doc`]).
    run: String,
    /// Documents Fusion itself changed as datum opened them (an older file brought up to date),
    /// each with its signature then ([`SIG_JS`]): nobody's work while it has that signature.
    dirty: Vec<(String, String)>,
    /// Where scripts made during the push are written, never beside the user's files.
    temp: Option<tempfile::TempDir>,
    /// The export.
    files: Rc<Files>,
}

/// The mark of one run of `fusion-push`.
fn run_mark() -> String {
    let t = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH);
    let t = t.map_or(0, |d| d.as_nanos());
    format!("{t:x}-{}", std::process::id())
}

impl Conn {
    /// What a build script's new document becomes ([`NEW_DOC`]): with a desktop Fusion marked
    /// `datum` / `run`, so that a later call finds it whatever document the user looks at, and
    /// a clean-up closes only what this run made.
    ///
    /// [`NEW_DOC`]: datum_param::targets::fusion::sync::NEW_DOC
    fn new_doc(&self) -> String {
        new_doc_js(self.mcp.desktop, &self.run)
    }

    /// Makes the document a script is about to change the active one, or stops the script
    /// (JavaScript; nothing in a cloud session, which no user shares).
    fn ours(&self, which: Ours<'_>) -> String {
        match which {
            _ if !self.mcp.desktop => String::new(),
            Ours::Saved(id) => activate_js(id),
            Ours::New => activate_new_js(&self.run),
        }
    }

    /// A fresh engine session in place of a stuck / lost one: the library and the parameters
    /// document opened again.
    fn restart(&mut self) -> Result<(), PushError> {
        let _ = self
            .mcp
            .tool("stop_fusion", json!({ "engine_session_id": self.session }));
        self.session = start(&mut self.mcp)?;
        println!("fusion session {} (a fresh one)", self.session);
        if let Some(h) = self.hub.clone() {
            small(
                &mut self.mcp,
                &self.session,
                "could not make the hub active",
                &format!(
                    "function run() {{ const app = adsk.core.Application.get(); for (let i = 0; \
                     i < app.data.dataHubs.count; i++) if (app.data.dataHubs.item(i).name === \
                     {h}) app.data.activeHub = app.data.dataHubs.item(i); adsk.result = \
                     JSON.stringify({{ ok: app.data.activeHub.name === {h} }}); }} run();",
                    h = js_str(&h)
                ),
            )?;
        }
        if self.lib_open {
            run_scripts(&mut self.mcp, &self.session, &self.files, &self.lib, 1, &[])?;
        }
        if let Some(id) = self.params_open.clone() {
            open_by_id(self, &id)?;
        }
        Ok(())
    }

    fn small(&mut self, what: &str, code: &str) -> Result<Value, PushError> {
        small(&mut self.mcp, &self.session, what, code)
    }

    /// Run the export's scripts `order` on document `on` ([`run_guarded`]): a build makes it
    /// ([`Ours::New`]) or builds into the wiped one that is open ([`IN_PLACE`]).
    ///
    /// [`IN_PLACE`]: datum_param::targets::fusion::sync::IN_PLACE
    fn run(
        &mut self,
        on: Ours<'_>,
        order: &[PathBuf],
        subst: &[(&str, &str)],
        then: &str,
    ) -> Result<Value, PushError> {
        use datum_param::targets::fusion::sync::{IN_PLACE, NEW_DOC};
        let ours = self.ours(on);
        let doc = match on {
            Ours::New => self.new_doc(),
            Ours::Saved(_) => format!("{ours}{IN_PLACE}"),
        };
        let mut all = subst.to_vec();
        all.push((NEW_DOC, doc.as_str()));
        let (session, around) = (&self.session, (ours.as_str(), then));
        run_guarded(&mut self.mcp, session, &self.files, order, 1, &all, around)
    }
}

/// A document a script of the push works on.
#[derive(Clone, Copy)]
enum Ours<'a> {
    /// The open copy of document (an id).
    Saved(&'a str),
    /// The one this run made and has not saved yet.
    New,
}

fn new_doc_js(desktop: bool, run: &str) -> String {
    use datum_param::targets::fusion::sync::NEW_DOC;
    if !desktop {
        return NEW_DOC.to_string();
    }
    format!("{NEW_DOC} {}", mark_js("run", run))
}

/// The active design marked `datum` / `name` = `value` (JavaScript): `run`, the push that made it, or
/// `scratch` ([`edit_part`]). The mark stays in a saved file, where it means nothing: only a document
/// never saved is looked for by it.
fn mark_js(name: &str, value: &str) -> String {
    format!(
        "(adsk.core.Application.get().activeProduct as any).attributes.add('datum', '{name}', {});",
        js_str(value)
    )
}

/// Make the open frozen-data library the active document (JavaScript).
const ACTIVATE_LIBRARY_JS: &str =
    "{ const ds = adsk.core.Application.get().documents; for (let i = \
     0; i < ds.count; i++) { const x = ds.item(i); const d: any = \
     x.products.itemByProductType('DesignProductType'); if (!x.dataFile && d && \
     d.attributes.itemByName('datum', 'library')) { x.activate(); break; } } } ";

/// Make the document this run made (its mark `run`) and has not saved the active one.
fn activate_new_js(run: &str) -> String {
    format!(
        "{{ const app = adsk.core.Application.get(); const mark = (p: any) => {{ const a = p ? \
         p.attributes.itemByName('datum', 'run') : null; return a ? a.value : null; }}; const \
         made: any[] = []; for (let i = 0; i < app.documents.count; i++) {{ const x = \
         app.documents.item(i); if (!x.dataFile && \
         mark(x.products.itemByProductType('DesignProductType')) === {run}) made.push(x); }} if \
         (made.length !== 1) throw new Error('datum: the document this push made is not open any \
         more'); made[0].activate(); if (app.activeDocument.dataFile || mark(app.activeProduct) \
         !== {run}) throw new Error('datum: the document this push made is not the active one'); \
         }} ",
        run = js_str(run)
    )
}

/// A failure that is worth trying again (the transient cloud errors measured in the v5 push,
/// FUSION.md §13.6): never a datum check, a refusal or a lost login.
fn transient(m: &str) -> bool {
    if [
        CHECK_MARK,
        LOGIN_MARK,
        SYNC_MARK,
        NOFOLDER_MARK,
        NOTREE_MARK,
        TREE_CONFLICT_MARK,
        NOHUB_MARK,
        NOPROJECT_MARK,
    ]
    .iter()
    .any(|k| m.contains(k))
    {
        return false;
    }
    [
        "refers to a deleted Object",
        "InternalValidationError : status.isOk()",
        NOT_READY,
        // a folder read while Fusion refreshes its list (measured 2026-12-22, 16 s after a push)
        "InternalValidationError : item",
        "Peer disconnected",
        "disconnected",
        "transport",
        "timed out",
        "Timeout",
        "onnection",
        "HTTP 50",
        "HTTP 429",
        "no reply to request",
        "engine exited",
        "No active Fusion",
        STUCK,
        "io:",
        // a call whose reply the transport lost is still running (a save): wait, then
        // the step's own check (the file's version) decides
        "still running an earlier call",
        // the MCP server lost its connection to the engine for a moment (measured 2026-12-04)
        "error occurred while sending the request",
    ]
    .iter()
    .any(|k| m.contains(k))
}

/// The engine is gone: only a fresh session helps.
fn engine_lost(m: &str) -> bool {
    m.contains(STUCK) || m.contains("engine exited") || m.contains("No active Fusion")
}

/// How often a step that failed with `m` is run again, and after how many seconds each time
/// (`None`: 5, 20, 45). A refused insert works a moment later (FUSION.md §13.7).
fn retries(m: &str) -> (u64, Option<u64>) {
    if !transient(m) {
        (0, None)
    } else if m.contains(NOT_READY) {
        (10, Some(2))
    } else {
        (3, None)
    }
}

/// An insert into an assembly now and then (measured 2026-12-22); never `: entity`, a broken
/// joint origin.
const NOT_READY: &str = "InternalValidationError : group";

/// `f` run again after a transient failure — at most 3 more times (5, 20, 45 s apart; a lost
/// engine of a session the command started replaced first). Every step it runs must be
/// idempotent: it opens what it works on afresh.
fn retry<T>(
    c: &mut Conn,
    what: &str,
    mut f: impl FnMut(&mut Conn) -> Result<T, PushError>,
) -> Result<T, PushError> {
    let mut tries: u64 = 0;
    loop {
        match f(c) {
            Ok(v) => return Ok(v),
            Err(PushError(m)) if tries < retries(&m).0 => {
                let (most, wait) = retries(&m);
                tries += 1;
                let short: String = m.chars().take(300).collect();
                eprintln!("note: {what}: {short} — trying again ({tries}/{most})");
                if engine_lost(&m) {
                    if !c.started {
                        return Err(PushError(m));
                    }
                    c.restart()?;
                } else {
                    pause(wait.unwrap_or(5 * tries * tries));
                }
            }
            Err(e) => return Err(e),
        }
    }
}

/// The datum signature of a design (JavaScript), `2:<hash>` (the version of this recipe: a
/// signature of another recipe is not compared): its timeline items (name, kind, suppressed; a
/// derive feature and an occurrence by kind only — their names carry the referenced document's
/// name and version), its user and model
/// parameters' expressions and its counts. Equal to the one datum stamped when it saved the
/// document = nobody edited it in Fusion since. A number with an exponent is read with a point:
/// a Fusion in German writes `-2.35E-10 mm` while the document is open and `-2,35E-10 mm` once
/// it was closed and opened again (measured 2026-12-22).
const SIG_JS: &str = "function datumSig(d: any, row?: any): string { const s: string[] = []; \
     const point = (e: string) => e.replace(/([0-9]),([0-9]+E[-+]?[0-9])/g, '$1.$2'); \
     const kinds: any = { ExtrudeFeature: 'E', RevolveFeature: 'R', SweepFeature: 'S', \
     LoftFeature: 'L', ThreadFeature: 'T', DeriveFeature: 'D' }; let layout = ''; const tl = \
     d.timeline; for (let i = 0; i < tl.count; i++) { const t = tl.item(i); const e: any = t.entity; \
     const ty = e ? e.objectType : ''; \
     if (row && ty) layout += kinds[ty.slice(ty.lastIndexOf(':') + 1)] || ''; s.push((ty.indexOf('DeriveFeature') >= 0 || \
     ty.indexOf('Occurrence') >= 0 ? '' : t.name) + '|' + ty + '|' + (t.isSuppressed ? 1 : 0)); } if (row) row.layout = layout; const ups = d.userParameters; for (let i = 0; i < \
     ups.count; i++) { const p = ups.item(i); s.push('u ' + p.name + '=' + point(p.expression)); } const mps = \
     d.rootComponent.modelParameters; for (let i = 0; i < mps.count; i++) { const p = mps.item(i); \
     s.push('m ' + p.name + '=' + point(p.expression)); } const r = d.rootComponent; s.push('o' + \
     r.occurrences.count + ' j' + r.joints.count + ' b' + r.bRepBodies.count + ' jo' + \
     r.jointOrigins.count); const t = s.join('\\n'); let h1 = 0x811c9dc5, h2 = 0x01000193; for (let i \
     = 0; i < t.length; i++) { const c = t.charCodeAt(i); h1 = Math.imul(h1 ^ c, 0x01000193) >>> 0; h2 \
     = Math.imul(h2 ^ c, 0x5bd1e995) >>> 0; } return SIG_V + ('0000000' + h1.toString(16)).slice(-8) + \
     ('0000000' + h2.toString(16)).slice(-8); } const SIG_V = '2:';";

/// How many sketches of a design are visible, and hiding them all (JavaScript). Fusion hides a
/// sketch whose profile a feature consumes, but not a loft's section sketches, the helper
/// sketches a joint origin is re-pointed on, or a sketch only some of whose profiles a feature
/// took — they showed as translucent blue fills and small glyphs in every document that
/// inserts the part (measured 2026-12-04: `Kopf_B` 20 visible sketches, `Joch` 13). Hiding (the
/// light bulb off) changes no feature and no timeline item; every document datum saves is
/// hidden first ([`finish`]).
const SKETCH_JS: &str = "function datumVisibleSketches(d: any): number { let n = 0; for (let i = 0; \
     i < d.allComponents.count; i++) { const sk = d.allComponents.item(i).sketches; for (let j = 0; j \
     < sk.count; j++) if (sk.item(j).isVisible) n++; } return n; } function datumHideSketches(d: \
     any): number { let n = 0; for (let i = 0; i < d.allComponents.count; i++) { const sk = \
     d.allComponents.item(i).sketches; for (let j = 0; j < sk.count; j++) { const s: any = \
     sk.item(j); if (s.isLightBulbOn) { s.isLightBulbOn = false; n++; } } } return n; }";

/// Whether part design `d` lost its link to the parameters document (JavaScript, FUSION.md
/// §13.7): its derive feature says `reference not found`, right after opening already. A whole
/// link reads `InternalValidationError : doc` until an update loads the document (measured
/// 2026-12-23 in the cloud, 2026-12-22 in a desktop Fusion).
const LOST_JS: &str = "function datumLost(d: any): boolean { const D = \
     adsk.fusion.DeriveFeature.classType(); for (let i = 0; i < d.timeline.count; i++) { const e: \
     any = d.timeline.item(i).entity; if (e && e.objectType === D) try { void e.documentReference; \
     } catch (err) { if (String(err).indexOf('reference not found') >= 0) return true; } } return \
     false; } ";

/// What a scan reads of an open design `d` (JavaScript, with [`LOST_JS`]): its datum
/// attributes, its signature now, its build marks and visible sketches, whether its link to the
/// parameters is lost; and whether document `doc` uses an older version of one it references.
/// A save records the same row ([`scan_cache`]).
const ROW_JS: &str = "function datumRow(d: any, sig?: string): any { const g = (n: string) => { const a = d ? \
     d.attributes.itemByName('datum', n) : null; return a ? a.value : null; }; const row: any = { \
     key: g('key'), fp: g('fp'), structure: g('structure'), sig: g('sig'), parts: g('parts'), \
     export: g('export'), parameters: g('parameters'), scope: g('scope'), rule: g('folder'), \
     folders: g('folders') }; try { const marks = JSON.parse(g('marks') || 'null'); if \
     (Array.isArray(marks) && marks.length && marks.every((m: any, i: number) => Array.isArray(m) \
     && m[0] === i && typeof m[1] === 'string' && Number.isInteger(m[2]))) { row.groups = \
     marks.length; row.first = marks[0][1]; } } catch (e) { /* no usable marks */ } row.vis = d ? \
     datumVisibleSketches(d) : 0; if (d && row.sig) { row.sig_now = sig || datumSig(d, row); row.lost = \
     datumLost(d); } return row; } \
     function datumOutdated(doc: any): boolean { try { for (let i = 0; i < \
     doc.documentReferences.count; i++) if (doc.documentReferences.item(i).isOutOfDate) return \
     true; } catch (e) { /* open as another document's reference: none of its own read */ } return \
     false; } function datumUses(d: any): boolean { if (d.rootComponent.occurrences.count) return \
     true; const D = adsk.fusion.DeriveFeature.classType(); for (let i = 0; i < d.timeline.count; \
     i++) { const e: any = d.timeline.item(i).entity; if (e && e.objectType === D) return true; } \
     return false; } function datumRefs(doc: any): any { try { const out: any[] = []; const add = \
     (id: string, v: number) => { if (id.indexOf('urn:') !== 0 || !Number.isInteger(v)) throw new \
     Error('not saved'); out.push([id, v]); }; for (let i = 0; i < doc.documentReferences.count; \
     i++) { const r = doc.documentReferences.item(i); add(r.dataFile.id, r.version); } if \
     (!out.length && datumUses(doc.products.itemByProductType('DesignProductType'))) { const c = \
     doc.dataFile.childReferences; for (let i = 0; i < c.count; i++) add(c.item(i).id, \
     c.item(i).versionNumber); if (!out.length) return null; } return out; } catch (e) { return \
     null; } }";

/// What names file `x`'s current version for [`scan_cache`] (JavaScript); `''` when it is not
/// the latest one or uses an older version of a document it references.
const REVISION_JS: &str = "function datumRevision(app: any, x: any): string { try { if \
     (x.versionId && x.versionNumber === x.latestVersionNumber && x.hasOutofDateChildReferences \
     === false) return app.version + '|' + x.versionId; } catch (e) {} return ''; }";

/// The script closing every open copy of documents `ids`. In the user's own Fusion (`shared`) one
/// with changes that are neither datum's (`sync::LEFTOVER_FN`) nor Fusion's own (`dirty`) stops
/// it before anything is closed (`E0929`): someone changed it since the scan.
fn close_copies_js(ids: &[String], shared: bool, dirty: &[(String, String)]) -> String {
    format!(
        "{LEFTOVER_FN}{opened}function run() {{ const app = adsk.core.Application.get(); const \
         IDS: string[] = [{ids}]; const shut: any[] = [], unsaved: \
         string[] = []; for (let i = 0; i < app.documents.count; i++) {{ const x = \
         app.documents.item(i); const id = x.dataFile ? x.dataFile.id : ''; if (IDS.indexOf(id) \
         < 0) continue; if ({shared} && x.isModified && !datumAsOpened(x) && \
         !datumLeftover(x)) unsaved.push(x.dataFile.name); else shut.push(x); }} if \
         (unsaved.length) throw new Error('{SYNC_MARK}`' + unsaved.join('`, `') + '` was changed \
         in Fusion while the push was running — save or close it, then run the same command again \
         (what this run saved so far stays)'); for (const x of shut) {{ try {{ x.close(false); }} \
         catch (e) {{ /* closed with the assembly that uses it */ if (String(e).indexOf('deleted \
         Object') < 0) throw e; }} }} adsk.result = JSON.stringify({{ ok: true }}); }} run();",
        opened = as_opened_js(dirty),
        ids = ids.iter().map(|i| js_str(i)).collect::<Vec<_>>().join(", "),
    )
}

/// The folder `name` in folder `parent` (the one of that name; none or several refused).
fn find_folder(
    mcp: &mut Mcp,
    session: &str,
    parent: &str,
    name: &str,
) -> Result<String, PushError> {
    let code = format!(
        "function run() {{ const app = adsk.core.Application.get(); const p = \
         app.data.findFolderById({parent}); if (!p) throw new Error('no folder'); const ids: \
         string[] = []; for (let i = 0; i < p.dataFolders.count; i++) if (p.dataFolders.item(i).name \
         === {name}) ids.push(p.dataFolders.item(i).id); adsk.result = JSON.stringify({{ ok: true, \
         ids }}); }} run();",
        parent = js_str(parent),
        name = js_str(name)
    );
    let r = small(mcp, session, "could not read the project's folders", &code)?;
    let ids: Vec<String> = r
        .get("ids")
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default();
    match ids.as_slice() {
        [id] => {
            println!("folder `{name}` ({id})");
            Ok(id.clone())
        }
        [] => Err(PushError(format!(
            "the project has no folder `{name}` (--into names an existing folder; a push without \
             it makes a new one)"
        ))),
        _ => Err(PushError(format!(
            "the project has {} folders named `{name}` — pass the one to update with --folder <id>",
            ids.len()
        ))),
    }
}

/// Read what folder `folder` holds: every document's name, id and version, and — opened
/// invisibly, a few per call — its datum attributes and its signature now.
fn scan(c: &mut Conn, folder: &str) -> Result<Vec<crate::fusion_sync::Found>, PushError> {
    use crate::fusion_sync::Found;
    let list = listed(c, "reading the folder", |c| {
        c.small(
            "could not read the target folder",
            &format!(
                "function run() {{ const app = adsk.core.Application.get(); const f = \
                 app.data.findFolderById({folder}); if (!f) throw new Error('no folder'); const out: \
                 any[] = []; for (let i = 0; i < f.dataFiles.count; i++) {{ const x = \
                 f.dataFiles.item(i); out.push([x.id, x.name, x.latestVersionNumber, \
                 x.fileExtension, '', {VERSION_JS}]); }} adsk.result = JSON.stringify({{ ok: true, \
                 files: out, {SESSION_JS} }}); }} \
                 run();",
                folder = js_str(folder)
            ),
        )
    })?;
    let mut found: Vec<Found> = Vec::new();
    for f in list
        .get("files")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let g = |k: usize| f.get(k).and_then(Value::as_str).unwrap_or("").to_string();
        if g(3) != "f3d" {
            continue; // a drawing, a STEP upload: no design
        }
        found.push(Found {
            id: g(0),
            name: g(1),
            version: f.get(2).and_then(Value::as_u64).unwrap_or(0),
            ..Found::default()
        });
    }
    read_found(c, found, &Listing::of(&list))
}

/// The script naming every document open in the session with UNSAVED changes whose file is
/// one of `keys` — `DataFile.id`s, or with `by_name` file names (`adsk.result` = `{ ok,
/// unsaved: [names], closed: [names] }`). A copy that is datum's own unfinished work (stamped
/// `datum` / `work` or `datum` / `rebuild` at its file's latest version, `sync::LEFTOVER_FN`: a
/// run in this session stopped while changing it — a part wiped for its rebuild, an update or a
/// check step that failed) is `closed` unsaved — the saved version is what datum works from —
/// but, except with `beside`, only when no other copy is refused: anyone else's unsaved changes
/// are `unsaved` and stay open.
fn unsaved_js(keys: &[String], by_name: bool, beside: bool) -> String {
    let keys: Vec<String> = keys.iter().map(|i| js_str(i)).collect();
    format!(
        "{LEFTOVER_FN}function run() {{ const app = adsk.core.Application.get(); const KEYS: \
         string[] = [{}]; const unsaved: string[] = [], left: any[] = [], closed: string[] = []; \
         for (let i = 0; i < app.documents.count; i++) {{ const x = app.documents.item(i); if \
         (!x.dataFile || KEYS.indexOf(x.dataFile.{field}) < 0 || !x.isModified) continue; if \
         (datumLeftover(x)) left.push(x); else unsaved.push(x.dataFile.name); }} if \
         ({when}) for (const x of left) {{ closed.push(x.dataFile.name); x.close(false); \
         }} adsk.result = JSON.stringify({{ ok: true, unsaved, closed }}); }} run();",
        keys.join(", "),
        field = if by_name { "name" } else { "id" },
        when = if beside { "true" } else { "!unsaved.length" },
    )
}

/// Refuse (`E0929`) a reply of [`unsaved_js`] naming someone's unsaved changes; else name the
/// copies of datum's own unfinished work it closed.
fn check_unsaved(r: &Value) -> Result<(), PushError> {
    refuse_unsaved(&unsaved_names(r))?;
    for n in names_of(r, "closed") {
        println!(
            "note: closed datum's own unfinished copy of `{n}` unsaved (an earlier run in this \
             session stopped while changing it; the saved version is untouched)"
        );
    }
    Ok(())
}

/// The names an [`unsaved_js`] reply lists as unsaved, sorted, each once.
fn unsaved_names(r: &Value) -> Vec<String> {
    names_of(r, "unsaved")
}

/// The names a reply lists under `key`, sorted, each once.
fn names_of(r: &Value, key: &str) -> Vec<String> {
    let mut names: Vec<String> = r
        .get(key)
        .and_then(Value::as_array)
        .map(|a| {
            a.iter()
                .filter_map(Value::as_str)
                .map(str::to_string)
                .collect()
        })
        .unwrap_or_default();
    names.sort();
    names.dedup();
    names
}

/// `E0929` when a document of the push is open in the session with unsaved changes
/// (`unsaved`: their names): datum never discards an edit, nor plans from an unsaved copy.
fn refuse_unsaved(unsaved: &[String]) -> Result<(), PushError> {
    if unsaved.is_empty() {
        return Ok(());
    }
    let each: Vec<String> = unsaved
        .iter()
        .map(|n| format!("document `{n}` has unsaved changes in Fusion — save or close it first"))
        .collect();
    Err(PushError(format!(
        "{SYNC_MARK}{} (datum never closes a document with unsaved changes: that would discard \
         them; nothing changed)",
        each.join("; ")
    )))
}

/// In a folder listing: the version `x` (a `DataFile`) names, `''` when it is not the latest.
const VERSION_JS: &str = "x.versionNumber === x.latestVersionNumber ? x.versionId : ''";
/// Beside a folder listing: Fusion's version and the documents open in the session.
const SESSION_JS: &str = "app: app.version, open: (() => { const o: string[] = []; for (let i = \
     0; i < app.documents.count; i++) { const d = app.documents.item(i); if (d.dataFile) \
     o.push(d.dataFile.id); } return o; })()";

/// A folder listing by `read` without the placeholders of a desktop Fusion's uploads: beside a
/// file it is uploading it lists its local copy (a path for an id), for a while also next to
/// the uploaded one (measured 2026-12-22). One without the uploaded file is waited for: taken
/// as missing, the document would be made a second time.
fn listed(
    c: &mut Conn,
    what: &str,
    mut read: impl FnMut(&mut Conn) -> Result<Value, PushError>,
) -> Result<Value, PushError> {
    let mut waits = 0;
    loop {
        let mut list = retry(c, what, &mut read)?;
        let open = drop_placeholders(&mut list);
        if open.is_empty() {
            return Ok(list);
        }
        if waits == MAX_UPLOAD_WAITS {
            return Err(PushError(format!(
                "Fusion is still uploading {} — look at its job status, then run the same \
                 command again",
                open.join(", ")
            )));
        }
        if waits == 0 {
            eprintln!("note: waiting for Fusion to upload {} …", open.join(", "));
        }
        waits += 1;
        pause(UPLOAD_WAIT_SECS);
    }
}

/// How many [`UPLOAD_WAIT_SECS`] waits for a file Fusion is uploading (2 minutes).
const MAX_UPLOAD_WAITS: u32 = 60;
const UPLOAD_WAIT_SECS: u64 = 2;

/// The placeholders in listing `list` (`files`: id, name, …, its folder at 4) taken out; the
/// names of those whose uploaded file is not listed in the same folder.
fn drop_placeholders(list: &mut Value) -> Vec<String> {
    let Some(files) = list["files"].as_array_mut() else {
        return Vec::new();
    };
    let there = |f: &Value| f[0].as_str().is_some_and(|id| id.starts_with("urn:"));
    let (up, local): (Vec<Value>, Vec<Value>) = files.drain(..).partition(there);
    let open = local
        .iter()
        .filter(|l| !up.iter().any(|f| f[1] == l[1] && f[4] == l[4]))
        .map(|l| format!("`{}`", l[1].as_str().unwrap_or("?")))
        .collect();
    *files = up;
    open
}

/// What a folder listing says of the versions of its documents: enough to know that one is
/// what datum last read or saved, without asking Autodesk's server about each document (its
/// `hasOutofDateChildReferences` takes 0.3 s, `findFileById` 0.25 s, measured 2026-12-22).
#[derive(Debug, Default)]
struct Listing {
    app: String,
    open: Vec<String>,
    /// By id: the latest version number and the version's id.
    files: std::collections::BTreeMap<String, (u64, String)>,
}

impl Listing {
    fn of(list: &Value) -> Listing {
        let text = |v: &Value| v.as_str().unwrap_or("").to_string();
        let rows = |k: &str| list[k].as_array().cloned().unwrap_or_default();
        Listing {
            app: text(&list["app"]),
            open: rows("open").iter().map(text).collect(),
            files: rows("files")
                .iter()
                .map(|f| (text(&f[0]), (f[2].as_u64().unwrap_or(0), text(&f[5]))))
                .collect(),
        }
    }

    /// Whether `row` (a scan's or a save's) is document `id` as it is now: the same version,
    /// not open, and every document it uses listed here at the version it uses.
    fn confirms(&self, id: &str, row: &Value) -> bool {
        let Some((_, version)) = self.files.get(id) else {
            return false;
        };
        let refs = row["refs"].as_array();
        !version.is_empty()
            && !self.app.is_empty()
            && row["revision"].as_str() == Some(&format!("{}|{version}", self.app))
            && !self.open.iter().any(|o| o == id)
            && refs.is_some_and(|r| {
                r.iter().all(|r| {
                    let used = r[0].as_str().and_then(|id| self.files.get(id));
                    used.is_some_and(|(latest, _)| r[1].as_u64() == Some(*latest))
                })
            })
    }
}

/// Read every listed design document (`found`: id, name, version, folder) — opened invisibly,
/// a few per call: its datum attributes and its signature now. Sorted deterministically. A
/// document open in the session with unsaved changes is refused ([`refuse_unsaved`]).
fn read_found(
    c: &mut Conn,
    mut found: Vec<crate::fusion_sync::Found>,
    listing: &Listing,
) -> Result<Vec<crate::fusion_sync::Found>, PushError> {
    // Deterministic: by folder, name, then id.
    found.sort_by(|a, b| {
        a.folder
            .cmp(&b.folder)
            .then(a.name.cmp(&b.name))
            .then(a.id.cmp(&b.id))
    });
    // An open copy with unsaved changes is not what the folder holds — and its changes may be
    // someone's work: datum never closes it (that would discard them), it refuses (E0929),
    // also in a dry run. Only datum's OWN unfinished copy (a run in this session that stopped
    // while changing it, `sync::LEFTOVER_FN`) is closed unsaved — a dry run too: the scan reads
    // an open copy as it is. Checked in a call of its own, before any document is opened.
    let all: Vec<String> = found.iter().map(|f| f.id.clone()).collect();
    let r = retry(c, "looking for unsaved changes", |c| {
        c.small(
            "could not read the open documents",
            &unsaved_js(&all, false, false),
        )
    })?;
    check_unsaved(&r)?;
    let cache = scan_cache::Cache::new(c.mcp.files_of());
    let cached: Vec<_> = found.iter().map(|f| cache.load(f)).collect();
    // The listing alone names what datum read or saved last; only the others are asked for.
    let mut rest: Vec<usize> = Vec::new();
    for (i, row) in cached.iter().enumerate() {
        match row {
            Some(r) if listing.confirms(&found[i].id, r) => read_row(&mut found[i], r),
            _ => rest.push(i),
        }
    }
    let mut hits = found.len() - rest.len();
    let mut next = 0;
    while next < rest.len() {
        // Keep the request under the MCP script limit even for a large tree.
        let mut ids = Vec::new();
        let mut bytes = 0;
        for (f, row) in rest[next..].iter().map(|&i| (&found[i], &cached[i])) {
            let key = row
                .as_ref()
                .and_then(|v| v["revision"].as_str())
                .unwrap_or("");
            let item = format!("[{},{}]", js_str(&f.id), js_str(key));
            bytes += item.len() + 2;
            if bytes > 22000 && !ids.is_empty() {
                break;
            }
            ids.push(item);
        }
        let code = format!(
            "{SIG_JS}\n{SKETCH_JS}\n{LOST_JS}{ROW_JS}\n{REVISION_JS}\nfunction run() {{ const app = adsk.core.Application.get(); const IDS: \
             string[][] = [{ids}]; const t0 = Date.now(); const rows: any[] = []; \
             const revision = (x: any): string => datumRevision(app, x); \
             for (const [id, known] of \
             IDS) {{ if (rows.length && Date.now() - t0 > 60000) break; try {{ const file = \
             app.data.findFileById(id); if (!file) throw new Error('no document ' + id); let open: any \
             = null; for (let i = 0; i < app.documents.count; i++) {{ const x = app.documents.item(i); \
             if (x.dataFile && x.dataFile.id === id) open = x; }} const rev = open ? '' : revision(file); \
             if (rev && rev === known) {{ rows.push({{ id, hit: rev }}); continue; }} \
             const doc = open || \
             app.documents.open(file, false); if (!doc) throw new Error('cannot open ' + file.name); \
             const d: any = doc.products.itemByProductType('DesignProductType'); const row: any = {{ id, \
             revision: rev && doc.dataFile && doc.dataFile.id === id && revision(doc.dataFile) === rev ? rev : '', \
             name: file.name, version: file.latestVersionNumber }}; Object.assign(row, datumRow(d)); \
             try {{ row.stale = !!(file as any).hasOutofDateChildReferences; }} catch (e) {{ row.stale = false; }} row.outdated = datumOutdated(doc); row.refs = datumRefs(doc); rows.push(row); if \
             (!open) doc.close(false); }} catch (e) {{ const m = String(e); if (/transport|disconnect|deleted Object|status.isOk/.test(m)) throw e; \
             rows.push({{ id, error: m }}); }} }} adsk.result = JSON.stringify({{ ok: true, rows }}); }} \
             run();",
            ids = ids.join(", ")
        );
        let r = retry(c, "reading the folder's documents", |c| {
            c.small("could not read a document of the folder", &code)
        })?;
        let rows = r
            .get("rows")
            .and_then(Value::as_array)
            .cloned()
            .unwrap_or_default();
        if rows.is_empty() {
            return Err(PushError(
                "reading the folder's documents made no progress".into(),
            ));
        }
        for (offset, reply) in rows.iter().enumerate() {
            let index = rest.get(next + offset).copied().unwrap_or(usize::MAX);
            let f = found
                .get_mut(index)
                .filter(|f| reply["id"] == f.id)
                .ok_or_else(|| {
                    PushError("the folder scan returned an unexpected document".into())
                })?;
            let row = if let Some(hit) = reply.get("hit") {
                hits += 1;
                cached[index]
                    .as_ref()
                    .filter(|v| v["revision"] == *hit)
                    .ok_or_else(|| {
                        PushError("the folder scan returned an unknown revision".into())
                    })?
            } else {
                if let Err(e) = cache.store(f, reply) {
                    eprintln!("note: could not cache Fusion scan of `{}`: {e}", f.name);
                }
                reply
            };
            if let Some(e) = row.get("error").and_then(Value::as_str) {
                // A document that does not open here (an outside assembly whose references
                // cannot load, …): no datum document — never one datum changes.
                println!(
                    "note: `{}` could not be read ({}) — treated as a document outside datum",
                    f.name,
                    e.chars().take(160).collect::<String>()
                );
                continue;
            }
            read_row(f, row);
        }
        next += rows.len();
    }
    if hits > 0 {
        println!("scan: reused {hits} of {} saved document(s)", found.len());
    }
    Ok(found)
}

/// What a scan or a save read of document `f` ([`ROW_JS`]).
fn read_row(f: &mut crate::fusion_sync::Found, row: &Value) {
    let s = |k: &str| row.get(k).and_then(Value::as_str).map(str::to_string);
    let flag = |k: &str| row.get(k).and_then(Value::as_bool).unwrap_or(false);
    f.key = s("key");
    f.fp = s("fp");
    f.structure = s("structure");
    f.layout = s("layout");
    f.first_mark = s("first");
    f.groups = row.get("groups").and_then(Value::as_u64);
    f.sig = s("sig");
    f.sig_now = s("sig_now");
    f.parts = s("parts");
    f.export = s("export");
    f.parameters = s("parameters");
    f.scope = s("scope");
    f.rule = s("rule");
    f.ledger = s("folders").map(|l| ledger_ids(&l)).unwrap_or_default();
    f.stale = flag("stale");
    f.visible_sketches = row.get("vis").and_then(Value::as_u64).unwrap_or(0);
    f.outdated = flag("outdated");
    f.lost = flag("lost");
}

/// Open document `id` (visible, active). In the user's own Fusion a copy already open with
/// someone's changes is refused (`E0929`).
fn open_by_id(c: &mut Conn, id: &str) -> Result<(), PushError> {
    let r = c.small("could not open a document", &open_js(id, c.mcp.desktop))?;
    if let Some(sig) = r["dirty"].as_str() {
        c.dirty.retain(|(d, _)| d != id);
        c.dirty.push((id.to_string(), sig.to_string()));
    }
    Ok(())
}

fn open_js(id: &str, shared: bool) -> String {
    format!(
        "{LEFTOVER_FN}{SIG_JS} function run() {{ const app = adsk.core.Application.get(); let doc: \
         any = null; for (let i = 0; i < app.documents.count; i++) {{ const x = app.documents.item(i); if \
         (x.dataFile && x.dataFile.id === {id}) doc = x; }} const was = !!doc; if ({shared} && doc \
         && doc.isModified && !datumLeftover(doc)) throw new Error('{SYNC_MARK}`' + \
         doc.dataFile.name + '` has unsaved changes in Fusion — save or close it, then run the \
         same command again'); if (!doc) {{ const file = \
         app.data.findFileById({id}); if (!file) throw new Error('no document ' + {id}); doc = \
         app.documents.open(file, true); }} if (!doc) throw new Error('cannot open ' + {id}); \
         doc.activate(); const d: any = doc.products.itemByProductType('DesignProductType'); \
         adsk.result = JSON.stringify({{ ok: true, dirty: !was && doc.isModified && d ? datumSig(d) \
         : null }}); }} run();",
        id = js_str(id)
    )
}

/// Close every open copy of document `id` ([`close_copies_js`]).
fn close_by_id(c: &mut Conn, id: &str) -> Result<(), PushError> {
    let ids = [id.to_string()];
    let js = close_copies_js(&ids, c.mcp.desktop, &c.dirty);
    c.small("could not close a document", &js)?;
    c.dirty.retain(|(d, _)| d != id);
    Ok(())
}

/// How [`finish`] saves the active document.
enum Save<'a> {
    /// A new document `name` in folder `folder` (an id).
    New { name: &'a str, folder: &'a str },
    /// A new version, described `what`, of document `id` at version `before`.
    Version {
        id: &'a str,
        before: u64,
        what: &'a str,
    },
}

impl Save<'_> {
    fn target(&self) -> Ours<'_> {
        match self {
            Save::New { .. } => Ours::New,
            Save::Version { id, .. } => Ours::Saved(id),
        }
    }
}

/// Stamp the ACTIVE document with its datum identity, fingerprints (`parts`: an assembly's
/// parts hash, or what is known of a part's faces, `Found::parts`) and its signature now, give its
/// file `name`, save and close it: the new
/// version's number. `extra`: more datum attributes (a `None` value removes one) — a tree
/// push's `scope`, `folder` (the rule's folder) and the assembly's `folders` ledger
/// (FUSION.md §15). A desktop Fusion does all of it in one call and uploads the document in
/// the background: [`settle`] before anything opens or references it.
fn finish(
    c: &mut Conn,
    w: &crate::fusion_sync::Wanted,
    parts: Option<&str>,
    extra: &[(&str, Option<String>)],
    save: Save<'_>,
) -> Result<u64, PushError> {
    if c.mcp.desktop {
        let (up, then) = desktop::save_and_close(&save);
        let r = c.small(
            "could not save the document",
            &stamp_js(w, parts, extra, &c.ours(save.target()), &then),
        )?;
        c.uploads
            .push((up, r.get("row").cloned().unwrap_or_default()));
        return Ok(match save {
            Save::New { .. } => 1,
            Save::Version { before, .. } => before + 1,
        });
    }
    c.small(
        "could not stamp the document",
        &stamp_js(w, parts, extra, "", ""),
    )?;
    let v = match save {
        Save::New { name, folder } => save_new(c, name, folder).map(|_| 1)?,
        Save::Version { id, before, what } => save_version(c, id, before, what)?,
    };
    close_active(c)?;
    Ok(v)
}

/// [`finish`] of the new parameters document `w` in folder `folder`: its id. It is in the cloud
/// then — every part derives from it.
fn save_new_params(
    c: &mut Conn,
    w: &crate::fusion_sync::Wanted,
    extra: &[(&str, Option<String>)],
    folder: &str,
) -> Result<String, PushError> {
    if !c.mcp.desktop {
        c.small(
            "could not stamp the document",
            &stamp_js(w, None, extra, "", ""),
        )?;
        let id = save_new(c, &w.name, folder)?;
        close_active(c)?;
        return Ok(id);
    }
    let name = &w.name;
    finish(c, w, None, extra, Save::New { name, folder })?;
    let id = settle(c)?.pop();
    id.ok_or_else(|| PushError(format!("`{name}` was saved without an id")))
}

/// The script of [`finish`]'s stamp. A saved document is marked as datum's work FIRST
/// (`sync::WORK_FN`): a run that stops before its save leaves datum's own copy, which the next
/// run closes unsaved instead of refusing it. `ours` ([`Conn::ours`]) runs first: the document
/// is made active, whatever the user looks at. `then`: JavaScript run at the end (`app`, `doc`);
/// the reply's `row` is what a scan of the document as it is then would read ([`ROW_JS`]).
fn stamp_js(
    w: &crate::fusion_sync::Wanted,
    parts: Option<&str>,
    extra: &[(&str, Option<String>)],
    ours: &str,
    then: &str,
) -> String {
    let opt = |v: Option<&str>| v.map_or("null".to_string(), js_str);
    let extra_js: String = extra
        .iter()
        .map(|(k, v)| format!("set({}, {}); ", js_str(k), opt(v.as_deref())))
        .collect();
    format!(
        "{SIG_JS}\n{SKETCH_JS}\n{LOST_JS}{ROW_JS}\n{WORK_FN}{ours}function run() {{ const app = \
         adsk.core.Application.get(); const doc = app.activeDocument; const d: any = \
         doc.products.itemByProductType('DesignProductType'); if (!d) throw new Error('the active \
         document is no design'); datumWork(doc); const set = (k: string, v: any) => {{ if (v === \
         null) {{ const a = d.attributes.itemByName('datum', k); if (a) a.deleteMe(); }} else \
         d.attributes.add('datum', k, v); }}; set('key', {key}); set('fp', {fp}); set('structure', \
         {st}); set('parts', {parts}); {extra_js}const hidden = datumHideSketches(d); \
         const lay: any = {{}}; const sig = datumSig(d, lay); d.attributes.add('datum', 'sig', sig); const N = {name}; let renamed = false; if \
         (doc.dataFile && N && doc.dataFile.name !== N) {{ doc.dataFile.name = N; renamed = true; }} \
         const row = datumRow(d, sig); row.layout = lay.layout; row.outdated = datumOutdated(doc); \
         row.refs = datumRefs(doc); {then}adsk.result = \
         JSON.stringify({{ ok: true, renamed, hidden, row }}); }} run();",
        key = js_str(&w.key),
        fp = js_str(&w.fp),
        st = js_str(&w.structure),
        parts = opt(parts),
        name = js_str(&w.name),
    )
}

/// The latest version number of document `id` (0: unknown).
fn version_of(c: &mut Conn, id: &str) -> u64 {
    c.small(
        "could not read a document's version",
        &format!(
            "function run() {{ const f = adsk.core.Application.get().data.findFileById({id}); \
             adsk.result = JSON.stringify({{ ok: true, v: f ? f.latestVersionNumber : 0 }}); }} \
             run();",
            id = js_str(id)
        ),
    )
    .ok()
    .and_then(|r| r.get("v").and_then(Value::as_u64))
    .unwrap_or(0)
}

/// Save the ACTIVE document (document `id`, at version `before`) as a new version, described
/// `what` — idempotent: a save whose reply was lost but that made the version counts, a lost
/// save is sent once more.
fn save_version(c: &mut Conn, id: &str, before: u64, what: &str) -> Result<u64, PushError> {
    for attempt in 0..3 {
        let r = c.mcp.tool(
            "invoke_fusion",
            json!({
                "engine_session_id": c.session,
                "tool": "MCP.Documents",
                "arguments": { "mode": "save", "description": what },
            }),
        );
        // Whatever the reply: the version decides. An earlier save still running (its reply
        // lost by the transport, measured 2026-12-04: 54 s) is waited for longer.
        let busy = matches!(&r, Err(PushError(m)) if m.contains("still running an earlier call"));
        for _ in 0..(if busy { 36 } else { 6 }) {
            let v = version_of(c, id);
            if v > before {
                return Ok(v);
            }
            pause(5);
        }
        match r {
            Err(PushError(m)) if !transient(&m) => return Err(PushError(m)),
            Err(PushError(m)) => eprintln!("note: saving: {m} — saving again ({})", attempt + 1),
            Ok(_) => eprintln!(
                "note: the save made no new version — saving again ({})",
                attempt + 1
            ),
        }
    }
    Err(PushError(format!(
        "the document {id} was not saved (still at version {before})"
    )))
}

/// Save the ACTIVE (new) document as `name` into `folder` — idempotent: when the reply was
/// lost, a file of that name in the folder that the active document is saved as counts.
fn save_new(c: &mut Conn, name: &str, folder: &str) -> Result<String, PushError> {
    for attempt in 0..3 {
        let r = save_as(&mut c.mcp, &c.session, name, folder, "");
        // A save whose reply the transport lost may still be running: read the result only
        // once the session takes calls again (never a second saveAs beside it).
        let mut saved = None;
        for _ in 0..36 {
            match c.small(
                "could not read the saved document",
                "function run() { const d = adsk.core.Application.get().activeDocument; \
                 adsk.result = JSON.stringify({ ok: true, id: d.dataFile ? d.dataFile.id : null, \
                 name: d.dataFile ? d.dataFile.name : null }); } run();",
            ) {
                Ok(v) => {
                    saved = Some(v);
                    break;
                }
                Err(PushError(m)) if m.contains("still running an earlier call") => {
                    pause(5);
                }
                Err(_) => break,
            }
        }
        if let Some(id) = saved
            .as_ref()
            .filter(|v| v.get("name").and_then(Value::as_str) == Some(name))
            .and_then(|v| v.get("id").and_then(Value::as_str))
        {
            return Ok(id.to_string());
        }
        match r {
            Err(PushError(m)) if !transient(&m) => return Err(PushError(m)),
            Err(PushError(m)) => eprintln!("note: saving `{name}`: {m} — again ({})", attempt + 1),
            Ok(_) => eprintln!("note: `{name}` is not saved yet — again ({})", attempt + 1),
        }
        pause(5);
    }
    Err(PushError(format!(
        "`{name}` could not be saved into the folder"
    )))
}

/// Every save of this run is in the cloud: the documents' ids, in the order they were saved
/// (a desktop Fusion uploads in the background; the cloud's saves are there when they return).
/// What each holds is kept for the next scan, which need not open it then.
fn settle(c: &mut Conn) -> Result<Vec<String>, PushError> {
    let (ups, rows): (Vec<_>, Vec<_>) = std::mem::take(&mut c.uploads).into_iter().unzip();
    let done = desktop::settle(&mut c.mcp, &ups)?;
    let cache = scan_cache::Cache::new(c.mcp.files_of());
    for (d, row) in done.iter().zip(rows) {
        cache.store_saved(d, row);
    }
    Ok(done.into_iter().map(|d| d.id).collect())
}

/// Close the ACTIVE document (unsaved changes dropped).
fn close_active(c: &mut Conn) -> Result<(), PushError> {
    c.small(
        "could not close the document",
        "function run() { adsk.core.Application.get().activeDocument.close(false); adsk.result = \
         JSON.stringify({ ok: true }); } run();",
    )?;
    Ok(())
}

/// The in-place EDIT of part document `id` (FUSION.md §14.3): the part's scripts `order` build
/// it afresh in a SCRATCH document (the parameters document `params` open for the derive;
/// stamped `datum` / `scratch` as it is made), then — the parameters document closed — its `edit`
/// script gives the existing document the scratch build's values where both timelines have the
/// same structure, checks it and re-points its joint origins; the scratch document is closed.
/// `Some(reply)`: edited (the document open, active, not saved); `None`: it does not follow
/// by an edit (another structure, or a datum check) — closed unsaved, to be rebuilt. An error
/// with [`CHECK_MARK`]: the scratch build fails the part's own check, and both are closed.
fn edit_part(
    c: &mut Conn,
    id: &str,
    order: &[PathBuf],
    edit: &Path,
    params: &Option<String>,
) -> Result<Option<Value>, PushError> {
    use datum_param::targets::fusion::sync::{DOC_ID_MARK, NEW_DOC, SCRATCH_MARK};
    let token = format!("scratch {id}");
    close_scratch(c, &token)?;
    // The part is opened BEFORE the parameters document, which the scratch build then keeps
    // open: opened after it, a part saved for the first time since its build loses its link
    // to it without a word (measured in a desktop Fusion and in the cloud, FUSION.md §13.7).
    let held: Vec<String> = c.params_open.take().into_iter().collect();
    close_marked(c, "parameters", &held)?;
    close_by_id(c, id)?;
    let r = c.small("could not open the part", &open_part_js(id))?;
    if lost_link(&r) {
        return Ok(None);
    }
    if let Some(pid) = params {
        open_by_id(c, pid)?;
        c.params_open = Some(pid.clone());
    }
    // (marked at once: a build that fails is found by its mark, too)
    let scratch = format!("{NEW_DOC} {}", mark_js("scratch", &token));
    if let Err(PushError(m)) = c.run(Ours::New, order, &[(NEW_DOC, &scratch)], "") {
        if m.contains(CHECK_MARK) {
            // (`--keep-going` works on with this session)
            close_scratch(c, &token)?;
            close_by_id(c, id)?;
        }
        return Err(PushError(m));
    }
    // A part reads a derived value only from the saved version of a CLOSED source (§13.6).
    if let Some(pid) = c.params_open.take() {
        close_marked(c, "parameters", &[pid])?;
    }
    let r = run_scripts(
        &mut c.mcp,
        &c.session,
        &c.files,
        &[edit.to_path_buf()],
        1,
        &[(DOC_ID_MARK, id), (SCRATCH_MARK, token.as_str())],
    );
    // the scratch build closed in a call of its own
    close_scratch(c, &token)?;
    match r {
        Ok(v) => {
            open_by_id(c, id)?;
            Ok(Some(v))
        }
        Err(PushError(m)) if !transient(&m) && !engine_lost(&m) => {
            // the script's own message (`datum: not editable: …`, a check, an error)
            let msg = m.split("\"message\":\"").nth(1).unwrap_or(&m);
            let msg = msg.split("datum: not editable: ").nth(1).unwrap_or(msg);
            let why: String = msg
                .split("\\n")
                .next()
                .unwrap_or("")
                .trim_end_matches(['"', '}'])
                .chars()
                .take(300)
                .collect();
            println!("  not editable in place: {why} — rebuilt");
            close_by_id(c, id)?;
            Ok(None)
        }
        Err(e) => Err(e),
    }
}

/// The most bytes of one script: the cloud's transport fails on more than ~30 KB, a desktop
/// Fusion ran every size up to 500 KB (refused at 2 MB, FUSION.md §13.7).
const LOCAL_CALL_BYTES: usize = 200_000;

fn call_bytes(desktop: bool) -> usize {
    let default = if desktop {
        LOCAL_CALL_BYTES
    } else {
        datum_param::targets::fusion::MAX_CALL_BYTES
    };
    let set = std::env::var("DATUM_FUSION_CALL_BYTES").ok();
    set.and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(default)
        .saturating_sub(512)
}

/// The scripts `order` of a part's build for a desktop Fusion: the stages an export cut for the
/// cloud as the ONE script they were cut from (`readable`, the RESUME file: the part's whole
/// build with its marks), minified, written into `dir`, when that is at most `max` bytes.
/// `order` itself otherwise, or when it runs more than stages. Every call costs half a second
/// before it starts.
fn joined(
    files: &Files,
    order: Vec<PathBuf>,
    readable: Option<&Path>,
    max: usize,
    dir: &Path,
) -> Result<Vec<PathBuf>, PushError> {
    let name = |p: &Path| p.file_name().and_then(|n| n.to_str()).map(str::to_string);
    let (Some((main, stages)), Some(readable)) = (order.split_last(), readable) else {
        return Ok(order);
    };
    let staged = |p: &PathBuf| name(p).is_some_and(|n| n.contains(".stage-"));
    let Some(main) = name(main).filter(|_| !stages.is_empty() && stages.iter().all(staged)) else {
        return Ok(order);
    };
    let whole = datum_param::targets::fusion::minify::minify(&files.text(readable)?);
    if whole.len() > max {
        return Ok(order);
    }
    let one = dir.join(format!("{}.whole.ts", main.trim_end_matches(".ts")));
    std::fs::write(&one, whole)?;
    Ok(vec![one])
}

/// A RESUMED rebuild of part document `id` (FUSION.md §14.3): its build's group marks (`datum`
/// / `marks`: each group's hash and timeline position) compared with the export's
/// (`readable`, the part's marked build script): the timeline is kept up to the first group
/// that changed — every face an unchanged group made stays the entity an outside joint holds —
/// and everything after it deleted (the joint origins kept, detached), the document left open
/// for the build's remaining groups. `Some(scripts)`: the stage scripts that build them (in
/// the export's directory); `None`: nothing to keep (the first group changed, no marks, the
/// rest does not split) — the document untouched, to be rebuilt whole.
fn resume_part(
    c: &mut Conn,
    id: &str,
    readable: &Path,
    identity: &str,
) -> Result<Option<Vec<PathBuf>>, PushError> {
    use datum_param::targets::fusion::{minify::minify, stages};
    let text = c.files.text(readable)?;
    let hashes = stages::mark_hashes(&text);
    if hashes.len() < 2 {
        return Ok(None);
    }
    close_by_id(c, id)?;
    let r = c.small("could not read the part's build marks", &open_part_js(id))?;
    if lost_link(&r) {
        return Ok(None);
    }
    let marks: Vec<(u64, String, u64)> = r
        .get("marks")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
        .filter_map(|m| {
            Some((
                m.get(0)?.as_u64()?,
                m.get(1)?.as_str()?.to_string(),
                m.get(2)?.as_u64()?,
            ))
        })
        .collect();
    let Some((from, pos)) = resume_point(&hashes, &marks) else {
        return Ok(None);
    };
    let max = call_bytes(c.mcp.desktop);
    let Some(scripts) = stages::resume_stages(&text, from, max, &|s: &str| minify(s).len()) else {
        return Ok(None);
    };
    let trimmed = c.small(
        "could not clear the part after its unchanged groups",
        &format!(
            "{CLEAR_JS}{ours}function run() {{ const app = adsk.core.Application.get(); const d: any = \
             app.activeProduct; const root = d.rootComponent, tl = d.timeline; const POS = {pos}; \
             tl.moveToEnd(); for (let i = 0; i < root.jointOrigins.count; i++) {{ const j: any = \
             root.jointOrigins.item(i); j.timelineObject.rollTo(true); j.geometry = \
             adsk.fusion.JointGeometry.createByPoint(root.originConstructionPoint); try {{ \
             j.zAxisEntity = null; }} catch (e) {{}} try {{ j.xAxisEntity = null; }} catch (e) {{}} \
             j.isFlipped = false; j.angle.expression = '0 deg'; j.offsetX.expression = '0 mm'; \
             j.offsetY.expression = '0 mm'; j.offsetZ.expression = '0 mm'; tl.moveToEnd(); }} let \
             removed = datumClear(d, POS); for (let i = tl.count - 1; i >= POS; i--) {{ const e: any = \
             tl.item(i).entity; if (e && e.objectType === adsk.fusion.JointOrigin.classType()) \
             continue; if (!e || !e.deleteMe()) throw new Error('cannot delete timeline item ' + \
             tl.item(i).name); removed++; }} let mk = tl.count; for (let i = 0; i < tl.count; i++) \
             {{ const e: any = tl.item(i).entity; if (e && e.objectType === \
             adsk.fusion.JointOrigin.classType()) {{ mk = i; break; }} }} if (mk !== POS) throw new \
             Error('the timeline before the kept groups is not the build: ' + mk + ' items, marks \
             say ' + POS); tl.markerPosition = mk; for (let i = d.attributes.count - 1; i >= 0; i--) \
             {{ const a = d.attributes.item(i); if (a.groupName === 'datum' && ['stage', \
             'rebuild'].indexOf(a.name) >= 0) a.deleteMe(); }} d.attributes.add('datum', 'export', \
             {ident}); d.attributes.add('datum', 'stage', '1'); adsk.result = JSON.stringify({{ ok: \
             true, kept: POS, removed }}); }} run();",
            ours = c.ours(Ours::Saved(id)),
            ident = js_str(identity)
        ),
    )?;
    println!(
        "  resumed at mark {from} of {}: timeline kept up to item {pos} ({})",
        hashes.len(),
        trimmed
    );
    let stem = readable
        .file_name()
        .and_then(|f| f.to_str())
        .unwrap_or("part.resume.ts")
        .trim_end_matches(".ts")
        .to_string();
    let mut paths = Vec::new();
    for (k, sc) in scripts.iter().enumerate() {
        let p = readable.with_file_name(format!("{stem}-{:02}.ts", k + 1));
        let text = minify(sc);
        std::fs::write(&p, &text)?;
        // (Another try may resume elsewhere.)
        c.files.put(p.clone(), text);
        paths.push(p);
    }
    Ok(Some(paths))
}

/// Whether [`open_part_js`]'s reply `r` says that the part lost its link to the parameters
/// document.
fn lost_link(r: &Value) -> bool {
    let lost = r["lost"].as_bool() == Some(true);
    if lost {
        println!("  its link to the parameters document is lost — rebuilt with a new one");
    }
    lost
}

/// Where a resumed rebuild starts ([`resume_part`]): the group `from` whose mark is the last
/// equal one of the build's group hashes `hashes` and the document's `marks` (group, hash,
/// timeline position) — a mark's hash is the build BEFORE it — and its timeline position.
/// `None` when nothing is kept: no mark equal, or only the FIRST group's (its stage is the
/// build's start, which makes a new document — the part is rebuilt whole in its own
/// document instead, measured 2026-12-17: the Zentrifuge's lid resumed at mark 0 built a
/// second, unsaved document and its save failed `document must be saved with saveAs first`).
fn resume_point(hashes: &[String], marks: &[(u64, String, u64)]) -> Option<(usize, u64)> {
    let mut from = 0usize;
    while from < hashes.len()
        && marks
            .get(from)
            .is_some_and(|(g, h, _)| *g == from as u64 && *h == hashes[from])
    {
        from += 1;
    }
    if from < 2 {
        return None;
    }
    let from = from - 1;
    marks.get(from).map(|&(_, _, pos)| (from, pos))
}

/// Close every open scratch build stamped `token` (unsaved), and what else this run made and did not
/// save.
fn close_scratch(c: &mut Conn, token: &str) -> Result<(), PushError> {
    c.small(
        "could not close the scratch build",
        &format!(
            "function run() {{ const app = adsk.core.Application.get(); const ds: any[] = []; for \
             (let i = 0; i < app.documents.count; i++) {{ const x = app.documents.item(i); const d: \
             any = x.products.itemByProductType('DesignProductType'); if (!d || x.dataFile) continue; \
             const a = d.attributes.itemByName('datum', 'scratch'), r = \
             d.attributes.itemByName('datum', 'run'); if ((a && a.value === {t}) || (r && r.value \
             === {run})) ds.push(x); }} for (const x of ds) x.close(false); adsk.result = \
             JSON.stringify({{ ok: true, closed: ds.length }}); }} run();",
            t = js_str(token),
            run = js_str(&c.run)
        ),
    )?;
    Ok(())
}

/// Document `id` of a part whose timeline is kept (the first script of [`resume_part`] and of
/// [`edit_part`]) opened, its references brought up to date, marked as datum's work
/// (`sync::WORK_FN`: the next call changes it), its build marks read. `lost`: its link to the
/// parameters document is gone (FUSION.md §13.7); only a rebuild makes a new one.
fn open_part_js(id: &str) -> String {
    format!(
        "{WORK_FN}{LOST_JS}function run() {{ const app = adsk.core.Application.get(); const file = \
         app.data.findFileById({id}); if (!file) throw new Error('no document ' + {id}); const doc \
         = app.documents.open(file, true); if (!doc) throw new Error('cannot open ' + file.name); \
         doc.activate(); datumWork(doc); doc.updateAllReferences(); datumWork(app.activeDocument); \
         const d: any = app.activeDocument.products.itemByProductType('DesignProductType'); const a \
         = d.attributes.itemByName('datum', 'marks'); adsk.result = JSON.stringify({{ ok: true, \
         lost: datumLost(d), marks: a ? JSON.parse(a.value) : [] }}); }} run();",
        id = js_str(id)
    )
}

/// The first script of [`wipe_part`]: document `id` opened, its references brought up to date,
/// marked as datum's work (`sync::WORK_FN`), every joint origin detached and every other
/// timeline item deleted. A detached joint origin sits on the origin point with the
/// component's construction axes: Fusion refuses a `null` axis, and an axis on a sketch line
/// the wipe deletes leaves the joint origin broken (`InternalValidationError : entity` when it
/// is re-pointed onto an edge).
fn wipe_part_js(id: &str) -> String {
    format!(
        "{WORK_FN}{CLEAR_JS}function run() {{ const app = adsk.core.Application.get(); const file = \
         app.data.findFileById({id}); if (!file) throw new Error('no document ' + {id}); const doc \
         = app.documents.open(file, true); if (!doc) throw new Error('cannot open ' + file.name); \
         doc.activate(); datumWork(doc); doc.updateAllReferences(); datumWork(app.activeDocument); \
         const d: any = app.activeDocument.products.itemByProductType('DesignProductType'); \
         const root = d.rootComponent, tl = d.timeline; tl.moveToEnd(); let kept = 0; for (let i = \
         0; i < root.jointOrigins.count; i++) {{ const j: any = root.jointOrigins.item(i); \
         j.timelineObject.rollTo(true); j.geometry = \
         adsk.fusion.JointGeometry.createByPoint(root.originConstructionPoint); \
         j.zAxisEntity = root.zConstructionAxis; j.xAxisEntity = root.xConstructionAxis; \
         if (j.isFlipped) j.isFlipped = false; for (const [p, e] of [[j.angle, '0 deg'], \
         [j.offsetX, '0 mm'], [j.offsetY, '0 mm'], [j.offsetZ, '0 mm']]) if (p.expression !== e) \
         p.expression = e; tl.moveToEnd(); kept++; }} \
         let removed = datumClear(d, 0); for (let i = tl.count - 1; i >= 0; i--) {{ const t = tl.item(i); const e: \
         any = t.entity; if (e && e.objectType === adsk.fusion.JointOrigin.classType()) continue; \
         if (!e || !e.deleteMe()) throw new Error('cannot delete timeline item ' + t.name); \
         removed++; }} if (root.bRepBodies.count) throw new Error('bodies left after clearing the \
         timeline'); adsk.result = JSON.stringify({{ ok: true, kept, removed }}); }} run();",
        id = js_str(id)
    )
}

/// The second script of [`wipe_part`]: every parameter and datum data attribute deleted, the
/// marker at the start, stamped `datum` / `rebuild` = its file's latest version (what
/// `sync::LEFTOVER_FN` recognises: a run that stops before the build leaves datum's copy).
const WIPE_PARAMETERS_JS: &str =
    "function run() { const app = adsk.core.Application.get(); const d: any = \
     app.activeProduct; for (let pass = 0; pass < 6; pass++) { let left = 0, gone = 0; for \
     (let i = d.allParameters.count - 1; i >= 0; i--) { const p = d.allParameters.item(i); if \
     (p.objectType === adsk.fusion.ModelParameter.classType()) continue; left++; if \
     (p.deleteMe()) gone++; } if (!left) break; if (!gone || pass === 5) throw new \
     Error('cannot delete the parameters of the part document'); } for (let i = d.attributes.count \
     - 1; i >= 0; i--) { const a = d.attributes.item(i); if (a.groupName === 'datum_data' || \
     (a.groupName === 'datum' && ['export', 'stage', 'rebuild'].indexOf(a.name) >= 0)) \
     a.deleteMe(); } d.timeline.markerPosition = 0; const df: any = \
     app.activeDocument.dataFile; d.attributes.add('datum', 'rebuild', df ? \
     String(df.latestVersionNumber) : '0'); adsk.result = JSON.stringify({ ok: true }); } run();";

/// `datumClear(d, from)`: every timeline item from index `from` up to the first joint origin
/// deleted at once, as one timeline group (JavaScript). Item by item Fusion recomputes after
/// each one (measured 2026-12-22 in a desktop Fusion, 143 items: 8.7 s against 0.5 s). What it
/// leaves — a range Fusion does not group, helper sketches between joint origins — is the
/// caller's loop to delete. Returns how many items went.
const CLEAR_JS: &str = "function datumClear(d: any, from: number): number { const tl = \
     d.timeline, n = tl.count; let to = from; while (to < n) { const e: any = \
     tl.item(to).entity; if (e && e.objectType === adsk.fusion.JointOrigin.classType()) break; \
     to++; } if (to - from < 2) return 0; try { const g = tl.timelineGroups.add(from, to - 1); if \
     (g) g.deleteMe(true); } catch (e) { /* not groupable: item by item */ } return n - tl.count; \
     } ";

/// Wipe part document `id` for a REBUILD in place (open, active): every joint origin kept
/// but detached (at the component origin), every other timeline item, user parameter and
/// datum data attribute deleted, the marker at the start — the build then inserts before the
/// joint origins and re-points them. Stamped `datum` / `rebuild` (the build checks it).
fn wipe_part(c: &mut Conn, id: &str) -> Result<Value, PushError> {
    // closed in a call of its own: closing and opening in one call can hang the engine
    close_by_id(c, id)?;
    let wiped = c.small(
        "could not clear the document for its rebuild",
        &wipe_part_js(id),
    )?;
    // Then — in a call of its own: a deleted derive's parameters turn into plain ones only
    // after the call — every parameter (the part's and those copies), datum's data
    // attributes; the marker to the start; stamped.
    c.small(
        "could not clear the document's parameters for its rebuild",
        &format!("{}{WIPE_PARAMETERS_JS}", c.ours(Ours::Saved(id))),
    )?;
    Ok(wiped)
}

/// How many parts [`clear_parts`] clears ahead: each stays an open document until it is built.
const MAX_CLEARED: usize = 24;

/// Part documents `ids` cleared for their rebuild in one go ([`wipe_part`] of each, the
/// parameters document closed), left open: the parameters document is then opened once for all
/// of them, not once per part. Only with a desktop Fusion.
fn clear_parts(c: &mut Conn, ids: &[String]) -> Result<Vec<Value>, PushError> {
    let close = close_copies_js(ids, c.mcp.desktop, &c.dirty);
    c.small("could not close a document", &close)?;
    let r = c.small(
        "could not clear the documents for their rebuild",
        &desktop::each_of(ids.iter().map(|id| wipe_part_js(id))),
    )?;
    let out = r.get("all").and_then(Value::as_array).cloned();
    let out = out
        .filter(|a| a.len() == ids.len())
        .ok_or_else(|| PushError(format!("clearing {} documents answered {r}", ids.len())))?;
    // (one call after the wipes: a deleted derive's parameters are plain ones by then)
    let wipe = WIPE_PARAMETERS_JS.trim_end_matches("run();");
    let each: String = ids.iter().map(|id| activate_js(id) + "run(); ").collect();
    c.small(
        "could not clear the documents' parameters for their rebuild",
        &format!("{wipe}{each}"),
    )?;
    Ok(out)
}

/// Make the open document `id` the active one (a JavaScript block); an error when it is not
/// open or Fusion does not switch to it at once.
fn activate_js(id: &str) -> String {
    format!(
        "{{ const app = adsk.core.Application.get(); let t: any = null; for (let i = 0; i < \
         app.documents.count; i++) {{ const x = app.documents.item(i); if (x.dataFile && \
         x.dataFile.id === {id}) t = x; }} if (!t) throw new Error('datum: the document this push \
         works on is not open any more'); t.activate(); const n: any = app.activeProduct; if (!n || \
         !n.parentDocument.dataFile || n.parentDocument.dataFile.id !== {id}) throw new \
         Error('datum: the document this push works on is not the active one'); }} ",
        id = js_str(id)
    )
}

/// The script of [`wipe_assembly`]: marked as datum's work (`sync::WORK_FN`), every joint,
/// occurrence and timeline item deleted, stamped `datum` / `rebuild` = its file's latest
/// version.
fn wipe_assembly_js(id: &str) -> String {
    format!(
        "{WORK_FN}function run() {{ const app = adsk.core.Application.get(); const file = \
         app.data.findFileById({id}); if (!file) throw new Error('no document ' + {id}); const doc \
         = app.documents.open(file, true); if (!doc) throw new Error('cannot open ' + file.name); \
         doc.activate(); datumWork(doc); const d: any = \
         doc.products.itemByProductType('DesignProductType'); \
         const root = d.rootComponent; d.timeline.moveToEnd(); for (const col of [root.joints, \
         root.asBuiltJoints, root.rigidGroups]) for (let i = col.count - 1; i >= 0; i--) \
         col.item(i).deleteMe(); for (let i = root.occurrences.count - 1; i >= 0; i--) \
         root.occurrences.item(i).deleteMe(); const tl = d.timeline; for (let i = tl.count - 1; i \
         >= 0; i--) {{ const e: any = tl.item(i).entity; if (e) e.deleteMe(); }} for (let i = \
         d.attributes.count - 1; i >= 0; i--) {{ const a = d.attributes.item(i); if (a.groupName \
         === 'datum' && ['export', 'rebuild'].indexOf(a.name) >= 0) a.deleteMe(); }} if \
         (root.occurrences.count) throw new Error('occurrences left after clearing the \
         assembly'); d.attributes.add('datum', 'rebuild', doc.dataFile ? \
         String(doc.dataFile.latestVersionNumber) : '0'); adsk.result = JSON.stringify({{ ok: \
         true }}); }} run();",
        id = js_str(id)
    )
}

/// Wipe assembly document `id` for a REBUILD in place: every joint and occurrence and every
/// other timeline item deleted; stamped `datum` / `rebuild`.
fn wipe_assembly(c: &mut Conn, id: &str) -> Result<Value, PushError> {
    // closed in a call of its own: closing and opening in one call can hang the engine
    close_by_id(c, id)?;
    c.small(
        "could not clear the assembly for its rebuild",
        &wipe_assembly_js(id),
    )
}

/// Close what a failed try of a NEW document left open in the user's Fusion: never saved, and
/// marked by this run ([`Conn::new_doc`]). One an earlier run left may have been worked on
/// since: it stays.
fn drop_unsaved(c: &mut Conn) -> Result<(), PushError> {
    if !c.mcp.desktop {
        return Ok(()); // a cloud session ends with the push
    }
    let js = drop_unsaved_js(&c.run);
    c.small("could not close an unfinished document", &js)
        .map(|_| ())
}

fn drop_unsaved_js(run: &str) -> String {
    format!(
        "function run() {{ const ds = adsk.core.Application.get().documents; const shut: any[] = \
         []; for (let i = 0; i < ds.count; i++) {{ const x = ds.item(i); if (x.dataFile) \
         continue; const d: any = x.products.itemByProductType('DesignProductType'); const a = d ? \
         d.attributes.itemByName('datum', 'run') : null; if (a && a.value === {run}) \
         shut.push(x); }} for (const x of shut) x.close(false); adsk.result = JSON.stringify({{ \
         ok: true, closed: shut.length }}); }} run();",
        run = js_str(run)
    )
}

/// After a push that failed: close what it left in the user's own Fusion — the library, the
/// parameters document it opened, new documents it had not saved, saved ones it had changed
/// (datum's own unfinished copies, `sync::LEFTOVER_FN`: the saved versions stay). Anyone else's
/// document stays open. Nothing it cannot close hides why the push failed.
fn clean_up(c: &mut Conn, args: &PushArgs<'_>) {
    if !c.mcp.desktop || args.dry_run {
        return;
    }
    let _ = drop_unsaved(c);
    let _ = close_library(&mut c.mcp, &c.session, c.lib_open);
    if let Some(id) = c.params_open.take() {
        let _ = close_marked(c, "parameters", &[id]);
    }
    let saved = c.own.ids.clone();
    if !saved.is_empty() {
        let _ = c.small(
            "could not close a document",
            &unsaved_js(&saved, false, true),
        );
    }
}

/// The script of [`open_assembly_updated`]: every reference brought up to date, then marked as
/// datum's work (`sync::WORK_FN`) and stamped with the export's `identity`.
fn assembly_refs_js(id: &str, identity: &str) -> String {
    format!(
        "{WORK_FN}function run() {{ const app = adsk.core.Application.get(); const file = \
         app.data.findFileById({id}); if (!file) throw new Error('no document ' + {id}); const \
         doc0 = app.documents.open(file, true); if (!doc0) throw new Error('cannot open ' + \
         file.name); doc0.activate(); datumWork(doc0); let n = 0; for (let pass = 0; pass < 4; pass++) {{ let left \
         = 0; const doc = app.activeDocument; for (let i = 0; i < doc.documentReferences.count; \
         i++) {{ const r = doc.documentReferences.item(i); if (!r.isOutOfDate) continue; left++; \
         try {{ r.getLatestVersion(); n++; }} catch (err) {{ /* again in the next pass */ }} }} if \
         (!left) break; if (pass === 3) throw new Error('datum: reference not updated: ' + \
         doc.name); }} datumWork(app.activeDocument); const d: any = \
         app.activeDocument.products.itemByProductType('DesignProductType'); \
         d.attributes.add('datum', 'export', {identity}); d.computeAll(); adsk.result = \
         JSON.stringify({{ ok: true, updated: n }}); }} run();",
        id = js_str(id),
        identity = js_str(identity)
    )
}

/// The ASSEMBLY of an existing folder opened (document `id`), every reference brought to its
/// latest version one by one, stamped with the export's `identity`, recomputed — then the
/// export's CHECK and MOTION scripts run on it.
fn open_assembly_updated(c: &mut Conn, id: &str, identity: &str) -> Result<Value, PushError> {
    // closed in a call of its own: closing and opening in one call can hang the engine
    close_by_id(c, id)?;
    c.small(
        "could not update the assembly's references",
        &assembly_refs_js(id, identity),
    )
}

/// Rename document `id` to `name` (no new version).
fn rename_file(c: &mut Conn, id: &str, name: &str) -> Result<(), PushError> {
    c.small(
        "could not rename a document",
        &format!(
            "function run() {{ const f = adsk.core.Application.get().data.findFileById({id}); if \
             (!f) throw new Error('no document ' + {id}); f.name = {name}; adsk.result = \
             JSON.stringify({{ ok: true }}); }} run();",
            id = js_str(id),
            name = js_str(name)
        ),
    )?;
    Ok(())
}

// ---------------------------------------------------------------------------------------
// The folder TREE (docs/targets/FUSION.md §15)
// ---------------------------------------------------------------------------------------

/// A push into a folder TREE: its root, the export's tree header, the folders known by path
/// and the ones this run made.
struct TreeRun {
    root: String,
    header: crate::fusion_sync::TreeHeader,
    /// Folder path → id (only paths one folder has).
    ids: std::collections::BTreeMap<String, String>,
    /// The ids of the folders this run made (for the ledger).
    created: Vec<String>,
}

impl TreeRun {
    /// The id of folder `path` below the root, made (parents first) when missing — idempotent:
    /// a child of that name made by a call whose reply was lost is found, not made twice.
    fn ensure(&mut self, c: &mut Conn, path: &str) -> Result<String, PushError> {
        if path.is_empty() {
            return Ok(self.root.clone());
        }
        if let Some(id) = self.ids.get(path) {
            return Ok(id.clone());
        }
        let (par, name) = path.rsplit_once('/').unwrap_or(("", path));
        let parent = self.ensure(c, par)?;
        let code = format!(
            "function run() {{ const app = adsk.core.Application.get(); const p = \
             app.data.findFolderById({parent}); if (!p) throw new Error('no folder ' + {parent}); \
             const ids: string[] = []; for (let i = 0; i < p.dataFolders.count; i++) if \
             (p.dataFolders.item(i).name === {name}) ids.push(p.dataFolders.item(i).id); if \
             (ids.length > 1) throw new Error('{TREE_CONFLICT_MARK}' + ids.length + ' folders ' + \
             {path}); let created = false; let id = ids[0]; if (!id) {{ const f = \
             p.dataFolders.add({name}); if (!f) throw new Error('could not make the folder ' + \
             {path}); id = f.id; created = true; }} adsk.result = JSON.stringify({{ ok: true, id, \
             created }}); }} run();",
            parent = js_str(&parent),
            name = js_str(name),
            path = js_str(path),
        );
        let r = retry(c, "making a folder", |c| {
            c.small("could not make a folder", &code)
        })?;
        let id = r
            .get("id")
            .and_then(Value::as_str)
            .ok_or_else(|| PushError(format!("no folder `{path}` made: {r}")))?
            .to_string();
        if r.get("created").and_then(Value::as_bool) == Some(true) {
            println!("made folder `{path}`");
            self.created.push(id.clone());
        }
        self.ids.insert(path.to_string(), id.clone());
        Ok(id)
    }
}

/// The tree header of a documents export (`--tree`) and its check BEFORE anything runs: an
/// export made without `[tree]` is `E0952`, a document its rules place nowhere `E0951`.
fn tree_precheck(
    files: &Files,
    script: &Path,
) -> Result<crate::fusion_sync::TreeHeader, PushError> {
    let text = files.text(script)?;
    let header = text
        .lines()
        .take_while(|l| l.starts_with("//"))
        .find_map(crate::fusion_sync::TreeHeader::parse)
        .ok_or_else(|| {
            PushError(format!(
                "{NOTREE_MARK}`{}` was exported without folder rules: add a `[tree]` to the \
                 project file datum.toml (LANGUAGE.md §7.5) and export again",
                script.display()
            ))
        })?;
    let mut placed: Vec<PathBuf> = vec![script.to_path_buf()];
    placed.extend(shared(files, script)?.parameters);
    if let Some((_, parts, _, _)) = documents(files, script)? {
        placed.extend(parts.into_iter().map(|(_, p)| p));
    }
    let mut missing: Vec<String> = Vec::new();
    for f in &placed {
        let w = manifest_of(files, f)?;
        if w.folder.is_none() {
            missing.push(w.folder_error.unwrap_or_else(|| format!("`{}`", w.name)));
        }
    }
    if !missing.is_empty() {
        return Err(PushError(format!(
            "{NOFOLDER_MARK}the folder rules ([tree] of datum.toml) place no document for: {} — \
             add a rule (or an `unnamed` folder), name the part, or leave the environment out \
             (`--no-references`), then export again",
            missing.join("; ")
        )));
    }
    Ok(header)
}

/// The tree root `name` in folder `parent` (the project's root folder): the one folder of that
/// name, made when there is none (`make`; else `None`); several are refused (`E0953`).
fn tree_root(
    c: &mut Conn,
    parent: &str,
    name: &str,
    make: bool,
) -> Result<Option<String>, PushError> {
    if name == "/" {
        println!("tree: the project's root folder ({parent})");
        return Ok(Some(parent.to_string()));
    }
    let code = format!(
        "function run() {{ const app = adsk.core.Application.get(); const p = \
         app.data.findFolderById({parent}); if (!p) throw new Error('no folder'); const ids: \
         string[] = []; for (let i = 0; i < p.dataFolders.count; i++) if \
         (p.dataFolders.item(i).name === {name}) ids.push(p.dataFolders.item(i).id); let \
         created = false; if (!ids.length && {make}) {{ const f = p.dataFolders.add({name}); if \
         (f) {{ ids.push(f.id); created = true; }} }} adsk.result = JSON.stringify({{ ok: true, \
         ids, created }}); }} run();",
        parent = js_str(parent),
        name = js_str(name)
    );
    let r = retry(c, "finding the tree root", |c| {
        c.small("could not read the project's folders", &code)
    })?;
    let ids: Vec<&str> = r
        .get("ids")
        .and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_str).collect())
        .unwrap_or_default();
    match ids.as_slice() {
        [id] => {
            println!(
                "tree `{name}` ({id}){}",
                if r.get("created").and_then(Value::as_bool) == Some(true) {
                    " (made)"
                } else {
                    ""
                }
            );
            Ok(Some(id.to_string()))
        }
        [] if !make => Ok(None),
        [] => Err(PushError(format!("could not make the tree root `{name}`"))),
        _ => Err(PushError(format!(
            "{TREE_CONFLICT_MARK}the project has {} folders named `{name}` — rename one",
            ids.len()
        ))),
    }
}

/// Read the whole tree below `root`: every folder (by path) and every file; the design
/// documents read like a folder's ([`read_found`]); the ledger the union of every datum
/// document's.
fn scan_tree(
    c: &mut Conn,
    root: &str,
) -> Result<
    (
        Vec<crate::fusion_sync::Found>,
        crate::fusion_sync::TreeState,
    ),
    PushError,
> {
    use crate::fusion_sync::{Found, TreeFolder, TreeState};
    let code = format!(
        "function run() {{ const app = adsk.core.Application.get(); const root = \
         app.data.findFolderById({root}); if (!root) throw new Error('no tree root'); const \
         folders: any[] = [[root.id, '']]; const files: any[] = []; const queue: any[] = [[root, \
         '']]; while (queue.length) {{ const q = queue.shift(); const f = q[0], p: string = q[1]; \
         for (let i = 0; i < f.dataFiles.count; i++) {{ const x = f.dataFiles.item(i); \
         files.push([x.id, x.name, x.latestVersionNumber, x.fileExtension, p, {VERSION_JS}]); }} for (let i = \
         0; i < f.dataFolders.count; i++) {{ const s = f.dataFolders.item(i); const sp = p ? p + \
         '/' + s.name : s.name; folders.push([s.id, sp]); queue.push([s, sp]); }} }} adsk.result \
         = JSON.stringify({{ ok: true, folders, files, {SESSION_JS} }}); }} run();",
        root = js_str(root)
    );
    let list = listed(c, "reading the tree", |c| {
        c.small("could not read the tree", &code)
    })?;
    let mut st = TreeState::default();
    for f in list
        .get("folders")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let g = |k: usize| f.get(k).and_then(Value::as_str).unwrap_or("").to_string();
        st.folders.push(TreeFolder {
            id: g(0),
            path: g(1),
        });
    }
    st.folders
        .sort_by(|a, b| a.path.cmp(&b.path).then(a.id.cmp(&b.id)));
    let mut found: Vec<Found> = Vec::new();
    for f in list
        .get("files")
        .and_then(Value::as_array)
        .into_iter()
        .flatten()
    {
        let g = |k: usize| f.get(k).and_then(Value::as_str).unwrap_or("").to_string();
        if g(3) != "f3d" {
            st.others.push((g(1), g(4)));
            continue;
        }
        found.push(Found {
            id: g(0),
            name: g(1),
            version: f.get(2).and_then(Value::as_u64).unwrap_or(0),
            folder: g(4),
            ..Found::default()
        });
    }
    st.others.sort();
    let found = read_found(c, found, &Listing::of(&list))?;
    let mut ledger: Vec<String> = found.iter().flat_map(|f| f.ledger.clone()).collect();
    ledger.sort();
    ledger.dedup();
    st.ledger = ledger;
    Ok((found, st))
}

/// The folder ids of a `datum` / `folders` ledger value (space-separated; any `[`, `]`, `"`,
/// `\` or `,` around them is dropped).
fn ledger_ids(v: &str) -> Vec<String> {
    v.split(|c: char| c.is_whitespace() || c == ',')
        .map(|s| s.trim_matches(|c: char| matches!(c, '[' | ']' | '"' | '\\')))
        .filter(|s| !s.is_empty())
        .map(str::to_string)
        .collect()
}

/// Move document `id` into folder `folder` (`DataFile.move`: the same file, no new version,
/// every reference to it kept — measured, FUSION.md §15) — idempotent.
fn move_file(c: &mut Conn, id: &str, folder: &str) -> Result<(), PushError> {
    c.small(
        "could not move a document",
        &format!(
            "function run() {{ const app = adsk.core.Application.get(); const f = \
             app.data.findFileById({id}); if (!f) throw new Error('no document ' + {id}); const t \
             = app.data.findFolderById({folder}); if (!t) throw new Error('no folder ' + \
             {folder}); if (f.parentFolder.id !== t.id && !f.move(t)) throw new Error('could not \
             move ' + f.name); adsk.result = JSON.stringify({{ ok: true }}); }} run();",
            id = js_str(id),
            folder = js_str(folder)
        ),
    )?;
    Ok(())
}

/// Remove folder `id` when it is empty (no file, no folder) — `false`: kept (not empty now).
fn remove_folder(c: &mut Conn, id: &str) -> Result<bool, PushError> {
    let r = c.small(
        "could not remove a folder",
        &format!(
            "function run() {{ const app = adsk.core.Application.get(); const f = \
             app.data.findFolderById({id}); let removed = false; if (f && !f.dataFiles.count && \
             !f.dataFolders.count) removed = f.deleteMe(); adsk.result = JSON.stringify({{ ok: \
             true, removed, gone: !f }}); }} run();",
            id = js_str(id)
        ),
    )?;
    Ok(r.get("removed").and_then(Value::as_bool) == Some(true)
        || r.get("gone").and_then(Value::as_bool) == Some(true))
}

/// The manifest (`// DATUM-DOC`) of `script`'s header.
fn manifest_of(files: &Files, script: &Path) -> Result<crate::fusion_sync::Wanted, PushError> {
    let text = files.text(script)?;
    text.lines()
        .take_while(|l| l.starts_with("//"))
        .find_map(crate::fusion_sync::Wanted::parse)
        .ok_or_else(|| {
            PushError(format!(
                "`{}` has no datum identity (`// DATUM-DOC`): re-export with this datum to \
                 update an existing folder",
                script.display()
            ))
        })
}

/// The `//   <tag> <name>: <file>` lines of the main script's header, by name.
fn header_files(
    files: &Files,
    script: &Path,
    tag: &str,
) -> Result<Vec<(String, PathBuf)>, PushError> {
    let text = files.text(script)?;
    let dir = script.parent().unwrap_or(Path::new("."));
    let mut out = Vec::new();
    for l in text.lines().take_while(|l| l.starts_with("//")) {
        let r = l.trim_start_matches('/').trim();
        if let Some(r) = r.strip_prefix(tag) {
            if let Some((name, file)) = r.rsplit_once(": ") {
                out.push((name.trim().to_string(), dir.join(file.trim())));
            }
        }
    }
    files.read(out.iter().map(|(_, p)| p))?;
    Ok(out)
}

/// The folder document `k` of a push is saved into: its tree folder (made when missing), else
/// the push's one folder.
fn dest(
    c: &mut Conn,
    tree: &mut Option<&mut TreeRun>,
    tp: &Option<crate::fusion_sync::TreePlan>,
    k: usize,
    folder: &str,
) -> Result<String, PushError> {
    match (tree, tp) {
        (Some(t), Some(tp)) => t.ensure(c, &tp.target[k]),
        _ => Ok(folder.to_string()),
    }
}

/// The datum attributes a tree push stamps on document `w` besides its identity: its export's
/// `scope` and the `folder` its rule gives (FUSION.md §15); none in a flat push.
fn tree_attrs(
    scope: &Option<String>,
    w: &crate::fusion_sync::Wanted,
) -> Vec<(&'static str, Option<String>)> {
    match scope {
        Some(s) => vec![("scope", Some(s.clone())), ("folder", w.folder.clone())],
        None => Vec::new(),
    }
}

/// Whether the EDIT script `text` of an export holds every face of the part it edits against the
/// new build. One that datum v0.36.0.0 or older exported does not.
fn compares_faces(text: &str) -> bool {
    text.contains("datumFaces(")
}

/// Refuse (`E0929`) an export that cannot compare one of these parts (its name and its EDIT script)
/// face by face, for its script does not or it has none: nothing else tells whether an existing part is
/// datum's build, and built anew it would lose every face that a joint outside datum holds (FUSION.md
/// §14.4).
fn refuse_blind_edits<'a>(
    files: &Files,
    parts: impl Iterator<Item = (&'a str, Option<&'a Path>)>,
) -> Result<(), PushError> {
    let mut blind: Vec<String> = Vec::new();
    for (name, edit) in parts {
        let compares = match edit {
            Some(script) => compares_faces(&files.text(script)?),
            None => false,
        };
        if !compares {
            blind.push(format!("`{name}`"));
        }
    }
    if blind.is_empty() {
        return Ok(());
    }
    Err(PushError(format!(
        "{SYNC_MARK}the export was written by an older datum, whose edit in place of {} compares no \
         face — export the design again with this datum, then run the same command; or pass --force to \
         build them anew, which breaks every joint on one of their faces",
        blind.join(", ")
    )))
}

/// The subsequence of timeline items made one-for-one by these builders.
/// Compare against the same kinds in datumSig, already walking the timeline.
/// The generated readable part script puts each assignment on its own line.
/// A prismAt creates one sketch and one extrude.
fn feature_layout(build: &str) -> String {
    build
        .lines()
        .filter_map(|line| {
            // the parameters document's derive: a part that starts or stops reading one has
            // an item more or less
            if line.starts_with("  deriveParams(") {
                return Some('D');
            }
            let (_, call) = line.strip_prefix("  ")?.split_once(" = ")?;
            let (name, _) = call.split_once("(root,")?;
            match name {
                "prismAt" | "prismsAt" | "extrude" => Some('E'),
                "revolve" => Some('R'),
                "sweep" => Some('S'),
                "loft" => Some('L'),
                "thread" => Some('T'),
                _ => None,
            }
        })
        .collect()
}

/// Compare locally against the compact summary returned by the folder scan.
/// Older exports without a readable build always get their library.
fn build_hints(build: &str) -> Option<crate::fusion_sync::BuildHints> {
    let hashes = datum_param::targets::fusion::stages::mark_hashes(build);
    Some(crate::fusion_sync::BuildHints {
        groups: hashes.len() as u64,
        first_mark: hashes.first()?.clone(),
        layout: feature_layout(build),
        library: build.contains("datumLib("),
    })
}

/// Bring existing folder `folder` up to date with the documents export `args.script`
/// (docs/targets/FUSION.md §14); `doc` is the assembly document's name. With `tree` the
/// "folder" is a folder TREE (its root `folder`; FUSION.md §15): every document found there
/// by its identity, placed by the export's rules — moved when its folder changed.
fn incremental(
    c: &mut Conn,
    args: &PushArgs<'_>,
    docs: &Documents,
    folder: &str,
    doc: &str,
    mut tree: Option<&mut TreeRun>,
) -> Result<(), PushError> {
    use crate::fusion_sync::{failed_check, plan_scoped, plan_tree, Action, TreeState, Wanted};
    use datum_param::targets::fusion::documents::FOLDER_MARK;
    use datum_param::targets::fusion::sync::{DOC_ID_MARK, NEW_DOC};
    let (lib, parts, asm, motion) = docs;
    let files = c.files.clone();
    let shared = shared(&files, args.script)?;
    let params_doc = format!("{doc} parameters");
    let updates = header_files(&files, args.script, "UPDATE ")?;
    let edits = header_files(&files, args.script, "EDIT ")?;
    let resumes = header_files(&files, args.script, "RESUME ")?;
    let params_update = header_files(&files, args.script, "PARAMETERS-UPDATE")?
        .into_iter()
        .next()
        .map(|(_, p)| p);
    // What the export holds, each document with its manifest.
    let mut wanted: Vec<Wanted> = Vec::new();
    if let Some(p) = &shared.parameters {
        let mut w = manifest_of(&files, p)?;
        w.name = params_doc.clone();
        wanted.push(w);
    }
    let first_part = wanted.len();
    for (name, main) in parts {
        if !(args.only.is_empty() || args.only.contains(name)) {
            continue;
        }
        let mut w = manifest_of(&files, main)?;
        w.name = name.clone();
        if let Some((_, file)) = resumes.iter().find(|(n, _)| n == name) {
            w.build = build_hints(&files.text(file)?);
        }
        wanted.push(w);
    }
    if args.only.is_empty() {
        let mut w = manifest_of(&files, args.script)?;
        w.name = doc.to_string();
        wanted.push(w);
    }
    let identity = wanted
        .last()
        .map(|w| w.identity.clone())
        .unwrap_or_default();
    let hash = crate::fusion_sync::parts_hash(&wanted);
    let scope: Option<String> = tree.as_ref().map(|t| t.header.scope.clone());
    let (found, tstate) = match &tree {
        // a tree that does not exist yet (--dry-run): empty
        Some(t) if t.root.is_empty() => (Vec::new(), TreeState::default()),
        Some(t) => {
            let root = t.root.clone();
            scan_tree(c, &root)?
        }
        None => (scan(c, folder)?, TreeState::default()),
    };
    if let Some(t) = tree.as_mut() {
        // every path one folder has, by its id
        let mut n: std::collections::BTreeMap<&str, usize> = std::collections::BTreeMap::new();
        for f in &tstate.folders {
            *n.entry(f.path.as_str()).or_default() += 1;
        }
        for f in &tstate.folders {
            if !f.path.is_empty() && n.get(f.path.as_str()) == Some(&1) {
                t.ids.insert(f.path.clone(), f.id.clone());
            }
        }
    }
    let p = plan_scoped(&wanted, &found, args.force, scope.as_deref());
    c.own = Own::of(&wanted, &found, &p, scope.as_deref());
    let tp = tree
        .as_ref()
        .map(|t| plan_tree(&wanted, &found, &p, &t.header, &tstate));
    match &tree {
        Some(t) => println!(
            "update of the tree {} (subsystem `{}`): {} document(s) of the export, {} in the tree \
             ({} folders)",
            if t.root.is_empty() { "(new)" } else { folder },
            t.header.subsystem,
            wanted.len(),
            found.len(),
            tstate.folders.len()
        ),
        None => println!(
            "update of folder {folder}: {} document(s) of the export, {} in the folder",
            wanted.len(),
            found.len()
        ),
    }
    let shown = |p: &str| {
        if p.is_empty() {
            "/".to_string()
        } else {
            p.to_string()
        }
    };
    for st in &p.steps {
        let w = &wanted[st.wanted];
        let f = st.found.map(|i| &found[i]);
        println!(
            "  {:<9} {:<10} `{}`{}{}{} — {}",
            st.action.label(),
            w.kind,
            w.name,
            st.rename
                .as_ref()
                .and_then(|_| f.map(|f| format!(" (renamed from `{}`)", f.name)))
                .unwrap_or_default(),
            f.map(|f| format!(" v{}", f.version)).unwrap_or_default(),
            tp.as_ref()
                .map(|t| format!(" in {}", shown(&t.target[st.wanted])))
                .unwrap_or_default(),
            st.why
        );
        if args.dry_run && st.action == Action::Rebuild && w.kind == "part" {
            if let Some(reason) = f.and_then(|f| f.skip_edit(w)) {
                println!("    skip scratch build ({reason})");
            }
        }
    }
    let moved_away: Vec<usize> = tp
        .as_ref()
        .map(|t| {
            t.moves
                .iter()
                .map(|m| m.found)
                .chain(t.retired.iter().copied())
                .collect()
        })
        .unwrap_or_default();
    for &i in &p.removed {
        if moved_away.contains(&i) {
            continue;
        }
        println!(
            "note: `{}` ({}) is no longer part of the export — kept in Fusion (datum never deletes a \
             document); delete it yourself if nothing uses it",
            found[i].name,
            found[i].key.as_deref().unwrap_or("an older export's document")
        );
    }
    if let Some(t) = &tp {
        for m in &t.moves {
            println!(
                "  move      `{}`: {} → {} — {}",
                found[m.found].name,
                shown(&m.from),
                shown(&m.to),
                m.why
            );
        }
        for f in &t.create {
            println!("  folder +  {f}");
        }
        for f in &t.remove {
            println!(
                "  folder -  {} (made by datum, empty after the push)",
                f.path
            );
        }
    }
    // What the final step will tidy (FUSION.md §15.7): out-of-date references, visible sketches.
    {
        let ours: Vec<&crate::fusion_sync::Found> = p
            .steps
            .iter()
            .filter_map(|s| s.found.map(|i| &found[i]))
            .collect();
        let stale: Vec<&str> = ours
            .iter()
            .filter(|f| f.stale)
            .map(|f| f.name.as_str())
            .collect();
        let vis: Vec<String> = ours
            .iter()
            .filter(|f| f.visible_sketches > 0)
            .map(|f| format!("{} ({})", f.name, f.visible_sketches))
            .collect();
        if !stale.is_empty() {
            println!(
                "  final     references out of date: {} — brought to the latest versions",
                stale.join(", ")
            );
        }
        if !vis.is_empty() {
            println!("  final     visible sketches: {} — hidden", vis.join(", "));
        }
    }
    if !p.refusals.is_empty() {
        let mark = if p.foreign { FOREIGN_MARK } else { SYNC_MARK };
        return Err(PushError(format!("{mark}{}", p.refusals.join("; "))));
    }
    if let Some(t) = &tp {
        if !t.missing.is_empty() {
            return Err(PushError(format!(
                "{NOFOLDER_MARK}the folder rules place no document for: {}",
                t.missing.join("; ")
            )));
        }
        if !t.conflicts.is_empty() {
            return Err(PushError(format!(
                "{TREE_CONFLICT_MARK}{}",
                t.conflicts.join("; ")
            )));
        }
    }
    let step_of = |k: usize| p.steps.iter().find(|s| s.wanted == k);
    // Whether an existing part may keep its faces: by an edit in place, held against a new build.
    let may_edit = |k: usize| {
        let found = step_of(k).and_then(|s| s.found).map(|i| &found[i]);
        wanted[k].kind == "part" && found.is_some_and(|f| f.skip_edit(&wanted[k]).is_none())
    };
    let edit_of = |k: usize| {
        let edit = edits.iter().find(|(n, _)| *n == wanted[k].name);
        edit.map(|(_, p)| p.as_path())
    };
    let refuse_blind = |rebuilt: &[usize]| match args.force {
        true => Ok(()),
        false => {
            let edited = rebuilt.iter().filter(|k| may_edit(**k));
            let edited = edited.map(|&k| (wanted[k].name.as_str(), edit_of(k)));
            refuse_blind_edits(&files, edited)
        }
    };
    let planned = p.steps.iter().filter(|s| s.action == Action::Rebuild);
    let planned: Vec<usize> = planned.map(|s| s.wanted).collect();
    refuse_blind(&planned)?;
    if args.dry_run {
        println!("--dry-run: nothing changed");
        return Ok(());
    }
    // 0. The moves (a rename, a retire, a Rang change, a subfolder grown to two or shrunk to
    // one): the same file into its new folder — no new version, every reference kept.
    let mut moved = 0usize;
    if let (Some(t), Some(tpl)) = (tree.as_mut(), &tp) {
        for m in &tpl.moves {
            let to = t.ensure(c, &m.to)?;
            let id = found[m.found].id.clone();
            retry(c, "moving a document", |c| move_file(c, &id, &to))?;
            println!(
                "moved `{}`: {} → {}",
                found[m.found].name,
                shown(&m.from),
                shown(&m.to)
            );
            moved += 1;
        }
    }
    let id_of = |k: usize| {
        step_of(k)
            .and_then(|s| s.found)
            .map(|i| found[i].id.clone())
    };
    let ver_of = |k: usize| {
        step_of(k)
            .and_then(|s| s.found)
            .map_or(0, |i| found[i].version)
    };
    let mut new_versions: Vec<String> = Vec::new();

    // 1. The parameters document.
    let mut params_id: Option<String> = None;
    if let (Some(pp), Some(st)) = (&shared.parameters, step_of(0).filter(|_| first_part == 1)) {
        let w = &wanted[0];
        match st.action {
            Action::Create => {
                retry(c, "the parameters document", |c| {
                    drop_unsaved(c)?;
                    c.run(Ours::New, std::slice::from_ref(pp), &[], "")
                        .map(|_| ())
                })?;
                let to = dest(c, &mut tree, &tp, 0, folder)?;
                let id = save_new_params(c, w, &tree_attrs(&scope, w), &to)?;
                println!("saved `{}` (new)", w.name);
                new_versions.push(w.name.clone());
                params_id = Some(id);
            }
            Action::Update | Action::Rebuild => {
                let id = id_of(0).unwrap_or_default();
                let script = params_update.clone().ok_or_else(|| {
                    PushError("the export has no PARAMETERS-UPDATE script: re-export".into())
                })?;
                let r = retry(c, "updating the parameters document", |c| {
                    close_by_id(c, &id)?;
                    run_scripts(
                        &mut c.mcp,
                        &c.session,
                        &c.files,
                        std::slice::from_ref(&script),
                        1,
                        &[(DOC_ID_MARK, id.as_str())],
                    )
                })?;
                println!("parameters: {}", r.get("result").unwrap_or(&Value::Null));
                let save = Save::Version {
                    id: &id,
                    before: ver_of(0),
                    what: "datum: parameters updated",
                };
                let v = finish(c, w, None, &tree_attrs(&scope, w), save)?;
                println!("saved `{}` v{v}", w.name);
                new_versions.push(w.name.clone());
                params_id = Some(id);
            }
            Action::Unchanged => {
                let id = id_of(0).unwrap_or_default();
                if let Some(n) = &st.rename {
                    retry(c, "renaming", |c| rename_file(c, &id, n))?;
                    println!("renamed the parameters document to `{n}`");
                }
                params_id = Some(id);
            }
        }
    }
    settle(c)?;
    // 2. Parts whose parameters moved: updated (the parameters document closed — a part reads a
    // derived value only from the saved version of a closed source, FUSION.md §13.6); one that
    // does not follow is rebuilt.
    let mut rebuild: Vec<usize> = Vec::new();
    // (also a copy an earlier run in this session left open)
    let held: Vec<String> = c.params_open.take().into_iter().collect();
    close_marked(c, "parameters", &held)?;
    let part_files = |k: usize| -> Option<(&String, &PathBuf)> {
        let name = &wanted[k].name;
        parts.iter().find(|(n, _)| n == name).map(|(n, p)| (n, p))
    };
    for st in p.steps.iter().filter(|s| wanted[s.wanted].kind == "part") {
        let k = st.wanted;
        let w = &wanted[k];
        match st.action {
            Action::Update => {}
            Action::Rebuild | Action::Create => {
                rebuild.push(k);
                continue;
            }
            Action::Unchanged => {
                if let Some(n) = &st.rename {
                    let id = id_of(k).unwrap_or_default();
                    retry(c, "renaming", |c| rename_file(c, &id, n))?;
                    println!(
                        "renamed `{}` to `{n}` (unchanged)",
                        found[st.found.unwrap_or(0)].name
                    );
                }
                continue;
            }
        }
        let id = id_of(k).unwrap_or_default();
        let Some(script) = updates
            .iter()
            .find(|(n, _)| *n == w.name)
            .map(|(_, p)| p.clone())
        else {
            return Err(PushError(format!(
                "the export lists no UPDATE script for `{}`",
                w.name
            )));
        };
        println!("part `{}`: update", w.name);
        let mut tries = 0;
        let r = loop {
            let r = retry(c, &format!("updating `{}`", w.name), |c| {
                close_by_id(c, &id)?;
                run_scripts(
                    &mut c.mcp,
                    &c.session,
                    &c.files,
                    std::slice::from_ref(&script),
                    1,
                    &[(DOC_ID_MARK, id.as_str())],
                )
            });
            match r {
                Err(PushError(m)) if m.contains("reference not updated") && tries < 12 => {
                    tries += 1;
                    pause(10);
                }
                other => break other,
            }
        };
        match r {
            Ok(r) => {
                print_checks(&r);
                let save = Save::Version {
                    id: &id,
                    before: ver_of(k),
                    what: "datum: updated",
                };
                let compared = st.found.is_some_and(|i| found[i].is_compared());
                let faces = compared.then_some(w.fp.as_str());
                let v = finish(c, w, faces, &tree_attrs(&scope, w), save)?;
                println!("saved part `{}` v{v} (updated)", w.name);
                new_versions.push(w.name.clone());
            }
            Err(PushError(m)) if m.contains(CHECK_MARK) || m.contains("reference not updated") => {
                let short: String = m.chars().take(400).collect();
                println!(
                    "part `{}` does not follow by an update ({short}) — rebuilt",
                    w.name
                );
                let _ = close_by_id(c, &id);
                rebuild.push(k);
            }
            Err(e) => return Err(e),
        }
    }
    // (Also one whose update did not follow, which nobody knew before.)
    refuse_blind(&rebuild)?;
    // 3. Changed and new parts: built — a changed one in its own document (a new version, its
    // joint origins kept) — with the library and the parameters document open.
    let mut failed: Vec<String> = Vec::new();
    // Those that were compared with their new build and were it already.
    let mut only_stamped: Vec<String> = Vec::new();
    if !lib.is_empty()
        && rebuild
            .iter()
            .any(|&k| wanted[k].build.as_ref().is_none_or(|b| b.library))
    {
        retry(c, "the library", |c| {
            let desktop = c.mcp.desktop;
            // (a try that stopped halfway, or a push that was killed, left one)
            close_library(&mut c.mcp, &c.session, desktop)?;
            c.lib_open = desktop;
            let ours = if desktop { ACTIVATE_LIBRARY_JS } else { "" };
            let around = (ours, "");
            run_guarded(&mut c.mcp, &c.session, &c.files, &c.lib, 1, &[], around).map(|_| ())
        })?;
        c.lib_open = true;
        println!("library: {} script(s)", lib.len());
    }
    // Parts that will be wiped anyway (no edit in place, nothing to resume), cleared ahead.
    let mut cleared: std::collections::BTreeMap<usize, Value> = std::collections::BTreeMap::new();
    if c.mcp.desktop {
        let ahead: Vec<(usize, String)> = rebuild
            .iter()
            .filter_map(|&k| {
                let f = &found[step_of(k)?.found?];
                let wiped = f.skip_edit(&wanted[k]).is_some() && !f.may_resume(&wanted[k]);
                wiped.then(|| (k, f.id.clone()))
            })
            .take(MAX_CLEARED)
            .collect();
        if ahead.len() > 1 {
            let ids: Vec<String> = ahead.iter().map(|(_, id)| id.clone()).collect();
            let done = retry(c, "clearing the parts", |c| clear_parts(c, &ids))?;
            cleared = ahead.into_iter().map(|(k, _)| k).zip(done).collect();
            println!("cleared {} part(s) for their rebuild", cleared.len());
        }
    }
    for &k in &rebuild {
        let w = &wanted[k];
        let Some((name, main)) = part_files(k) else {
            continue;
        };
        let mut order = run_order(&files, main)?;
        if c.mcp.desktop {
            let whole = resumes.iter().find(|(n, _)| n == name);
            let whole = whole.map(|(_, p)| p.as_path());
            if c.temp.is_none() {
                c.temp = Some(tempfile::tempdir()?);
            }
            if let Some(t) = &c.temp {
                order = joined(&c.files, order, whole, call_bytes(true), t.path())?;
            }
        }
        let existing = id_of(k);
        let saved = step_of(k).and_then(|st| st.found).map(|i| &found[i]);
        let skip = saved.and_then(|f| f.skip_edit(w));
        let resume = resumes
            .iter()
            .find(|(n, _)| n == name)
            .filter(|_| saved.is_some_and(|f| f.may_resume(w)));
        // (One that compares no face is none: `--force`.)
        let edit = match edit_of(k).filter(|_| may_edit(k)) {
            Some(script) => compares_faces(&files.text(script)?).then_some(script),
            None => None,
        };
        if let Some(reason) = skip {
            println!("part `{name}`: skip scratch build ({reason})");
        } else if existing.is_none() || edit.is_none() {
            println!(
                "part `{name}`: {}",
                if existing.is_some() {
                    "rebuild in its document"
                } else {
                    "new"
                }
            );
        }
        let params = params_id.clone();
        // A changed part with the same timeline structure: its values set IN PLACE, so every
        // face stays the entity an outside joint holds (FUSION.md §14.3); else rebuilt.
        if let (Some(id), Some(ed)) = (&existing, edit) {
            let same = saved.is_some_and(|f| f.fp.as_deref() == Some(w.fp.as_str()));
            println!(
                "part `{name}`: {}",
                if same {
                    "compare face by face"
                } else {
                    "edit in place"
                }
            );
            let edited = retry(c, &format!("editing `{name}`"), |c| {
                edit_part(c, id, &order, ed, &params)
            });
            let edited = match edited {
                Err(PushError(m)) if args.keep_going && m.contains(CHECK_MARK) => {
                    if same && saved.is_some_and(|f| f.failed_check()) {
                        eprintln!("[E0926] Error: fusion-push: part `{name}`: {m}");
                        println!("part `{name}`: fails its check as it did before: left as it is");
                        failed.push(name.clone());
                        continue;
                    }
                    println!(
                        "  its new build fails its check, so there is nothing to compare with"
                    );
                    None
                }
                r => r?,
            };
            if let Some(r) = edited {
                print_checks(&r);
                if let Some(e) = r.pointer("/result/edit") {
                    println!("  edited: {e}");
                }
                if let Some(jo) = r.pointer("/result/joint_origins") {
                    println!(
                        "joint origins kept (on datum's frames or re-pointed): {}",
                        jo.get("kept").and_then(Value::as_u64).unwrap_or(0)
                    );
                }
                let touched = |n: &str| r.pointer(n).and_then(Value::as_u64) != Some(0);
                let stamped =
                    same && !touched("/result/edit/changed") && !touched("/result/edit/points");
                let done = if stamped {
                    only_stamped.push(name.clone());
                    "compared face by face"
                } else {
                    "edited in place"
                };
                let save = Save::Version {
                    id,
                    before: ver_of(k),
                    what: &format!("datum: {done}"),
                };
                let v = finish(c, w, Some(&w.fp), &tree_attrs(&scope, w), save)?;
                println!("saved part `{name}` v{v} ({done})");
                new_versions.push(name.clone());
                continue;
            }
        }
        let attrs = tree_attrs(&scope, w);
        let to = match &existing {
            Some(_) => String::new(),
            None => dest(c, &mut tree, &tp, k, folder)?,
        };
        let save = match &existing {
            Some(id) => Save::Version {
                id,
                before: ver_of(k),
                what: "datum: rebuilt",
            },
            None => Save::New { name, folder: &to },
        };
        // A desktop Fusion saves the part at the end of its build, in the same call (not with
        // --keep-going: a part whose check fails is saved then too).
        let ending = (c.mcp.desktop && !args.keep_going).then(|| {
            let (up, then) = desktop::save_and_close(&save);
            let stamp = stamp_js(w, Some(&w.fp), &attrs, &c.ours(save.target()), &then);
            (up, desktop::after_build(&stamp))
        });
        let then = ending.as_ref().map_or("", |(_, js)| js.as_str());
        let mut ready = cleared.remove(&k);
        let mut again = false;
        let built = retry(c, &format!("building `{name}`"), |c| {
            if existing.is_none() && std::mem::replace(&mut again, true) {
                // The reply may have been lost after the save: the part is not made twice.
                if ending.is_some() && !desktop::named(&mut c.mcp, name, &to)?.is_empty() {
                    println!("  `{name}` is in the folder already: only the reply was lost");
                    return Ok(json!({ "ok": true, "result": { "ok": true } }));
                }
                drop_unsaved(c)?;
            }
            // (once: a second try starts from the saved document)
            if let (Some(id), Some(r)) = (&existing, ready.take()) {
                println!("  cleared: {r}");
                if let Some(pid) = params.as_ref().filter(|_| c.params_open.is_none()) {
                    open_by_id(c, pid)?;
                    c.params_open = Some(pid.clone());
                }
                return c.run(Ours::Saved(id), &order, &[], then);
            }
            // The part's references to the parameters document brought up to date while that
            // is closed (a derive made later reuses the reference — an old version's values),
            // then the parameters document opened for the build's derive.
            // (a part that keeps its derive must not be opened beside it, see `edit_part`)
            let beside = c.params_open.is_some() || resume.is_some();
            if existing.is_some() && beside {
                let held: Vec<String> = c.params_open.take().into_iter().collect();
                close_marked(c, "parameters", &held)?;
            }
            // The unchanged groups of its build kept (FUSION.md §14.3): only the rest built.
            if let (Some(id), Some((_, rp))) = (&existing, resume) {
                if let Some(scripts) = resume_part(c, id, rp, &w.identity)? {
                    return c.run(Ours::Saved(id), &scripts, &[], then);
                }
            }
            let wiped = match &existing {
                Some(id) => Some(wipe_part(c, id)?),
                None => None,
            };
            if let Some(pid) = params.as_ref().filter(|_| c.params_open.is_none()) {
                open_by_id(c, pid)?;
                c.params_open = Some(pid.clone());
            }
            if let Some(id) = &existing {
                // the part's document active again (opening the parameters one activated it)
                open_by_id(c, id)?;
            }
            match &existing {
                Some(id) => {
                    let r = wiped.unwrap_or(Value::Null);
                    println!("  cleared: {}", r);
                    let first = files.text(&order[0])?;
                    if !first.contains(NEW_DOC) {
                        return Err(PushError(format!(
                            "`{}` does not open the part's document: re-export with this datum",
                            order[0].display()
                        )));
                    }
                    c.run(Ours::Saved(id), &order, &[], then)
                }
                None => c.run(Ours::New, &order, &[], then),
            }
        });
        let mut built = match built {
            Err(PushError(m)) if args.keep_going && m.contains(CHECK_MARK) => {
                eprintln!("[E0926] Error: fusion-push: part `{name}`: {m}");
                failed.push(name.clone());
                Value::Null
            }
            r => r?,
        };
        let saved = ending.map(|(up, _)| {
            let row = desktop::split_build(&mut built);
            c.uploads.push((up, row));
        });
        print_checks(&built);
        if let Some(jo) = built.pointer("/result/joint_origins") {
            let kept = jo.get("kept").and_then(Value::as_u64).unwrap_or(0);
            let removed: Vec<&str> = jo
                .get("removed")
                .and_then(Value::as_array)
                .map(|a| a.iter().filter_map(Value::as_str).collect())
                .unwrap_or_default();
            if kept > 0 || !removed.is_empty() {
                println!(
                    "joint origins kept (re-pointed): {kept}{}",
                    if removed.is_empty() {
                        String::new()
                    } else {
                        format!(
                            "; removed (no joint frame of datum's any more — an outside joint on one \
                             needs another target): {}",
                            removed.join(", ")
                        )
                    }
                );
            }
        }
        let v = match saved {
            Some(()) => ver_of(k) + 1,
            // (Built whole, or from a mark on, which takes a part that was compared: with a check
            // that passes every face is datum's.)
            None if !failed.contains(name) => finish(c, w, Some(&w.fp), &attrs, save)?,
            None => finish(c, w, Some(&failed_check(&w.fp)), &attrs, save)?,
        };
        match &existing {
            Some(_) => println!("saved part `{name}` v{v} (rebuilt)"),
            None => println!("saved part `{name}` (new)"),
        }
        new_versions.push(name.clone());
    }
    let held: Vec<String> = c.params_open.take().into_iter().collect();
    if !held.is_empty() || !rebuild.is_empty() {
        close_marked(c, "parameters", &held)?;
    }
    settle(c)?;
    if !args.only.is_empty() {
        close_library(&mut c.mcp, &c.session, c.lib_open)?;
        println!("--only: the assembly is not updated");
        return report_failed(&failed, &new_versions);
    }
    // 4. The assembly: updated (references, poses checked) or rebuilt in its document.
    let k = wanted.len() - 1;
    let w = &wanted[k];
    let st = step_of(k).cloned();
    let counts = w.counts.unwrap_or([0, 0, asm.len()]);
    let checks: Vec<PathBuf> = asm[asm.len().saturating_sub(counts[2])..].to_vec();
    let mut action = st.as_ref().map_or(Action::Create, |s| s.action);
    let asm_id = id_of(k);
    // A part got a new version in this run (a forced rebuild of a document edited in Fusion,
    // its fingerprint unchanged): the assembly's references follow it.
    if action == Action::Unchanged && !new_versions.is_empty() {
        action = Action::Update;
    }
    // Where the export's documents lie: the one folder, or every folder of the tree that holds
    // one of them (the insert and check scripts find a document by name in any of them).
    let all_folders: String = match &tp {
        Some(_) => {
            let mut ids: Vec<String> = Vec::new();
            for kk in 0..wanted.len() {
                let id = dest(c, &mut tree, &tp, kk, folder)?;
                if !ids.contains(&id) {
                    ids.push(id);
                }
            }
            ids.join(" ")
        }
        None => folder.to_string(),
    };
    let folder = all_folders.as_str();
    // The LEDGER of the folders datum made in the tree (FUSION.md §15): the assembly's own
    // with the ones this run made — recorded in the assembly (a new version when it would get
    // none otherwise: only a recorded folder is ever removed).
    let ledger: Option<String> = tree.as_ref().map(|t| {
        let mut l: Vec<String> = st
            .as_ref()
            .and_then(|s| s.found)
            .map(|i| found[i].ledger.clone())
            .unwrap_or_default();
        l.extend(t.created.iter().cloned());
        // only folders that are there and stay
        l.retain(|id| {
            (tstate.folders.iter().any(|f| &f.id == id) || t.created.contains(id))
                && !tp
                    .as_ref()
                    .is_some_and(|p| p.remove.iter().any(|f| &f.id == id))
        });
        l.sort();
        l.dedup();
        // space-separated ids: a quote in a script's string value does not survive the
        // transport (measured: `\"` arrived as `\`)
        l.join(" ")
    });
    if action == Action::Unchanged && tree.as_ref().is_some_and(|t| !t.created.is_empty()) {
        println!(
            "assembly `{}`: the folders datum made are recorded in it",
            w.name
        );
        action = Action::Update;
    }
    let marks = [(FOLDER_MARK, folder)];
    if action == Action::Update {
        let id = asm_id.clone().unwrap_or_default();
        println!("assembly `{}`: update", w.name);
        let r = retry(c, "updating the assembly", |c| {
            let u = open_assembly_updated(c, &id, &identity)?;
            println!(
                "  references updated: {}",
                u.get("updated").unwrap_or(&Value::Null)
            );
            let last = c.run(Ours::Saved(&id), &checks, &marks, "")?;
            for m in motion.iter() {
                let r = c.run(Ours::Saved(&id), std::slice::from_ref(m), &[], "")?;
                println!("  motion: {}", r.get("result").unwrap_or(&Value::Null));
            }
            Ok(last)
        });
        match r {
            Ok(last) => println!("assembly: {}", last.get("result").unwrap_or(&Value::Null)),
            Err(PushError(m)) if m.contains(CHECK_MARK) => {
                let short: String = m.chars().take(400).collect();
                println!("the assembly does not follow by an update ({short}) — rebuilt");
                action = Action::Rebuild;
            }
            Err(e) => return Err(e),
        }
    }
    match action {
        Action::Unchanged => {
            if let (Some(n), Some(id)) =
                (st.as_ref().and_then(|s| s.rename.clone()), asm_id.clone())
            {
                retry(c, "renaming", |c| rename_file(c, &id, &n))?;
                println!("renamed the assembly to `{n}` (unchanged)");
            }
        }
        Action::Rebuild | Action::Create => {
            let existing = if action == Action::Rebuild {
                asm_id.clone()
            } else {
                None
            };
            println!(
                "assembly `{}`: {}",
                w.name,
                if existing.is_some() {
                    "rebuild in its document"
                } else {
                    "new"
                }
            );
            let mut again = false;
            let last = retry(c, "building the assembly", |c| {
                match &existing {
                    Some(id) => {
                        wipe_assembly(c, id)?;
                    }
                    None if again => drop_unsaved(c)?,
                    None => {}
                }
                again = true;
                let on = existing.as_deref().map_or(Ours::New, Ours::Saved);
                let last = c.run(on, asm, &marks, "")?;
                for m in motion.iter() {
                    let r = c.run(on, std::slice::from_ref(m), &[], "")?;
                    println!("  motion: {}", r.get("result").unwrap_or(&Value::Null));
                }
                Ok(last)
            })?;
            println!("assembly: {}", last.get("result").unwrap_or(&Value::Null));
        }
        Action::Update => {}
    }
    if action != Action::Unchanged {
        let mut extra = tree_attrs(&scope, w);
        if let Some(l) = &ledger {
            extra.push(("folders", Some(l.clone())));
        }
        match (&asm_id, action) {
            (Some(id), Action::Update | Action::Rebuild) => {
                let save = Save::Version {
                    id,
                    before: ver_of(k),
                    what: "datum: assembly updated",
                };
                let v = finish(c, w, Some(&hash), &extra, save)?;
                println!("saved `{}` v{v}", w.name);
            }
            _ => {
                let to = dest(c, &mut tree, &tp, k, folder)?;
                let save = Save::New {
                    name: &w.name,
                    folder: &to,
                };
                finish(c, w, Some(&hash), &extra, save)?;
                println!("saved `{}` (new)", w.name);
            }
        }
        new_versions.push(w.name.clone());
    }
    settle(c)?;
    // The folders datum made that the push left empty: removed (each checked empty again).
    if let Some(t) = &tp {
        for f in &t.remove {
            let id = f.id.clone();
            if retry(c, "removing a folder", |c| remove_folder(c, &id))? {
                println!("removed folder `{}` (made by datum, empty)", f.path);
            } else {
                println!(
                    "note: kept folder `{}`: it is not empty (something was put there meanwhile)",
                    f.path
                );
            }
        }
        if moved > 0 {
            println!("moved: {moved} document(s)");
        }
    }
    close_library(&mut c.mcp, &c.session, c.lib_open)?;
    c.lib_open = false;
    report_failed(&failed, &new_versions)?;
    // The parameter checks, on the updated documents.
    // (only after a real change of a part or the parameters document: an assembly that only
    // took its parts' latest versions changes no parameter's behaviour, nor does a stamp)
    let changed = |n: &&String| *n != doc && !only_stamped.contains(n);
    if !shared.checks.is_empty() && new_versions.iter().any(|n| changed(&n)) {
        run_checks(
            c,
            &shared.checks,
            &[
                (FOLDER_MARK, folder),
                (
                    datum_param::targets::fusion::documents::PARAMETERS_DOC_MARK,
                    params_doc.as_str(),
                ),
                (
                    datum_param::targets::fusion::documents::ASSEMBLY_DOC_MARK,
                    doc,
                ),
            ],
            &params_doc,
            1,
        )?;
    }
    // LAST: every reference current, no sketch visible (FUSION.md §15.7).
    let target = match &tree {
        Some(t) => Target::Tree(t.root.clone(), t.header.scope.clone()),
        None => Target::Flat(folder.to_string()),
    };
    finalize(c, args, docs, doc, &target, folder)
}

/// Where a push's documents lie, for [`finalize`]'s scan: one folder, or a tree (its root and
/// the export's scope).
enum Target {
    Flat(String),
    Tree(String, String),
}

/// The wanted documents of a documents export (the parameters document, the parts, the
/// assembly), each with its manifest and final name; `doc` is the assembly document's name.
fn export_wanted(
    files: &Files,
    args: &PushArgs<'_>,
    docs: &Documents,
    doc: &str,
) -> Result<Vec<crate::fusion_sync::Wanted>, PushError> {
    let (_, parts, _, _) = docs;
    let mut wanted = Vec::new();
    if let Some(p) = &shared(files, args.script)?.parameters {
        let mut w = manifest_of(files, p)?;
        w.name = format!("{doc} parameters");
        wanted.push(w);
    }
    for (name, main) in parts {
        let mut w = manifest_of(files, main)?;
        w.name = name.clone();
        wanted.push(w);
    }
    let mut w = manifest_of(files, args.script)?;
    w.name = doc.to_string();
    wanted.push(w);
    Ok(wanted)
}

/// The LAST step of every documents push (FUSION.md §15.7). Fusion pins a reference to a
/// VERSION: once the parameter checks (or anything else) gave the parameters document a newer
/// version, every part still deriving an older one — and the assembly above it — is "out of
/// date" when the user opens it (measured 2026-12-04: after the four parameter checks the
/// parts derived versions 12, 16, 18 of a parameters document at version 20). Rolling back is
/// no way out: `DataFile.promote()` makes the old content a NEW version (measured), newer
/// again than what the parts derive. So the export's documents are read afresh and every
/// part whose references are out of date (`DataFile.hasOutofDateChildReferences`) is brought
/// to the latest versions by its UPDATE script (recomputed, checked against datum's build,
/// stamped) and saved; a document with a visible sketch is tidied (hidden) and saved; then the
/// ASSEMBLY, last: every reference to its latest version, its pose check and motion checks,
/// saved. A document already clean gets no new version. A document EDITED in Fusion since
/// datum saved it is never tidied, stamped or re-signed without `--force` ([`final_plan`]; the
/// assembly then waits too): the push ends `E0929` naming it. Finally every document is read
/// again: one still out of date fails the push (`E0926`). `folders`: the ids the export's documents
/// lie in (the insert / check scripts' folder mark).
fn finalize(
    c: &mut Conn,
    args: &PushArgs<'_>,
    docs: &Documents,
    doc: &str,
    target: &Target,
    folders: &str,
) -> Result<(), PushError> {
    use crate::fusion_sync::plan_scoped;
    use datum_param::targets::fusion::documents::FOLDER_MARK;
    use datum_param::targets::fusion::sync::DOC_ID_MARK;
    let (_, _, asm, motion) = docs;
    let files = c.files.clone();
    let wanted = export_wanted(&files, args, docs, doc)?;
    let hash = crate::fusion_sync::parts_hash(&wanted);
    let identity = wanted
        .last()
        .map(|w| w.identity.clone())
        .unwrap_or_default();
    let updates = header_files(&files, args.script, "UPDATE ")?;
    // (read first: a copy with unsaved changes is refused, never closed)
    let (found, scope) = match target {
        Target::Flat(f) => (scan(c, f)?, None),
        Target::Tree(root, scope) => (scan_tree(c, root)?.0, Some(scope.clone())),
    };
    // (planned with the push's own --force: a document edited in Fusion is matched — it is
    // this export's — but never re-signed as datum's without it, `final_plan`)
    let p = plan_scoped(&wanted, &found, args.force, scope.as_deref());
    c.own = Own::of(&wanted, &found, &p, scope.as_deref());
    // (the parameters document closed: a part reads a derived value only from the saved
    // version of a closed source, §13.6)
    let held: Vec<String> = c.params_open.take().into_iter().collect();
    close_marked(c, "parameters", &held)?;
    let fin = final_plan(&wanted, &found, &p, args.force);
    for name in &fin.edited {
        eprintln!(
            "warning: `{name}` was edited in Fusion since datum saved it — the final step leaves \
             it as it is"
        );
    }
    let mut touched: Vec<String> = Vec::new();
    for &(k, fi, tidy) in &fin.docs {
        let w = &wanted[k];
        let f = &found[fi];
        let extra = tree_attrs(&scope, w);
        let faces = (w.kind == "part" && f.is_compared()).then_some(w.fp.as_str());
        if tidy == Tidy::Update {
            let Some(script) = updates
                .iter()
                .find(|(n, _)| *n == w.name)
                .map(|(_, p)| p.clone())
            else {
                return Err(PushError(format!(
                    "the export lists no UPDATE script for `{}`",
                    w.name
                )));
            };
            println!("part `{}`: references out of date — updated", w.name);
            let id = f.id.clone();
            let mut tries = 0;
            let r = loop {
                let r = retry(c, &format!("updating `{}`", w.name), |c| {
                    close_by_id(c, &id)?;
                    run_scripts(
                        &mut c.mcp,
                        &c.session,
                        &c.files,
                        std::slice::from_ref(&script),
                        1,
                        &[(DOC_ID_MARK, id.as_str())],
                    )
                });
                match r {
                    Err(PushError(m)) if m.contains("reference not updated") && tries < 12 => {
                        tries += 1;
                        pause(10);
                    }
                    other => break other,
                }
            }?;
            print_checks(&r);
            let save = Save::Version {
                id: &id,
                before: f.version,
                what: "datum: references brought up to date",
            };
            let v = finish(c, w, faces, &extra, save)?;
            println!("saved part `{}` v{v} (references up to date)", w.name);
            touched.push(w.name.clone());
        } else {
            let id = f.id.clone();
            retry(c, "opening a document", |c| {
                close_by_id(c, &id)?;
                open_by_id(c, &id)
            })?;
            let save = Save::Version {
                id: &id,
                before: f.version,
                what: "datum: sketches hidden",
            };
            let v = finish(c, w, faces, &extra, save)?;
            println!(
                "saved `{}` v{v} ({} visible sketch(es) hidden)",
                w.name, f.visible_sketches
            );
            touched.push(w.name.clone());
        }
    }
    settle(c)?;
    // The assembly, last.
    if let Some((k, fi)) = fin.assembly {
        let w = &wanted[k];
        let f = &found[fi];
        let counts = w.counts.unwrap_or([0, 0, asm.len()]);
        let checks: Vec<PathBuf> = asm[asm.len().saturating_sub(counts[2])..].to_vec();
        let id = f.id.clone();
        println!(
            "assembly `{}`: references brought to the latest versions",
            w.name
        );
        let last = retry(c, "updating the assembly", |c| {
            let u = open_assembly_updated(c, &id, &identity)?;
            println!(
                "  references updated: {}",
                u.get("updated").unwrap_or(&Value::Null)
            );
            let last = c.run(Ours::Saved(&id), &checks, &[(FOLDER_MARK, folders)], "")?;
            for m in motion.iter() {
                let r = c.run(Ours::Saved(&id), std::slice::from_ref(m), &[], "")?;
                println!("  motion: {}", r.get("result").unwrap_or(&Value::Null));
            }
            Ok(last)
        })?;
        println!("assembly: {}", last.get("result").unwrap_or(&Value::Null));
        let mut extra = tree_attrs(&scope, w);
        if scope.is_some() {
            extra.push(("folders", Some(f.ledger.join(" "))));
        }
        let save = Save::Version {
            id: &id,
            before: f.version,
            what: "datum: references brought up to date",
        };
        let v = finish(c, w, Some(&hash), &extra, save)?;
        println!("saved `{}` v{v} (references up to date)", w.name);
        touched.push(w.name.clone());
    }
    settle(c)?;
    // Every document of the export read again: none may be out of date. Nothing saved since the
    // scan: it read the parts a moment ago; only the assembly, which uses them all, is asked.
    let stale: Vec<String> = {
        let of = || p.steps.iter().filter_map(|s| s.found.map(|i| &found[i]));
        let known = of().filter(|f| touched.is_empty() && f.stale);
        let mut stale: Vec<String> = known.map(|f| f.name.clone()).collect();
        let last = if touched.is_empty() {
            of().count().saturating_sub(1)
        } else {
            0
        };
        let ids: Vec<String> = of().skip(last).map(|f| js_str(&f.id)).collect();
        let r = retry(c, "reading the references", |c| {
            c.small(
                "could not read the documents' references",
                &format!(
                    "function run() {{ const app = adsk.core.Application.get(); const IDS: string[] = \
                     [{}]; const stale: string[] = []; for (const id of IDS) {{ const f: any = \
                     app.data.findFileById(id); if (f && f.hasOutofDateChildReferences) \
                     stale.push(f.name); }} adsk.result = JSON.stringify({{ ok: true, stale }}); }} \
                     run();",
                    ids.join(", ")
                ),
            )
        })?;
        stale.extend(names_of(&r, "stale"));
        stale.dedup();
        stale
    };
    if touched.is_empty() {
        println!("final: every reference current, no sketch visible — nothing to save");
    } else {
        println!(
            "final: {} document(s) brought up to date: {}",
            touched.len(),
            touched
                .iter()
                .map(|n| format!("`{n}`"))
                .collect::<Vec<_>>()
                .join(", ")
        );
    }
    if !fin.edited.is_empty() {
        let names: Vec<String> = fin.edited.iter().map(|n| format!("`{n}`")).collect();
        let (was, it, it_is) = if fin.edited.len() == 1 {
            ("was", "it", "it is")
        } else {
            ("were", "them", "they are")
        };
        return Err(PushError(format!(
            "{SYNC_MARK}{} {was} edited in Fusion since datum saved {it} — the final step left \
             {it} as {it_is} (references and sketches not brought up to date, nothing re-signed \
             as datum's work){}: undo the edit in Fusion (restore the version datum saved) and \
             run the same command again, or pass --force to bring {it} up to date as datum's \
             (the edit stays in the version history)",
            names.join(", "),
            if fin.waits {
                ", and the assembly waits for it"
            } else {
                ""
            },
        )));
    }
    if !stale.is_empty() {
        return Err(PushError(format!(
            "{CHECK_MARK}after the push {} document(s) still reference older versions: {} — \
             run the same command again",
            stale.len(),
            stale.join(", ")
        )));
    }
    println!("final check: no document of the export has an out-of-date reference");
    Ok(())
}

/// What the final step does with one document of the export (FUSION.md §15.7).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Tidy {
    /// A part whose references are out of date: its UPDATE script (checked), stamped, saved.
    Update,
    /// A visible sketch: hidden, stamped, saved.
    Hide,
}

/// The final step's plan (FUSION.md §15.7), from the push's plan `p` of the documents read
/// afresh.
#[derive(Debug, Default, PartialEq)]
struct FinalPlan {
    /// The parameters document and the parts to tidy: (wanted, found, what), in plan order.
    docs: Vec<(usize, usize, Tidy)>,
    /// The assembly (wanted, found), brought up to date after them.
    assembly: Option<(usize, usize)>,
    /// The assembly would be brought up to date but waits for a document edited in Fusion.
    waits: bool,
    /// Documents the step would touch that were EDITED in Fusion since datum saved them
    /// (`Found::hand_edited`): without `force` left as they are — never re-signed (`sig`) as
    /// datum's own, which the next push would then overwrite — and reported (`E0929`).
    edited: Vec<String>,
}

fn final_plan(
    wanted: &[crate::fusion_sync::Wanted],
    found: &[crate::fusion_sync::Found],
    p: &crate::fusion_sync::Plan,
    force: bool,
) -> FinalPlan {
    use crate::fusion_sync::Action;
    let mut out = FinalPlan::default();
    let mut asm = None;
    for st in &p.steps {
        let w = &wanted[st.wanted];
        let Some(fi) = st.found else { continue };
        if st.action == Action::Create {
            continue;
        }
        let f = &found[fi];
        if w.kind == "assembly" {
            asm = Some((st.wanted, fi));
            continue;
        }
        let tidy = if f.stale && w.kind == "part" {
            Tidy::Update
        } else if f.visible_sketches > 0 {
            Tidy::Hide
        } else {
            continue;
        };
        if f.hand_edited() && !force {
            out.edited.push(f.name.clone());
            continue;
        }
        out.docs.push((st.wanted, fi, tidy));
    }
    if let Some((k, fi)) = asm {
        let f = &found[fi];
        if !out.docs.is_empty() || f.stale || f.outdated || f.visible_sketches > 0 {
            if f.hand_edited() && !force {
                out.edited.push(f.name.clone());
            } else if out.edited.is_empty() {
                out.assembly = Some((k, fi));
            } else {
                // its pose check would judge the edit: it waits until that is resolved
                out.waits = true;
            }
        }
    }
    out
}

/// The end of an incremental push: which documents got a new version, then `E0926` for
/// parts saved although their check failed (`--keep-going`).
fn report_failed(failed: &[String], versions: &[String]) -> Result<(), PushError> {
    if versions.is_empty() {
        println!("up to date: no document changed");
    } else {
        println!(
            "new versions: {} — {}",
            versions.len(),
            versions
                .iter()
                .map(|n| format!("`{n}`"))
                .collect::<Vec<_>>()
                .join(", ")
        );
    }
    if failed.is_empty() {
        Ok(())
    } else {
        Err(PushError(format!(
            "{CHECK_MARK}{} part(s) do not match datum's geometry (saved anyway, --keep-going): {}",
            failed.len(),
            failed.join(", ")
        )))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Value: protects=a resumed rebuild that keeps nothing (only the first group's mark
    // equal) rebuilds the part whole in its own document; fails_when=it resumes at mark 0,
    // whose stage makes a NEW document, and the save of the part fails (`document must be
    // saved with saveAs first`, the Zentrifuge's lid, 2026-12-17); seam=resume_point
    #[test]
    fn a_resume_that_keeps_nothing_is_a_whole_rebuild() {
        let h = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let m = |v: &[(&str, u64)]| {
            v.iter()
                .enumerate()
                .map(|(g, (s, p))| (g as u64, s.to_string(), *p))
                .collect::<Vec<_>>()
        };
        let marks = m(&[("a", 0), ("b", 30), ("c", 32)]);
        assert_eq!(resume_point(&h(&["x", "b", "c"]), &marks), None);
        assert_eq!(resume_point(&h(&["a", "x", "c"]), &marks), None);
        assert_eq!(resume_point(&h(&["a", "b", "x"]), &marks), Some((1, 30)));
        assert_eq!(resume_point(&h(&["a", "b", "c"]), &marks), Some((2, 32)));
    }

    #[test]
    fn layout_reads_only_build_assignments_in_timeline_order() {
        let script = "function extrude(root, sk) {}\n  deriveParams('x');\n  b0_0 = prismAt(root, 'box');\n  \
                      const f0_1 = extrude(root, sk);\n  // thread(root, ignored)\n  \
                      const f0_2 = sweep(root, path);\n  const f0_3 = thread(root, 'M8');";
        assert_eq!(super::feature_layout(script), "DEEST");
    }

    // Value: protects=a file Fusion is still uploading is neither someone else's document nor a
    // missing one (made twice); seam=folder listing; no_claim=Fusion's own listing.
    #[test]
    fn an_uploading_file_is_no_document_of_its_own() {
        let mut l = json!({ "files": [
            ["C:/Users/x/A.f3d", "A", 1, "f3d", "P", ""],
            ["urn:a", "A", 1, "f3d", "P", "v:a"],
            ["C:/Users/x/B.f3d", "B", 1, "f3d", "P", ""],
            ["urn:b", "B", 1, "f3d", "other", "v:b"],
        ] });
        assert_eq!(super::drop_placeholders(&mut l), ["`B`"]);
        let ids: Vec<&str> = l["files"]
            .as_array()
            .unwrap()
            .iter()
            .map(|f| f[0].as_str().unwrap())
            .collect();
        assert_eq!(ids, ["urn:a", "urn:b"]);
        assert!(super::drop_placeholders(&mut l).is_empty());
        assert!(super::drop_placeholders(&mut json!({ "ok": true })).is_empty());
    }

    // Value: protects=a document is taken as known without asking the server only while its
    // listed version is the one datum read or saved, nobody has it open, and every document it
    // uses is still at the version it uses; fails_when=a part's new version leaves the assembly
    // "up to date"; seam=folder listing + scan cache; no_claim=Fusion's own listing.
    #[test]
    fn a_listing_confirms_a_document_only_with_everything_it_uses() {
        let list = |part: u64, open: &[&str]| {
            super::Listing::of(&json!({
                "app": "2707", "open": open,
                "files": [["asm", "A", 3, "f3d", "", "v:asm3"], ["part", "P", part, "f3d", "", "v:p"]],
            }))
        };
        let row = json!({ "revision": "2707|v:asm3", "refs": [["part", 5]] });
        assert!(list(5, &[]).confirms("asm", &row));
        assert!(!list(6, &[]).confirms("asm", &row), "a newer part");
        assert!(!list(5, &["asm"]).confirms("asm", &row), "open in Fusion");
        assert!(!list(5, &[]).confirms("gone", &row));
        for (k, v) in [
            ("revision", json!("2707|v:asm2")),
            ("revision", json!("2708|v:asm3")),
            ("revision", json!("")),
            ("refs", json!([["outside", 1]])),
            ("refs", Value::Null),
        ] {
            let mut r = row.clone();
            r[k] = v;
            assert!(!list(5, &[]).confirms("asm", &r), "{r}");
        }
        // a file whose listed version is not the latest names none
        let old = json!({ "app": "2707", "files": [["asm", "A", 3, "f3d", "", ""]] });
        let r = json!({ "revision": "2707|", "refs": [] });
        assert!(!super::Listing::of(&old).confirms("asm", &r));
    }

    // Value: protects=a desktop push joins only the stages of one build, from that build's own
    // whole script, and runs the export's files as they are otherwise; seam=run order + stages.
    #[test]
    fn stages_are_joined_only_from_the_parts_whole_build() {
        let (dir, out) = (tempfile::tempdir().unwrap(), tempfile::tempdir().unwrap());
        let file = |n: &str, text: &str| {
            let p = dir.path().join(n);
            std::fs::write(&p, text).unwrap();
            p
        };
        let whole = "// datum export a.fusion 1\nfunction run() {\n  app.documents.add(1);\n  \
                     const x = 1;\n  const y = 2;\n}\n\nrun();\n";
        let readable = file("a.fusion.resume.ts", whole);
        let stages = vec![file("a.fusion.stage-01.ts", ""), file("a.fusion.ts", "")];
        let same = |o: &[PathBuf], r: Option<&Path>, max: usize| {
            super::joined(&Files::default(), o.to_vec(), r, max, out.path())
                .ok()
                .unwrap()
                == o
        };
        let j = super::joined(
            &Files::default(),
            stages.clone(),
            Some(&readable),
            100_000,
            out.path(),
        );
        let j = j.ok().unwrap();
        assert_eq!(j.len(), 1);
        assert_eq!(j[0].parent(), Some(out.path()), "beside the user's export");
        let text = std::fs::read_to_string(&j[0]).unwrap();
        // the build from its new document on, not a stage that needs one before it
        for part in ["documents.add(1)", "x=1", "y=2", "run();"] {
            assert!(text.contains(part), "{part}: {text}");
        }
        // nothing to join it from; one script already; data scripts, which only it lists
        assert!(same(&stages, None, 100_000));
        assert!(same(&stages[1..], Some(&readable), 100_000));
        let data = vec![file("a.fusion.data-01.ts", ""), stages[1].clone()];
        assert!(same(&data, Some(&readable), 100_000));
        // too small a limit for the build
        assert!(same(&stages, Some(&readable), 10));
    }

    // Value: protects=cleaning up in the user's own Fusion closes only designs that were never
    // saved AND were made by this very run; seam=script text; no_claim=Fusion.
    #[test]
    fn cleaning_up_closes_only_what_this_run_made_and_did_not_save() {
        let js = super::drop_unsaved_js("run-1");
        let at = |s: &str| js.find(s).unwrap_or_else(|| panic!("no `{s}`: {js}"));
        assert!(at("if (x.dataFile) continue;") < at("shut.push(x)"));
        assert!(at(r#"a.value === "run-1") shut.push(x)"#) > 0);
        assert!(at("itemByName('datum', 'run')") < at("shut.push(x)"));
        assert_eq!(js.matches(".close(").count(), 1);
        // the mark it looks for is the one a new document gets; none in a cloud session
        assert!(super::new_doc_js(true, "run-1").contains(r#"add('datum', 'run', "run-1")"#));
        assert_eq!(
            super::new_doc_js(false, "run-1"),
            super::new_doc_js(false, "x")
        );
        // a dry run changed nothing: it closes nothing either
        let mut c = offline();
        c.mcp.desktop = true;
        for (dry, open) in [(true, Some("urn:p".to_string())), (false, None)] {
            c.params_open = Some("urn:p".into());
            super::clean_up(&mut c, &push_args(dry, false));
            assert_eq!(c.params_open, open);
        }
    }

    // Value: protects=a stamp, a save or a go-on script never works on the document the user
    // happens to look at; fails_when=it reads the active document before the guard; seam=script
    // text sent; no_claim=Fusion.
    #[test]
    fn a_script_brings_its_own_document_to_the_front_first() {
        let mut c = offline();
        assert_eq!(c.ours(Ours::New) + &c.ours(Ours::Saved("urn:a")), "");
        c.mcp.desktop = true;
        let w = wanted_part();
        for on in [Ours::New, Ours::Saved("urn:a")] {
            let ours = c.ours(on);
            let js = super::stamp_js(&w, None, &[], &ours, "");
            let at = |s: &str| js.find(s).unwrap_or_else(|| panic!("no `{s}`: {js}"));
            assert!(ours.contains(".activate()") && at(&ours) < at("function run()"));
        }

        let dir = tempfile::tempdir().unwrap();
        let file = |n: &str, text: &str| {
            let p = dir.path().join(n);
            std::fs::write(&p, text).unwrap();
            p
        };
        let first = file("1.ts", &format!("one(); {}", super::new_doc_js(false, "")));
        let (first, second) = (first, file("2.ts", "two();"));
        let (url, t) = desktop::tests::serve(4);
        c.mcp = Mcp::open(true, url, String::new())
            .map_err(|e| e.0)
            .unwrap();
        // the script that makes the document cannot look for it, the next one does
        let build = [first, second.clone()];
        c.run(Ours::New, &build, &[], "").map_err(|e| e.0).unwrap();
        // a script that goes on with an open document always does
        let on = Ours::Saved("urn:a");
        c.run(on, &build[..1], &[], "").map_err(|e| e.0).unwrap();
        c.run(on, &[second], &[], "").map_err(|e| e.0).unwrap();
        let seen = t.join().unwrap();
        let sent = |k: usize, code: &str| {
            let (js, at) = (&seen[3 + k], seen[3 + k].find(code).unwrap());
            js[..at].contains(".activate()")
        };
        assert!(
            !sent(0, "one();") && seen[3].contains("'run'"),
            "{}",
            seen[3]
        );
        assert!(sent(1, "two();") && sent(3, "two();"));
        // (a rebuild in place: the wiped document found where the build makes a new one)
        assert!(
            !sent(2, "one();") && seen[5].contains("urn:a"),
            "{}",
            seen[5]
        );
        assert!(!seen[5].contains("documents.add("), "{}", seen[5]);
    }

    // Value: protects=a part nobody touched is not refused as edited in Fusion (E0929) because
    // Fusion spells a tiny number another way once the file was closed (a comma in a German
    // one, measured 2026-12-22); seam=script text; no_claim=Fusion's spelling.
    #[test]
    fn the_signature_reads_a_number_with_a_comma_as_with_a_point() {
        let js = super::SIG_JS;
        assert!(js.contains("e.replace(/([0-9]),([0-9]+E[-+]?[0-9])/g, '$1.$2')"));
        assert_eq!(js.matches("point(p.expression)").count(), 2);
        assert_eq!(js.matches("p.expression").count(), 2, "one read as it is");
        // the recipe stays: a document stamped before is compared as before
        assert!(js.contains("SIG_V = '2:'"));
    }

    // Value: protects=a part whose reference Fusion has not loaded (`documentReferences` is empty
    // right after opening, measured 2026-12-22) is never remembered as one that uses nothing:
    // its next scan would not see that it is out of date; seam=script text; no_claim=Fusion.
    #[test]
    fn a_part_that_derives_is_never_read_as_one_without_references() {
        let at = |s: &str| super::ROW_JS.find(s).unwrap_or_else(|| panic!("no `{s}`"));
        assert!(at("if (!out.length && datumUses(") < at("doc.dataFile.childReferences"));
        assert!(at("doc.dataFile.childReferences") < at("if (!out.length) return null; } return"));
        assert!(at("adsk.fusion.DeriveFeature.classType()") < at("function datumRefs("));
    }

    // Value: protects=a scan sees that a part lost its link to the parameters document, so the
    // plan rebuilds it (`fusion_sync`); seam=the script sent and its reply; no_claim=Fusion.
    #[test]
    fn a_scan_tells_a_part_that_lost_its_link() {
        let file = |id: &str| json!([id, id, 2, "f3d", "", "v2"]);
        let row = |id: &str, lost: bool| json!({ "id": id, "key": "k", "lost": lost });
        let (url, t) = desktop::tests::cloud(vec![
            json!({ "ok": true, "app": "2707", "open": [], "files": [file("urn:a"), file("urn:b")] }),
            json!({ "ok": true }),
            json!({ "ok": true, "rows": [row("urn:a", true), row("urn:b", false)] }),
        ]);
        let mut c = offline();
        c.mcp = Mcp::open(false, url, String::new())
            .map_err(|e| e.0)
            .unwrap();
        let found = super::scan(&mut c, "urn:folder").map_err(|e| e.0).unwrap();
        let lost: Vec<bool> = found.iter().map(|f| f.lost).collect();
        assert_eq!(lost, [true, false]);
        let seen = t.join().unwrap();
        for part in ["function datumLost(", "row.lost = datumLost(d)"] {
            assert!(seen[4].contains(part), "{part}: {}", seen[4]);
        }
    }

    // Value: protects=an edit in place opens the part before the parameters document, in the
    // cloud as in the user's own Fusion (after it, the part loses its link to it when it is
    // saved, measured 2026-12-22 and 2026-12-23), and a part whose link is lost is rebuilt
    // instead; seam=the order of the scripts sent; no_claim=Fusion.
    #[test]
    fn an_edit_in_place_opens_the_part_before_the_parameters() {
        let dir = tempfile::tempdir().unwrap();
        let file = |n: &str, text: String| {
            let p = dir.path().join(n);
            std::fs::write(&p, text).unwrap();
            p
        };
        let build = [file(
            "build.ts",
            format!("scratch(); {}", super::new_doc_js(false, "")),
        )];
        let edit = file("edit.ts", "edit();".into());
        for (local, lost) in [(true, false), (true, true), (false, false), (false, true)] {
            let mut replies = vec![json!({ "ok": true }); if lost { 4 } else { 10 }];
            replies[3]["lost"] = lost.into();
            // (how many requests a session starts with)
            let (first, (url, t)) = match local {
                true => (3, desktop::tests::fusion(replies)),
                false => (2, desktop::tests::cloud(replies)),
            };
            let mut c = offline();
            c.mcp = Mcp::open(local, url, String::new())
                .map_err(|e| e.0)
                .unwrap();
            c.params_open = Some("urn:params".into());
            let params = Some("urn:params".to_string());
            let r = super::edit_part(&mut c, "urn:part", &build, &edit, &params);
            assert_eq!(r.map_err(|e| e.0).unwrap().is_none(), lost);
            // (the server waits for every call: fewer than expected fail below, not hang)
            while c.small("", "end();").is_ok() {}
            let seen = t.join().unwrap().split_off(first);
            let at = |s: &str| seen.iter().position(|q| q.contains(s));
            let opened = seen
                .iter()
                .position(|q| q.contains("urn:part") && q.contains("updateAllReferences()"));
            assert_eq!(opened, Some(3), "local {local}, lost {lost}");
            assert!(seen[1].contains("shut") && seen[1].contains("parameters"));
            assert_eq!(at("scratch();"), (!lost).then_some(5));
            assert_eq!(at("edit();"), (!lost).then_some(7));
            if !lost {
                // (marked in the call that makes it, so that one that fails can be closed)
                let mark = r#"'scratch', \"scratch urn:part\""#;
                assert!(seen[5].contains(mark), "{}", seen[5]);
                assert!(seen[4].contains("urn:params") && seen[4].contains("documents.open("));
            }
        }
    }

    // Value: protects=a copy someone changed while the push ran is never closed unsaved, and
    // nothing else is closed before that is known; seam=script text; no_claim=Fusion.
    #[test]
    fn closing_a_copy_refuses_someones_changes_first() {
        let ids = ["urn:a".to_string()];
        let dirty = [("urn:d".to_string(), "2:ab".to_string())];
        let js = super::close_copies_js(&ids, true, &dirty);
        let at = |s: &str| js.find(s).unwrap_or_else(|| panic!("no `{s}`: {js}"));
        assert!(at("!datumLeftover(x)) unsaved.push") < at("throw new Error("));
        assert!(at("throw new Error(") < at("x.close(false)"));
        assert!(js.contains(SYNC_MARK));
        // what Fusion changed as it opened the file, and nothing since
        assert!(js.contains(r#"DIRTY: string[][] = [["urn:d", "2:ab"]]"#));
        assert!(js.contains("!datumAsOpened(x)") && js.contains("datumSig(d) === q[1]"));
        assert!(js.contains("if (true && x.isModified"));
        // a cloud session has no other user
        assert!(super::close_copies_js(&ids, false, &[]).contains("if (false && x.isModified"));
        assert!(super::open_js("urn:a", true).contains("if (true && doc && doc.isModified"));
    }

    #[test]
    fn only_a_passing_failure_is_tried_again() {
        let (checks, edits) = (format!("{CHECK_MARK}x"), format!("{SYNC_MARK}x"));
        for never in [checks.as_str(), edits.as_str(), "TypeError: x"] {
            assert_eq!(super::retries(never), (0, None), "{never}");
        }
        assert_eq!(super::retries("transport error"), (3, None));
        // an insert Fusion refuses works a moment later
        assert_eq!(super::retries(super::NOT_READY), (10, Some(2)));
    }

    // Value: protects=a parameter check compares what the step before saved, not the version
    // the cloud still had; seam=the uploads waited for; no_claim=Fusion's uploads.
    #[test]
    fn a_check_step_knows_which_document_it_saved() {
        let by = |l| super::step_doc(l, "PARAMS", "ASM");
        for (label, doc) in [
            ("set", "PARAMS"),
            ("reset", "PARAMS"),
            ("part Lid 2", "Lid 2"),
            ("part Lid 2 back", "Lid 2"),
            ("assembly", "ASM"),
            ("assembly back", "ASM"),
        ] {
            assert_eq!(by(label), doc, "{label}");
        }
        let mut saves = super::CheckSaves::default();
        saves.files.insert("A".into(), ("urn:a".into(), 4));
        for name in ["A", "B", "A"] {
            saves.add(name);
        }
        let up = |before| desktop::Upload::Version {
            id: "urn:a".into(),
            before,
        };
        assert_eq!(saves.open, [up(4), up(5)]);
    }

    #[test]
    fn build_hints_distinguish_library_reads_and_legacy_scripts() {
        let s = "function run() {\n  TLM(0, 'abc');\n  TLM(1, 'def');\n}";
        assert!(build_hints("function run() {}").is_none());
        let build = build_hints(s).unwrap();
        assert_eq!((build.groups, build.first_mark.as_str()), (2, "abc"));
        assert!(!build.library);
        let with_library = format!("function D_x() {{ return datumLib('id','x'); }}\n{s}");
        assert!(build_hints(&with_library).unwrap().library);
    }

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
        let names: Vec<String> = run_order(&Files::default(), &main)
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
        for f in [
            "m.fusion.parameters.ts",
            "m.fusion.pcheck-01-01.ts",
            "m.fusion.pcheck-01-02.ts",
        ] {
            std::fs::write(dir.path().join(f), "// datum export m.fusion 0123\n").unwrap();
        }
        let s = shared(&Files::default(), &main).ok().unwrap();
        assert_eq!(
            s.parameters.unwrap().file_name().unwrap(),
            "m.fusion.parameters.ts"
        );
        let checks: Vec<&str> = s.checks.iter().map(|(w, _)| w.as_str()).collect();
        assert_eq!(checks, ["1 c.tb=4mm set", "1 c.tb=4mm part a"]);
        std::fs::remove_file(dir.path().join("m.fusion.pcheck-01-02.ts")).unwrap();
        assert!(
            shared(&Files::default(), &main).is_err(),
            "a listed script that is missing is refused"
        );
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
        for f in [
            "m.fusion.data-01.ts",
            "m.fusion.data-02.ts",
            "m.fusion.stage-01.ts",
        ] {
            std::fs::write(dir.path().join(f), "// datum export m.fusion 0123\n").unwrap();
        }
        let names: Vec<String> = run_order(&Files::default(), &main)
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
        let s = super::foreign_script(
            "urn:f",
            &["3-BS-A-2001_Kopf".to_string(), "a'b".to_string()],
        );
        assert!(s.contains("findFolderById(\"urn:f\")"), "{s}");
        assert!(s.contains("[\"3-BS-A-2001_Kopf\", \"a'b\"]"), "{s}");
        assert!(s.contains("itemByName('datum', 'export')"));
        assert!(s.contains("itemByName('datum', 'parameters')"));
        // only a copy it opened itself is closed: an open one may hold unsaved changes
        assert!(
            s.contains("const doc = open || app.documents.open(file, false)"),
            "{s}"
        );
        assert!(s.contains("if (!open) doc.close(false)"), "{s}");
        assert_eq!(s.matches(".close(").count(), 1, "{s}");
    }

    // Value: protects=the scan before a push (and before the parameter checks) never closes a
    // copy with someone's unsaved changes — refused E0929 — but closes datum's OWN unfinished
    // copy (a run in a reused session stopped while changing it: stamped `datum` / `work` or
    // `rebuild` at its file's latest version) unsaved, so running the same command again goes
    // on instead of asking to save a half-wiped part; nothing is closed while anything is
    // refused; fails_when=any modified copy is closed, or datum's leftover is refused again;
    // why_new=fix-check review (E0929 after E0930's "run the same command again");
    // seam=unsaved_js + sync::LEFTOVER_FN; no_claim=Fusion's isModified / latestVersionNumber
    #[test]
    fn the_scan_never_closes_a_document_with_unsaved_changes() {
        let ids = ["urn:a".to_string(), "urn:b".to_string()];
        let s = super::unsaved_js(&ids, false, false);
        assert!(s.contains("[\"urn:a\", \"urn:b\"]"), "{s}");
        assert!(s.contains("KEYS.indexOf(x.dataFile.id)"), "{s}");
        assert!(s.contains("!x.isModified) continue;"), "{s}");
        // only datum's own leftover is closed — and only when nothing is refused
        assert!(
            s.contains(datum_param::targets::fusion::sync::LEFTOVER_FN),
            "{s}"
        );
        assert!(
            s.contains(
                "if (datumLeftover(x)) left.push(x); else unsaved.push(x.dataFile.name); } if \
                 (!unsaved.length) for (const x of left) { closed.push(x.dataFile.name); \
                 x.close(false); }"
            ),
            "{s}"
        );
        assert_eq!(s.matches(".close(").count(), 1, "{s}");
        // the parameter checks open documents by name (and close open copies of that name)
        let s = super::unsaved_js(&["O'Brien parameters".to_string()], true, false);
        assert!(s.contains("KEYS.indexOf(x.dataFile.name)"), "{s}");
        assert!(s.contains("[\"O'Brien parameters\"]"), "{s}");
        assert_eq!(s.matches(".close(").count(), 1, "{s}");
        // datum's own: modified, saved before, its work stamp at the file's LATEST version (a
        // stamp saved into a version names an older one: a user's edit of it is never datum's)
        let l = datum_param::targets::fusion::sync::LEFTOVER_FN;
        assert!(
            l.contains("if (!x || !x.isModified || !x.dataFile) return false;")
                && l.contains("const v = String(x.dataFile.latestVersionNumber);")
                && l.contains("for (const n of ['work', 'rebuild'])")
                && l.contains("if (a && a.value === v) return true;"),
            "{l}"
        );
        assert!(
            super::check_unsaved(&json!({ "ok": true, "unsaved": [], "closed": ["P"] })).is_ok()
        );
        assert!(
            super::check_unsaved(&json!({ "ok": true, "unsaved": ["P"], "closed": [] })).is_err()
        );
        assert_eq!(
            super::unsaved_names(&json!({ "ok": true, "unsaved": ["b", "a", "b"] })),
            ["a", "b"]
        );
        assert!(super::refuse_unsaved(&[]).is_ok());
        let e = super::refuse_unsaved(&["3-BS-A-2001_Kopf".to_string()])
            .err()
            .unwrap()
            .0;
        assert!(e.starts_with(super::SYNC_MARK), "E0929: {e}");
        assert!(
            e.contains(
                "document `3-BS-A-2001_Kopf` has unsaved changes in Fusion — save or close it \
                 first"
            ),
            "{e}"
        );
        assert!(!super::transient(&e), "a refusal is never tried again");
    }

    // Value: protects=closing "the parameters document" closes only THIS export's (the ids the
    // plan matched, else its export stamp `<stem>.<tag> (…)` — in a tree its scope), never
    // another export's open elsewhere in the session, and never a copy with someone's unsaved
    // changes — that is refused (E0929); a copy datum itself opened in this run or datum's own
    // unfinished copy is closed; fails_when=every document stamped `datum` / `parameters` is
    // closed with `close(false)` again; why_new=fix-check review (close_marked discarded another
    // export's unsaved parameter edits); seam=close_marked_js / refuse_marked / Own::of;
    // no_claim=Fusion's isModified
    #[test]
    fn closing_the_parameters_document_touches_only_this_exports_and_no_unsaved_changes() {
        use crate::fusion_sync::{plan_scoped, Found, Wanted};
        use datum_param::targets::fusion::sync::LEFTOVER_FN;
        let own = super::Own {
            ids: vec!["urn:p".into()],
            root: Some(("rig".into(), "fusion".into())),
            scope: None,
        };
        let s = super::close_marked_js("parameters", &own, &["urn:held".to_string()], &[]);
        assert!(s.starts_with(LEFTOVER_FN), "{s}");
        assert!(s.contains("itemByName('datum', \"parameters\")"), "{s}");
        assert!(
            s.contains("IDS: string[] = [\"urn:p\"], HELD: string[] = [\"urn:held\"]"),
            "{s}"
        );
        assert!(
            s.contains("const STEM: string = \"rig\", TAG: string = \"fusion\";"),
            "{s}"
        );
        assert!(s.contains("const SCOPE: string | null = null;"), "{s}");
        // this export's: its id, else its stamp's root (`rig.fusion (assembly) <hash>`), in a
        // tree its scope; another export's is never touched
        assert!(
            s.contains("f[0] === STEM && f[f.length - 1] === TAG"),
            "{s}"
        );
        assert!(
            s.contains(
                "const ours = (id !== null && IDS.indexOf(id) >= 0) || (SCOPE !== null && sc ? \
                 sc.value === SCOPE : stamp); if (!ours) { other++; continue; }"
            ),
            "{s}"
        );
        // closed only unmodified, held by datum, or datum's own unfinished copy; else named
        assert!(
            s.contains(
                "if (!d.isModified || (id !== null && HELD.indexOf(id) >= 0) || \
                 datumLeftover(d) || datumAsOpened(d)) shut.push(d); else unsaved.push("
            ),
            "{s}"
        );
        assert_eq!(s.matches(".close(").count(), 1, "{s}");
        assert!(s.contains("for (const d of shut) d.close(false);"), "{s}");
        // a tree push: the scope decides
        let tree = super::Own {
            scope: Some("name:m.datum:rig:r".into()),
            ..own.clone()
        };
        assert!(super::close_marked_js("parameters", &tree, &[], &[])
            .contains("const SCOPE: string | null = \"name:m.datum:rig:r\";"));
        // nothing known: nothing is this export's (no id, no root)
        let none = super::close_marked_js("parameters", &super::Own::default(), &[], &[]);
        assert!(
            none.contains("IDS: string[] = [], HELD: string[] = []; const STEM: string = \"\"")
                && none.contains("STEM !== ''"),
            "{none}"
        );
        // someone's unsaved changes: refused (E0929), never retried
        assert!(super::refuse_marked(&[]).is_ok());
        let e = super::refuse_marked(&["rig parameters".to_string()])
            .err()
            .unwrap()
            .0;
        assert!(e.starts_with(super::SYNC_MARK), "E0929: {e}");
        assert!(
            e.contains("`rig parameters` is open in the session with unsaved changes"),
            "{e}"
        );
        assert!(!super::transient(&e));
        // Own::of: the documents the plan matched, the export's root
        let w = |kind: &str, key: &str, name: &str, identity: &str| Wanted {
            kind: kind.into(),
            key: key.into(),
            name: name.into(),
            legacy: None,
            identity: identity.into(),
            fp: "f".into(),
            structure: "s2:s".into(),
            build: None,
            counts: Some([1, 1, 1]),
            folder: None,
            folder_error: None,
        };
        let wanted = vec![
            w(
                "parameters",
                "parameters",
                "rig parameters",
                "rig.fusion (assembly) 1",
            ),
            w("assembly", "assembly", "rig", "rig.fusion (assembly) 1"),
        ];
        let mut found: Vec<Found> = wanted
            .iter()
            .enumerate()
            .map(|(i, w)| Found {
                id: format!("urn:{i}"),
                name: w.name.clone(),
                key: Some(w.key.clone()),
                fp: Some(w.fp.clone()),
                structure: Some(w.structure.clone()),
                export: (w.kind != "parameters").then(|| w.identity.clone()),
                parameters: (w.kind == "parameters").then(|| w.identity.clone()),
                ..Found::default()
            })
            .collect();
        // another design's parameters document in the same folder: never this export's
        found.push(Found {
            id: "urn:zeug".into(),
            name: "zeug parameters".into(),
            key: Some("parameters".into()),
            parameters: Some("zeug.fusion (assembly) 9".into()),
            ..Found::default()
        });
        let p = plan_scoped(&wanted, &found, false, None);
        let o = super::Own::of(&wanted, &found, &p, None);
        assert_eq!(o.ids, ["urn:0", "urn:1"]);
        assert_eq!(o.root, Some(("rig".to_string(), "fusion".to_string())));
        assert_eq!(o.scope, None);
    }

    // Value: protects=every script fusion-push runs that changes a saved document marks it as
    // datum's work (`sync::WORK_FN`) once its references are up to date and before it changes
    // anything, and the wipe's `rebuild` stamp carries the version — so a run that stops (E0930,
    // a lost engine) leaves a copy the next run in the same session closes unsaved
    // (`LEFTOVER_FN`) instead of refusing it and asking to save a half-wiped part; fails_when=a
    // script changes a document unmarked; why_new=fix-check review; seam=wipe_part_js /
    // WIPE_PARAMETERS_JS / wipe_assembly_js / resume_marks_js / assembly_refs_js / stamp_js;
    // no_claim=Fusion
    #[test]
    fn every_script_that_changes_a_saved_document_marks_it_as_datums_work() {
        use datum_param::targets::fusion::sync::WORK_FN;
        let order = |what: &str, s: &str, seq: &[&str]| {
            assert!(s.starts_with(WORK_FN) || s.contains(WORK_FN), "{what}: {s}");
            let run = &s[s.find("function run()").expect("run")..];
            let at: Vec<usize> = seq
                .iter()
                .map(|n| {
                    run.find(n)
                        .unwrap_or_else(|| panic!("{what}: no `{n}`: {run}"))
                })
                .collect();
            assert!(
                at.windows(2).all(|p| p[0] < p[1]),
                "{what}: {seq:?} out of order: {run}"
            );
        };
        order(
            "wipe",
            &super::wipe_part_js("urn:x"),
            &[
                "datumWork(doc)",
                "updateAllReferences()",
                "datumWork(app.activeDocument)",
                "deleteMe()",
            ],
        );
        assert!(super::WIPE_PARAMETERS_JS.contains(
            "d.attributes.add('datum', 'rebuild', df ? String(df.latestVersionNumber) : '0')"
        ));
        order(
            "wipe the assembly",
            &super::wipe_assembly_js("urn:a"),
            &[
                "doc.activate()",
                "datumWork(doc)",
                "deleteMe()",
                "'rebuild', doc.dataFile ? String(doc.dataFile.latestVersionNumber)",
            ],
        );
        order(
            "resume",
            &super::open_part_js("urn:x"),
            &[
                "datumWork(doc)",
                "updateAllReferences()",
                "datumWork(app.activeDocument)",
            ],
        );
        order(
            "assembly update",
            &super::assembly_refs_js("urn:a", "x (assembly) 1"),
            &[
                "datumWork(doc0)",
                "getLatestVersion()",
                "datumWork(app.activeDocument)",
                "'datum', 'export'",
                "computeAll()",
            ],
        );
        let w = wanted_part();
        order(
            "stamp",
            &super::stamp_js(&w, None, &[], "", ""),
            &["datumWork(doc)", "set('key'", "datumSig(d, lay)"],
        );
    }

    #[test]
    fn a_name_goes_into_a_check_script_as_a_complete_escaped_literal() {
        use datum_param::targets::fusion::documents::{
            ASSEMBLY_DOC_MARK, FOLDER_MARK, PARAMETERS_DOC_MARK,
        };
        let code = format!(
            "for (const fid of '{FOLDER_MARK}'.split(' ')) {{}}\nconst doc = \
             openDoc('{PARAMETERS_DOC_MARK}');\nupdateRefs(openDoc(\"{ASSEMBLY_DOC_MARK}\"));\n"
        );
        let marks = [
            (FOLDER_MARK, "urn:f1 urn:f2"),
            (PARAMETERS_DOC_MARK, "O'Brien parameters"),
            (
                ASSEMBLY_DOC_MARK,
                "a\\b \"c\"\n\u{2028}@datum-parameters-doc@",
            ),
        ];
        let out = super::fill_literals(&code, &marks).unwrap();
        assert_eq!(
            out,
            "for (const fid of 'urn:f1 urn:f2'.split(' ')) {}\nconst doc = openDoc('O\\'Brien \
             parameters');\nupdateRefs(openDoc(\"a\\\\b \\\"c\\\"\\u000a\\u2028@datum-parameters-doc@\"));\n"
        );
        // As the export writes it: minified, with quotes of the minifier's choice.
        let small = datum_param::targets::fusion::minify::minify(&code);
        assert!(small.contains(&format!("`{FOLDER_MARK}`")), "{small}");
        let out = super::fill_literals(&small, &marks).unwrap();
        assert!(out.contains(r#"of"urn:f1 urn:f2".split"#), "{out}");
        assert!(!out.contains(FOLDER_MARK) && !out.contains(ASSEMBLY_DOC_MARK));
        // A placeholder that is no string literal of its own: refused, never half filled.
        let bad = format!("openDoc('x {PARAMETERS_DOC_MARK}')");
        assert!(super::fill_literals(&bad, &marks)
            .unwrap_err()
            .contains("is not a string literal of its own"));
        assert_eq!(super::js_quoted("a'b\u{2029}", '\''), "'a\\'b\\u2029'");
    }

    #[test]
    fn a_failed_check_step_sets_the_documents_back_and_names_what_holds_the_value() {
        let whats: Vec<String> = [
            "1 c.tb=4mm set",
            "1 c.tb=4mm part P",
            "1 c.tb=4mm assembly",
            "1 c.tb=4mm reset",
            "1 c.tb=4mm part P back",
            "1 c.tb=4mm assembly back",
            "2 c.ty=5mm set",
            "2 c.ty=5mm assembly",
            "2 c.ty=5mm reset",
            "2 c.ty=5mm assembly back",
        ]
        .iter()
        .map(|s| s.to_string())
        .collect();
        let ok = || Ok(json!({ "ok": true, "result": { "ok": true } }));
        // The assembly check fails after `set` saved the parameters document and `part P` saved
        // P at the check value: reset and the back steps run before the error returns.
        let mut ran: Vec<usize> = Vec::new();
        let e = super::check_steps(&whats, 1, "rig parameters", |k| {
            ran.push(k);
            if k == 2 {
                Err(PushError(
                    "parameter check 1 c.tb=4mm assembly failed in Fusion: x".into(),
                ))
            } else {
                ok()
            }
        })
        .err()
        .unwrap()
        .0;
        assert_eq!(ran, [0, 1, 2, 3, 4, 5], "the second parameter never starts");
        assert!(
            e.starts_with("parameter check 1 c.tb=4mm assembly failed"),
            "{e}"
        );
        assert!(e.contains("set back to the exported values"), "{e}");
        // The set-back fails too — the reset: the back steps would only read the check value
        // again; the error names what may still hold it and where to resume.
        let mut ran: Vec<usize> = Vec::new();
        let e = super::check_steps(&whats, 1, "rig parameters", |k| {
            ran.push(k);
            if [2, 3].contains(&k) {
                Err(PushError("io: transport error".into()))
            } else {
                ok()
            }
        })
        .err()
        .unwrap()
        .0;
        assert_eq!(ran, [0, 1, 2, 3]);
        assert!(
            e.contains("may still hold c.tb=4mm") && e.contains("`rig parameters`, `P`"),
            "{e}"
        );
        assert!(e.contains("--checks-only --start-at 4"), "{e}");
        // … P's back step: the parameters document is back, P is not, and the assembly is not
        // saved over it.
        let mut ran: Vec<usize> = Vec::new();
        let e = super::check_steps(&whats, 1, "rig parameters", |k| {
            ran.push(k);
            if [2, 4].contains(&k) {
                Err(PushError("io: transport error".into()))
            } else {
                ok()
            }
        })
        .err()
        .unwrap()
        .0;
        assert_eq!(ran, [0, 1, 2, 3, 4]);
        assert!(
            e.contains("may still hold c.tb=4mm") && e.contains("): `P` —"),
            "{e}"
        );
        // A failure before any `set` (or after a whole parameter is back): nothing to set back.
        let mut ran: Vec<usize> = Vec::new();
        let e = super::check_steps(&whats, 1, "rig parameters", |k| {
            ran.push(k);
            if k == 0 {
                Err(PushError("x".into()))
            } else {
                ok()
            }
        })
        .err()
        .unwrap()
        .0;
        assert_eq!((ran, e.as_str()), (vec![0], "x"));
        // Resumed (`--start-at 8`) inside the second parameter, after its `set`: a failure
        // there sets the second one back.
        let mut ran: Vec<usize> = Vec::new();
        let e = super::check_steps(&whats, 8, "rig parameters", |k| {
            ran.push(k);
            if k == 7 {
                Err(PushError("y".into()))
            } else {
                ok()
            }
        })
        .err()
        .unwrap()
        .0;
        assert_eq!(ran, [7, 8, 9]);
        assert!(e.starts_with("y — the documents were set back"), "{e}");
    }

    fn wanted_part() -> crate::fusion_sync::Wanted {
        crate::fusion_sync::Wanted {
            kind: "part".into(),
            key: "name:a".into(),
            name: "A".into(),
            legacy: None,
            identity: "m.A.fusion (component #0 A) 1".into(),
            fp: "f".into(),
            structure: "s2:s".into(),
            build: None,
            counts: None,
            folder: None,
            folder_error: None,
        }
    }

    /// A connection that never reaches Fusion (the step closures below do not use it).
    fn offline() -> Conn {
        Conn {
            mcp: Mcp::placeholder(),
            session: "s".into(),
            started: false,
            lib: Vec::new(),
            lib_open: false,
            params_open: None,
            own: super::Own::default(),
            hub: None,
            uploads: Vec::new(),
            run: "run-1".into(),
            dirty: Vec::new(),
            temp: None,
            files: Rc::default(),
        }
    }

    #[test]
    fn a_check_step_runs_a_transport_failure_again() {
        let mut c = offline();
        let mut n = 0;
        let r = super::check_step(&mut c, "1 c.tb=4mm set", |_| {
            n += 1;
            match n {
                1 => Err(PushError("io: transport error: Peer disconnected".into())),
                2 => {
                    Ok(json!({ "ok": false, "error": "An API Object refers to a deleted Object" }))
                }
                3 => Ok(
                    json!({ "ok": true, "result": { "ok": false, "error": "datum: reference not updated: P" } }),
                ),
                _ => Ok(json!({ "ok": true, "result": { "ok": true, "set": "c.tb = 4mm" } })),
            }
        });
        assert!(r.is_ok(), "{:?}", r.err().map(|e| e.0));
        assert_eq!(n, 4);
        // A datum check failure is never repeated.
        let mut n = 0;
        let r = super::check_step(&mut c, "1 c.tb=4mm part P", |_| {
            n += 1;
            Ok(json!({ "ok": false, "error": "datum check: part P does not match" }))
        });
        assert!(r.is_err());
        assert_eq!(n, 1);
    }

    fn push_args(dry: bool, checks_only: bool) -> PushArgs<'static> {
        PushArgs {
            script: std::path::Path::new("m.fusion.ts"),
            session: None,
            project: Some("P"),
            name: None,
            keep_session: false,
            start_at: 1,
            folder: checks_only.then_some("urn:f"),
            only: &[],
            keep_going: false,
            checks_only,
            into: None,
            force: false,
            dry_run: dry,
            tree: None,
            hub: None,
            printed_threads: false,
            local: false,
        }
    }

    #[test]
    fn a_dry_run_is_refused_where_it_would_write() {
        let args = push_args;
        let docs: Documents = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        // A single-document export would be built and saved into --project.
        let e = super::check_args(&args(true, false), None).err().unwrap().0;
        assert!(e.starts_with("--dry-run prints the plan"), "{e}");
        assert!(super::check_args(&args(false, false), None).is_ok());
        // --checks-only saves versions.
        let e = super::check_args(&args(true, true), Some(&docs))
            .err()
            .unwrap()
            .0;
        assert!(e.starts_with("--dry-run goes without --checks-only"), "{e}");
        assert!(super::check_args(&args(true, false), Some(&docs)).is_ok());
        assert!(super::check_args(&args(false, true), Some(&docs)).is_ok());
    }

    #[test]
    fn the_final_step_never_re_signs_a_document_edited_in_fusion() {
        use crate::fusion_sync::{plan_scoped, Found, Wanted};
        let w = |kind: &str, key: &str, name: &str| Wanted {
            kind: kind.into(),
            key: key.into(),
            name: name.into(),
            legacy: None,
            identity: if kind == "part" {
                format!("m.{name}.fusion (component #0 {name}) 1")
            } else {
                "m.fusion (assembly) 1".into()
            },
            fp: "f".into(),
            structure: "s".into(),
            build: None,
            counts: Some([1, 1, 1]),
            folder: None,
            folder_error: None,
        };
        let wanted = vec![
            w("part", "name:a", "A"),
            w("part", "name:b", "B"),
            w("assembly", "assembly", "m"),
        ];
        let found: Vec<Found> = wanted
            .iter()
            .enumerate()
            .map(|(i, w)| Found {
                id: format!("id{i}"),
                name: w.name.clone(),
                key: Some(w.key.clone()),
                fp: Some(w.fp.clone()),
                structure: Some(w.structure.clone()),
                sig: Some("2:s".into()),
                sig_now: Some("2:s".into()),
                export: Some(w.identity.clone()),
                ..Found::default()
            })
            .collect();
        // A is out of date, B has a visible sketch: both tidied, then the assembly.
        let mut f = found.clone();
        f[0].stale = true;
        f[1].visible_sketches = 2;
        let p = plan_scoped(&wanted, &f, false, None);
        let fin = super::final_plan(&wanted, &f, &p, false);
        assert_eq!(fin.docs, [(0, 0, Tidy::Update), (1, 1, Tidy::Hide)]);
        assert_eq!(fin.assembly, Some((2, 2)));
        assert!(fin.edited.is_empty());
        // A was edited in Fusion (its signature differs): never updated, stamped or re-signed
        // — reported; the assembly waits for it. With --force it is brought up to date.
        f[0].sig_now = Some("2:edited".into());
        let p = plan_scoped(&wanted, &f, false, None);
        let fin = super::final_plan(&wanted, &f, &p, false);
        assert_eq!(fin.docs, [(1, 1, Tidy::Hide)]);
        assert_eq!(fin.edited, ["A"]);
        assert_eq!(fin.assembly, None);
        assert!(fin.waits);
        let p = plan_scoped(&wanted, &f, true, None);
        let fin = super::final_plan(&wanted, &f, &p, true);
        assert_eq!(fin.docs, [(0, 0, Tidy::Update), (1, 1, Tidy::Hide)]);
        assert!(fin.edited.is_empty() && fin.assembly == Some((2, 2)));
        // An edited document the step would not touch is left alone, nothing reported.
        let mut f = found.clone();
        f[0].sig_now = Some("2:edited".into());
        let p = plan_scoped(&wanted, &f, false, None);
        assert_eq!(
            super::final_plan(&wanted, &f, &p, false),
            FinalPlan::default()
        );
        // The assembly edited in Fusion and out of date: left as it is, reported.
        let mut f = found;
        f[2].outdated = true;
        f[2].sig_now = Some("2:edited".into());
        let p = plan_scoped(&wanted, &f, false, None);
        let fin = super::final_plan(&wanted, &f, &p, false);
        assert_eq!((fin.assembly, fin.edited), (None, vec!["m".to_string()]));
    }

    #[test]
    fn a_refused_login_takes_at_most_three_fresh_tokens() {
        use super::{relogin, Relogin};
        let m = "the Fusion MCP server refused the login (HTTP 401)";
        assert!(matches!(relogin(m, None, "t0", 0, 0), Relogin::Fail(e) if e.contains(LOGIN_MARK)));
        assert_eq!(
            relogin(m, Some("t1"), "t0", 0, 0),
            Relogin::Take("t1".into())
        );
        assert_eq!(
            relogin(m, Some("t3"), "t2", 2, 0),
            Relogin::Take("t3".into())
        );
        // a command that keeps printing new tokens the server refuses: no endless loop
        assert!(matches!(
            relogin(m, Some("t4"), "t3", 3, 0),
            Relogin::Fail(e) if e.contains(LOGIN_MARK) && e.contains("refused 3 fresh tokens")
        ));
        // the old token again: wait, at most 15 minutes
        assert_eq!(relogin(m, Some("t0"), "t0", 0, 44), Relogin::Wait);
        assert!(
            matches!(relogin(m, Some(""), "t0", 0, 45), Relogin::Fail(e) if e.contains("15 minutes"))
        );
    }

    #[test]
    fn a_queued_start_is_waited_for_at_most_fifteen_minutes() {
        let mut calls = 0;
        let r = super::start_with(|| {
            calls += 1;
            Ok(json!({ "queuedStart": { "status": "queued" } }))
        });
        let e = r.err().unwrap().0;
        assert!(e.contains("still queued after 15 minutes"), "{e}");
        assert_eq!(calls, super::MAX_QUEUED_WAITS + 1);
        let mut calls = 0;
        let r = super::start_with(|| {
            calls += 1;
            Ok(if calls < 3 {
                json!({ "queuedStart": { "status": "queued" } })
            } else {
                json!({ "engine_session_id": "e1" })
            })
        });
        assert_eq!(r.ok().as_deref(), Some("e1"));
    }

    #[test]
    fn a_ledger_reads_space_separated_ids_and_a_mangled_json_list() {
        assert_eq!(super::ledger_ids("urn:a urn:b"), ["urn:a", "urn:b"]);
        assert_eq!(
            super::ledger_ids("[\"urn:a\\,\"urn:b\\]"),
            ["urn:a", "urn:b"]
        );
        assert!(super::ledger_ids("").is_empty());
    }

    #[test]
    fn hub_finds_the_project_and_never_creates_it_there() {
        for create in [true, false] {
            let code = super::project_code("MSUP", Some("Backverbot"), create);
            assert!(code.contains("app.data.dataHubs"), "{code}");
            assert!(code.contains(super::NOHUB_MARK) && code.contains(super::NOPROJECT_MARK));
            assert!(!code.contains("ps.add("), "{code}");
            assert!(code.contains("app.data.activeHub = hub"), "{code}");
        }
        let code = super::project_code("MSUP", None, true);
        assert!(
            code.contains("activeHub") && code.contains("ps.add("),
            "{code}"
        );
    }

    #[test]
    fn a_dry_run_or_a_lookup_never_creates_the_project() {
        // `--dry-run`, `--into`: the project is looked up, never made (a missing one: none).
        let code = super::project_code("MSUP", None, false);
        assert!(code.contains("activeHub"), "{code}");
        assert!(!code.contains("ps.add("), "{code}");
        assert!(code.contains("ok: true"), "{code}");
    }

    #[test]
    fn a_tree_push_needs_the_export_s_folder_rules() {
        let dir = tempfile::tempdir().unwrap();
        let main = dir.path().join("m.fusion.ts");
        let part = dir.path().join("m.a.fusion.ts");
        std::fs::write(
            &part,
            "// datum export m.a.fusion 0123\n// DATUM-DOC {\"kind\":\"part\",\"key\":\"member:a\",\
             \"name\":\"a\",\"identity\":\"i\",\"fp\":\"1\",\"structure\":\"2\",\"folder_error\":\
             \"`a`: an unnamed part\"}\n",
        )
        .unwrap();
        let head = "// datum export m.fusion 0123\n// DATUM-DOC {\"kind\":\"assembly\",\"key\":\
                    \"assembly\",\"name\":\"\",\"identity\":\"i\",\"fp\":\"1\",\"structure\":\"2\",\
                    \"folder\":\"Subsysteme\"}\n";
        let index = "// DOCUMENTS: …\n//   PART a: m.a.fusion.ts\nfunction run() {}\n";
        std::fs::write(&main, format!("{head}{index}")).unwrap();
        let e = super::tree_precheck(&Files::default(), &main)
            .err()
            .unwrap()
            .0;
        assert!(e.starts_with(super::NOTREE_MARK), "{e}");
        std::fs::write(
            &main,
            format!(
                "{head}// DATUM-TREE {{\"scope\":\"s\",\"subsystem\":\"V\",\"retired\":null,\
                 \"collapse\":true,\"discarded\":[]}}\n{index}"
            ),
        )
        .unwrap();
        let e = super::tree_precheck(&Files::default(), &main)
            .err()
            .unwrap()
            .0;
        assert!(
            e.starts_with(super::NOFOLDER_MARK) && e.contains("`a`: an unnamed part"),
            "{e}"
        );
    }

    // Value: protects=a push runs one export, not the first files of one and the last of the next: where
    // the next one is written, or the folder emptied, while the push still reads, it ends before it asks
    // Fusion for anything; fails_when=a mix of two exports is built and stamped, and the next push finds
    // nothing to do; why_new=the folder changes only after the reading in the other tests; seam=
    // Files::read_export; no_claim=an export that has not gone on yet when all is read
    #[test]
    fn an_export_that_is_written_while_it_is_read_is_not_pushed() {
        let dir = tempfile::tempdir().unwrap();
        let at = |name: &str| dir.path().join(name);
        let main = "m.fusion.ts";
        let index =
            "// DOCUMENTS: …\n//   PART a: m.a.fusion.ts\n//   EDIT a: m.a.fusion.edit.ts\n";
        let export = |version: u8| {
            let mark = format!("// datum export m.fusion {version}\n");
            for (name, text) in [
                (main, index),
                ("m.a.fusion.ts", ""),
                ("m.a.fusion.edit.ts", ""),
            ] {
                std::fs::write(at(name), format!("{mark}{text}function run() {{}}\n")).unwrap();
            }
        };
        // Why nothing is pushed if this happens as soon as `first` is read. (There is no part `b`, which
        // ends a push that has read everything before it asks for Fusion.)
        let only = ["b".to_string()];
        let push = |first: &str, then: &dyn Fn()| {
            export(1);
            let files = Rc::new(Files::default());
            assert!(files.text(&at(first)).is_ok());
            then();
            let args = PushArgs {
                script: &at(main),
                only: &only,
                ..push_args(false, false)
            };
            super::push(&args, &files).expect_err("no part `b`").0
        };
        for file in [main, "m.a.fusion.ts", "m.a.fusion.edit.ts"] {
            assert!(push(file, &|| ()).contains("--only `b` is no part"));
            let gone = || std::fs::remove_file(at(file)).unwrap();
            for then in [&(|| export(2)) as &dyn Fn(), &gone] {
                let why = push(file, then);
                let told = "the export was written anew while it was read; push again";
                assert!(why.starts_with(told) && why.contains(file), "{why}");
            }
        }
    }

    #[test]
    fn a_file_that_is_no_export_is_refused() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("x.fusion.ts");
        std::fs::write(&p, "function run() {}\n").unwrap();
        assert!(run_order(&Files::default(), &p).is_err());
    }
}
