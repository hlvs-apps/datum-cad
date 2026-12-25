//! `datum fusion-push --local`: the same push through the MCP server of a Fusion that runs on
//! the user's own machine (Preferences → General → API → Fusion MCP Server), instead of a
//! cloud engine (docs/targets/FUSION.md §13.7).
//!
//! It runs the same TypeScript as the cloud's `MCP.ExecuteTypeScript`, with three
//! differences, all handled here: a script imports `adsk` itself, the reply is
//! `{ success, message, result | error }`, and documents are saved by a script (the server's
//! own `save` takes no description and there is no `saveAs`). There is no engine to start or
//! stop, no login — the Autodesk token is never sent to it — and a call has no 300 s limit.

use std::time::{Duration, Instant};

use serde_json::{json, Value};

use super::{js_str, Mcp, PushError, Save};

/// Fusion's default address; `DATUM_FUSION_LOCAL_URL` replaces it.
pub(super) const DEFAULT_URL: &str = "http://127.0.0.1:27182/mcp";
/// What a push prints as its session.
pub(super) const SESSION: &str = "desktop";
/// The tool that runs a script.
const EXECUTE: &str = "fusion_mcp_execute";
/// On the script's first line, so its line numbers stay those of the file.
const IMPORT: &str = "import { adsk } from '@adsk/fusion'; ";

/// `Err` unless the server at the address is Fusion's (it offers [`EXECUTE`]).
pub(super) fn check_server(mcp: &mut Mcp) -> Result<(), PushError> {
    let r = mcp.request("tools/list", json!({}))?;
    let offered = r
        .get("tools")
        .and_then(Value::as_array)
        .is_some_and(|t| t.iter().any(|x| x["name"] == EXECUTE));
    if offered {
        return Ok(());
    }
    Err(PushError(format!(
        "the server at {} is not a desktop Fusion (it has no `{EXECUTE}` tool)",
        mcp.url
    )))
}

/// Run `code`; its reply in the shape of the cloud's (`{ ok, result, error, logs }`).
pub(super) fn execute(mcp: &mut Mcp, code: &str) -> Result<Value, PushError> {
    let r = mcp.tool(
        EXECUTE,
        json!({
            "featureType": "script",
            "object": { "language": "typescript", "script": format!("{IMPORT}{code}") },
        }),
    )?;
    Ok(reply(&r))
}

/// The desktop's reply `r` in the shape of the cloud's. A reply that does not say `success:
/// true` is a failure, whatever else it holds.
fn reply(r: &Value) -> Value {
    if r.get("success").and_then(Value::as_bool) == Some(true) {
        json!({ "ok": true, "result": r.get("result").cloned().unwrap_or(Value::Null) })
    } else {
        let error = r.get("error").cloned().unwrap_or_else(|| r.clone());
        json!({ "ok": false, "error": error, "logs": r.get("message").cloned() })
    }
}

/// A save Fusion took whose upload it still runs in the background ([`settle`] waits for it).
#[derive(Debug, Clone, PartialEq)]
pub(super) enum Upload {
    /// A new document `name` in folder `folder` (an id), none of `known` (the ids of the
    /// documents of that name it held before).
    New {
        name: String,
        folder: String,
        known: Vec<String>,
    },
    /// Document `id` past version `before`.
    Version { id: String, before: u64 },
}

/// How long [`settle`] waits for the uploads.
const SETTLE_SECS: u64 = 600;

/// A document [`settle`] found in the cloud: its id, name, version and the scan's revision of
/// it (`""`: not the current one).
#[derive(Debug, Clone, Default, PartialEq)]
pub(super) struct Saved {
    pub id: String,
    pub name: String,
    pub version: u64,
    pub revision: String,
    /// It is the very version the save made (no other one came in between).
    pub exact: bool,
}

/// The upload `save` makes and the JavaScript that saves document `doc` of `app` and closes
/// it. Fusion takes the save at once and uploads in the background, also of a closed document.
pub(super) fn save_and_close(save: &Save<'_>) -> (Upload, String) {
    let (up, call) = match *save {
        Save::New { name, folder } => (
            Upload::New {
                name: name.into(),
                folder: folder.into(),
                known: Vec::new(),
            },
            save_as_js("doc", name, folder),
        ),
        Save::Version { id, before, what } => (
            Upload::Version {
                id: id.into(),
                before,
            },
            format!("doc.save({})", js_str(what)),
        ),
    };
    // (a document that does not close is saved all the same: never a reason to do it again)
    let js = format!(
        "if (!{call}) throw new Error('{NOT_SAVED}'); try {{ doc.close(false); }} catch (e) {{ \
         /* left open */ }} "
    );
    (up, js)
}

/// Scripts run one after the other in one call, each in a scope of its own (their names are
/// the same); `adsk.result` = `{ ok, all: [their results] }`. One that throws ends the call.
pub(super) fn each_of(scripts: impl Iterator<Item = String>) -> String {
    let mut js = "const datumAll: string[] = [];\n".to_string();
    for s in scripts {
        js.push_str(&format!(
            "{{\n{s}\n}}\ndatumAll.push(String((adsk as any).result));\n"
        ));
    }
    js + "adsk.result = '{\"ok\":true,\"all\":[' + datumAll.join(',') + ']}';"
}

/// `script` (a [`super::stamp_js`]) to run at the end of a build script: the reply holds the
/// build's result and the script's ([`split_build`]).
pub(super) fn after_build(script: &str) -> String {
    format!(
        "\nconst datumBuilt = String((adsk as any).result);\nif (JSON.parse(datumBuilt).ok === \
         false) throw new Error(datumBuilt);\n{{\n{script}\n}}\nadsk.result = \
         '{{\"ok\":true,\"built\":' + datumBuilt + ',\"saved\":' + String((adsk as any).result) + \
         '}}';\n"
    )
}

/// Reply `r` of a build that ended with [`after_build`] as the build's own reply; what the
/// script read of the saved document.
pub(super) fn split_build(r: &mut Value) -> Value {
    let row = r.pointer("/result/saved/row").cloned().unwrap_or_default();
    if let Some(built) = r.pointer("/result/built").cloned() {
        r["result"] = built;
    }
    row
}

const NOT_SAVED: &str = "Fusion did not save the document";

fn save_as_js(doc: &str, name: &str, folder: &str) -> String {
    format!(
        "{doc}.saveAs({}, app.data.findFolderById({})!, '', '')",
        js_str(name),
        js_str(folder)
    )
}

/// The ids of the designs `name` in folder `folder` (an id), one Fusion still uploads (its
/// id is a local path then) among them.
pub(super) fn named(mcp: &mut Mcp, name: &str, folder: &str) -> Result<Vec<String>, PushError> {
    let js = format!(
        "function run() {{ const app = adsk.core.Application.get(); const files = \
         app.data.findFolderById({folder})!.dataFiles; const ids: string[] = []; for (let i = 0; i \
         < files.count; i++) {{ const f = files.item(i); if (f.name === {name} && (f.fileExtension === 'f3d' || \
         f.id.indexOf('urn:') !== 0)) ids.push(f.id); }} \
         adsk.result = JSON.stringify({{ ok: true, ids }}); }} run();",
        folder = js_str(folder),
        name = js_str(name),
    );
    let r = super::small(mcp, SESSION, "could not read the target folder", &js)?;
    let ids = r["ids"]
        .as_array()
        .ok_or_else(|| PushError(format!("reading the target folder answered {r}")))?;
    let ids = ids.iter().filter_map(Value::as_str);
    Ok(ids.map(str::to_string).collect())
}

/// Save the active document — `ours` ([`super::activate_new_js`]) makes it that — as `name`
/// into `folder` (an id): its upload.
pub(super) fn save_as(
    mcp: &mut Mcp,
    name: &str,
    folder: &str,
    ours: &str,
) -> Result<Upload, PushError> {
    let known = named(mcp, name, folder)?;
    let code = format!(
        "{ours}function run() {{ const app = adsk.core.Application.get(); if (!{call}) throw \
         new Error('{NOT_SAVED}'); adsk.result = JSON.stringify({{ ok: true }}); }} run();",
        call = save_as_js("app.activeDocument", name, folder)
    );
    super::small(mcp, SESSION, "could not save the document", &code)?;
    Ok(Upload::New {
        name: name.into(),
        folder: folder.into(),
        known,
    })
}

/// Wait until every upload of `ups` is in the cloud (complete, and found there by its folder
/// or its id): the documents, in `ups`' order. One that is not after [`SETTLE_SECS`] is an
/// error naming it. Fusion is asked in short scripts and uploads between them: a script that
/// waited itself would have to let Fusion handle its events, and the next script — of the same
/// push started again after an interrupt — then runs INSIDE it (a crash, 2026-12-22).
pub(super) fn settle(mcp: &mut Mcp, ups: &[Upload]) -> Result<Vec<Saved>, PushError> {
    let t0 = Instant::now();
    let mut rows = vec![Value::Null; ups.len()];
    loop {
        let open: Vec<usize> = (0..ups.len()).filter(|&i| rows[i].is_null()).collect();
        if open.is_empty() || t0.elapsed() > Duration::from_secs(SETTLE_SECS) {
            return settled(&json!({ "rows": rows }), ups);
        }
        let asked: Vec<&Upload> = open.iter().map(|&i| &ups[i]).collect();
        let js = settle_js(&asked);
        let r = super::small(mcp, SESSION, "could not read the uploads", &js)?;
        for (k, i) in open.into_iter().enumerate() {
            rows[i] = r["rows"][k].clone();
        }
        if rows.iter().any(Value::is_null) {
            std::thread::sleep(Duration::from_millis(300));
        }
    }
}

/// The documents of [`settle_js`]'s reply `r`.
fn settled(r: &Value, ups: &[Upload]) -> Result<Vec<Saved>, PushError> {
    let rows = r.get("rows").and_then(Value::as_array);
    let mut out = Vec::new();
    let mut missing = Vec::new();
    for (i, u) in ups.iter().enumerate() {
        let row = rows.and_then(|a| a.get(i)).filter(|x| x.is_object());
        let s = |k: &str| row.and_then(|x| x[k].as_str()).unwrap_or("").to_string();
        let version = row.and_then(|x| x["version"].as_u64()).unwrap_or(0);
        let (label, expected) = match u {
            Upload::New { name, .. } => (name, 1),
            Upload::Version { id, before } => (id, before + 1),
        };
        if s("id").is_empty() {
            missing.push(format!("`{label}`"));
            continue;
        }
        out.push(Saved {
            id: s("id"),
            name: s("name"),
            version,
            revision: s("revision"),
            exact: version == expected,
        });
    }
    if missing.is_empty() {
        return Ok(out);
    }
    Err(PushError(format!(
        "Fusion did not finish uploading {} document(s) in {SETTLE_SECS} s: {} — look at \
         Fusion's job status, then run the same command again",
        missing.len(),
        missing.join(", ")
    )))
}

/// The script of [`settle`]: `adsk.result` = `{ ok, rows }`, a row `null` when not there yet.
fn settle_js(ups: &[&Upload]) -> String {
    let list: Vec<String> = ups
        .iter()
        .map(|u| match u {
            Upload::New {
                name,
                folder,
                known,
            } => {
                let known: Vec<String> = known.iter().map(|i| js_str(i)).collect();
                let (name, folder) = (js_str(name), js_str(folder));
                format!("[{name}, {folder}, 0, [{}]]", known.join(", "))
            }
            Upload::Version { id, before } => format!("['', {}, {before}, []]", js_str(id)),
        })
        .collect();
    format!(
        "function run() {{ const app = adsk.core.Application.get(); const UPS: \
         [string, string, number, string[]][] = [{list}]; const \
         look = (u: [string, string, number, string[]]): any => {{ try {{ const there = (f: any) => f && \
         f.isComplete && f.id.indexOf('urn:') === 0 && f.latestVersionNumber > u[2]; if (!u[0]) \
         {{ const f = app.data.findFileById(u[1]); return there(f) ? f : null; }} const files = \
         app.data.findFolderById(u[1])!.dataFiles; for (let i = 0; i < files.count; i++) {{ const \
         f = files.item(i); if (f.name === u[0] && u[3].indexOf(f.id) < 0 && \
         f.fileExtension === 'f3d' && there(f)) return f; }} }} catch (e) {{ /* not \
         there yet */ }} return null; }}; const rows = UPS.map((u) => {{ const f = look(u); \
         return f ? {{ id: f.id, name: f.name, version: f.latestVersionNumber, revision: \
         f.versionNumber === f.latestVersionNumber && f.versionId ? app.version + '|' + \
         f.versionId : '' }} : null; }}); adsk.result = JSON.stringify({{ ok: true, rows }}); }} \
         run();",
        list = list.join(", ")
    )
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::fusion_push::script_failure;

    #[test]
    fn a_desktop_reply_reads_like_a_cloud_reply() {
        let ok =
            reply(&json!({ "success": true, "message": "{}", "result": { "ok": true, "n": 3 } }));
        assert!(script_failure(&ok).is_none());
        assert_eq!(ok["result"]["n"], 3);

        // a script that threw keeps its message: a datum check stays E0926
        let bad = reply(&json!({ "success": false, "error": "Error: datum check: x" }));
        assert!(script_failure(&bad).is_some_and(|m| m.contains("datum check: x")));

        // a script that ran but reports a failure itself
        let own = reply(&json!({ "success": true, "result": { "ok": false, "why": "y" } }));
        assert!(script_failure(&own).is_some_and(|m| m.contains("why")));

        // no `success`: never taken for a success
        for r in [
            json!("text"),
            json!({ "result": { "ok": true } }),
            Value::Null,
        ] {
            assert!(script_failure(&reply(&r)).is_some(), "{r}");
        }
    }

    fn new(name: &str) -> Upload {
        Upload::New {
            name: name.into(),
            folder: "urn:f".into(),
            known: Vec::new(),
        }
    }

    #[test]
    fn an_upload_that_did_not_arrive_is_an_error_naming_it() {
        let ups = [
            new("A"),
            Upload::Version {
                id: "urn:b".into(),
                before: 4,
            },
        ];
        let row =
            |id: &str, v: u64| json!({ "id": id, "name": "n", "version": v, "revision": "r" });
        let all = json!({ "ok": true, "rows": [row("urn:a", 1), row("urn:b", 5)] });
        let done = settled(&all, &ups).map_err(|e| e.0).unwrap();
        assert_eq!(done[1].id, "urn:b");
        assert!(done.iter().all(|d| d.exact));

        // someone else saved a version too: there, but not the one datum knows
        let more = json!({ "ok": true, "rows": [row("urn:a", 1), row("urn:b", 6)] });
        let done = settled(&more, &ups).map_err(|e| e.0).unwrap();
        assert!(done[0].exact && !done[1].exact);

        for r in [
            json!({ "ok": true, "rows": [row("urn:a", 1), null] }),
            json!({ "ok": true, "rows": [row("urn:a", 1)] }),
        ] {
            let e = settled(&r, &ups).err().unwrap().0;
            assert!(e.contains("1 document(s)") && e.contains("`urn:b`"), "{e}");
        }
        assert!(settled(&json!({ "ok": true }), &ups).is_err());
    }

    // Value: protects=a part is saved in its build's call only AFTER the build's own checks,
    // and its reply still reads as the build's; seam=script text + reply; no_claim=Fusion.
    #[test]
    fn a_build_that_saves_reports_what_it_built() {
        let js = after_build("function run() {} run();");
        let at = |s: &str| js.find(s).unwrap();
        assert!(
            at("throw new Error(datumBuilt)") < at("function run()"),
            "{js}"
        );
        let mut r = json!({ "ok": true, "result": { "ok": true,
            "built": { "ok": true, "checks": [1] }, "saved": { "ok": true, "row": { "key": "k" } } } });
        assert_eq!(split_build(&mut r)["key"], "k");
        assert_eq!(r["result"]["checks"][0], 1);
        // one without a save is left as it is
        let mut plain = json!({ "ok": true, "result": { "ok": true, "checks": [2] } });
        assert!(split_build(&mut plain).is_null());
        assert_eq!(plain["result"]["checks"][0], 2);

        let all = each_of(["a();", "b();"].map(String::from).into_iter());
        assert!(all.find("a();").unwrap() < all.find("b();").unwrap());
        assert_eq!(all.matches("datumAll.push(").count(), 2);
    }

    #[test]
    fn a_save_is_checked_before_the_document_is_closed() {
        let (up, js) = save_and_close(&Save::New {
            name: "O'Brien",
            folder: "urn:f",
        });
        assert_eq!(up, new("O'Brien"));
        assert!(js.contains(r#"doc.saveAs("O'Brien", app.data.findFolderById("urn:f")"#));
        let at = |s: &str| js.find(s).unwrap();
        assert!(at("throw new Error") < at("doc.close(false)"), "{js}");
        let (up, js) = save_and_close(&Save::Version {
            id: "urn:b",
            before: 4,
            what: "datum: rebuilt",
        });
        assert!(matches!(up, Upload::Version { before: 4, .. }));
        assert!(js.contains(r#"doc.save("datum: rebuilt")"#), "{js}");
    }

    /// A Fusion that answers `scripts` scripts, each with `{ ok: true }` ([`answer`]).
    pub(in crate::fusion_push) fn serve(
        scripts: usize,
    ) -> (String, std::thread::JoinHandle<Vec<String>>) {
        fusion(vec![json!({ "ok": true }); scripts])
    }

    /// A Fusion whose scripts result in `results`, in turn.
    pub(in crate::fusion_push) fn fusion(
        results: Vec<Value>,
    ) -> (String, std::thread::JoinHandle<Vec<String>>) {
        let tools = result(2, json!({ "tools": [{ "name": EXECUTE }] }));
        scripted(
            vec![result(1, json!({})), json!({}), tools],
            "success",
            results,
        )
    }

    /// A cloud session whose scripts result in `results`, in turn.
    pub(in crate::fusion_push) fn cloud(
        results: Vec<Value>,
    ) -> (String, std::thread::JoinHandle<Vec<String>>) {
        scripted(vec![result(1, json!({})), json!({})], "ok", results)
    }

    /// A server that answers `replies`, then scripts: a reply whose `ok` field is true.
    fn scripted(
        mut replies: Vec<Value>,
        ok: &str,
        results: Vec<Value>,
    ) -> (String, std::thread::JoinHandle<Vec<String>>) {
        for r in results {
            let text = json!({ ok: true, "result": r }).to_string();
            let content = json!({ "content": [{ "type": "text", "text": text }] });
            replies.push(result(replies.len() as u64, content));
        }
        answer(replies)
    }

    /// A server that answers one request per connection with `replies` in turn; the requests.
    fn answer(replies: Vec<Value>) -> (String, std::thread::JoinHandle<Vec<String>>) {
        use std::io::{BufRead, BufReader, Read, Write};
        let l = std::net::TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}/mcp", l.local_addr().unwrap());
        let t = std::thread::spawn(move || {
            let mut seen = Vec::new();
            for reply in replies {
                let (mut s, _) = l.accept().unwrap();
                let mut r = BufReader::new(s.try_clone().unwrap());
                let (mut head, mut len) = (String::new(), 0);
                loop {
                    let mut line = String::new();
                    r.read_line(&mut line).unwrap();
                    if line.trim().is_empty() {
                        break;
                    }
                    let l = line.to_ascii_lowercase();
                    if let Some(n) = l.strip_prefix("content-length:") {
                        len = n.trim().parse().unwrap();
                    }
                    head.push_str(&l);
                }
                let mut body = vec![0; len];
                r.read_exact(&mut body).unwrap();
                seen.push(head + &String::from_utf8(body).unwrap());
                let b = reply.to_string();
                write!(
                    s,
                    "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: {}\r\n\r\n{b}",
                    b.len()
                )
                .unwrap();
            }
            seen
        });
        (url, t)
    }

    fn result(id: u64, r: Value) -> Value {
        json!({ "jsonrpc": "2.0", "id": id, "result": r })
    }

    #[test]
    fn a_local_push_talks_to_fusion_without_a_token() {
        let said = json!({ "success": true, "result": { "ok": true, "n": 7 } }).to_string();
        let (url, t) = answer(vec![
            result(1, json!({})),
            json!({}),
            result(2, json!({ "tools": [{ "name": "fusion_mcp_execute" }] })),
            result(3, json!({ "content": [{ "type": "text", "text": said }] })),
        ]);
        let mut mcp = Mcp::open(true, url, "secret-token".into())
            .map_err(|e| e.0)
            .unwrap();
        let r = execute(&mut mcp, "// line one\nadsk.result = '1';")
            .map_err(|e| e.0)
            .unwrap();
        assert_eq!(r["result"]["n"], 7);
        let seen = t.join().unwrap();
        for q in &seen {
            assert!(
                !q.contains("authorization") && !q.contains("secret-token"),
                "{q}"
            );
        }
        assert!(seen[3].contains("import { adsk } from '@adsk/fusion'; // line one\\n"));
    }

    // Value: protects=an upload is asked for again until it is there, only the missing ones, and
    // no script waits inside Fusion; seam=the MCP transport; no_claim=Fusion's uploads.
    #[test]
    fn uploads_are_asked_for_until_they_are_there() {
        let row = |id: &str| json!({ "id": id, "name": "n", "version": 1, "revision": "r" });
        let (url, t) = fusion(vec![
            json!({ "ok": true, "rows": [row("urn:a"), null] }),
            json!({ "ok": true, "rows": [null] }),
            json!({ "ok": true, "rows": [row("urn:b")] }),
        ]);
        let mut mcp = Mcp::open(true, url, String::new())
            .map_err(|e| e.0)
            .unwrap();
        let done = settle(&mut mcp, &[new("A"), new("B")])
            .map_err(|e| e.0)
            .unwrap();
        let ids: Vec<&str> = done.iter().map(|d| d.id.as_str()).collect();
        assert_eq!(ids, ["urn:a", "urn:b"]);
        let seen = t.join().unwrap();
        assert!(seen[3].contains(r#"\"A\""#) && !seen[4].contains(r#"\"A\""#));
        assert!(seen.iter().all(|q| !q.contains("doEvents")));
    }

    // Value: protects=a part whose reply was lost is found in its folder also while it uploads
    // (not made twice), and a document saved beside one of the same name is not taken for that
    // one; seam=the MCP transport; no_claim=Fusion's uploads.
    #[test]
    fn a_document_of_the_same_name_is_told_from_the_new_one() {
        let (url, t) = fusion(vec![
            json!({ "ok": true, "ids": ["C:/local/A.f3d"] }),
            json!({ "ok": true, "ids": ["urn:old"] }),
            json!({ "ok": true }),
            json!({ "ok": true, "rows": [{ "id": "urn:new", "name": "A", "version": 1 }] }),
        ]);
        let mut mcp = Mcp::open(true, url, String::new())
            .map_err(|e| e.0)
            .unwrap();
        let there = named(&mut mcp, "A", "urn:f").map_err(|e| e.0).unwrap();
        assert_eq!(there, ["C:/local/A.f3d"]);
        let up = save_as(&mut mcp, "A", "urn:f", "GUARD; ")
            .map_err(|e| e.0)
            .unwrap();
        settle(&mut mcp, &[up]).map_err(|e| e.0).unwrap();
        let seen = t.join().unwrap();
        assert!(
            seen[5].find("GUARD; ") < seen[5].find("saveAs("),
            "{}",
            seen[5]
        );
        assert!(seen[6].contains(r#"0, [\"urn:old\"]]"#), "{}", seen[6]);
    }

    #[test]
    fn another_server_is_refused_before_a_script_is_sent() {
        let (url, t) = answer(vec![
            result(1, json!({})),
            json!({}),
            result(2, json!({ "tools": [{ "name": "something" }] })),
        ]);
        let e = Mcp::open(true, url, String::new()).err().unwrap().0;
        assert!(e.contains("not a desktop Fusion"), "{e}");
        assert_eq!(t.join().unwrap().len(), 3);
    }
}
