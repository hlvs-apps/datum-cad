//! `datum fusion-push` into a folder that is there already, against a stand-in for the Fusion MCP
//! server on this machine: which documents get a new version, and how. The stand-in keeps what the
//! scripts stamp on each document and knows of each part whether a face lies elsewhere than the
//! export has it. It runs no script, so what a script does in Fusion is not shown here.

use std::collections::BTreeMap;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex, MutexGuard};

use serde_json::{json, Value};

/// Two parts, one with a fillet, which an edit in place by datum v0.36.0.0 could leave behind.
const RIG: &str = "\
struct Bond { w: Length }
fn main() { process fdm; emit rig(); }
fn rig(w: Length = 40mm) -> Part {
    let plate = fillet(box(w, 20mm, 5mm), 1mm);
    let block = box(10mm, 10mm, 10mm);
    let on = provide(plate.top, Bond { w: 5mm }, move(box(1mm, 1mm, 1mm), 5mm, 5mm, 5mm));
    glue(on, provide(block.foot, Bond { w: 5mm }, box(1mm, 1mm, 1mm)));
    return assembly(plate, block);
}
";

#[derive(Clone, Debug, Default)]
struct Doc {
    name: String,
    version: u64,
    attributes: BTreeMap<String, String>,
    /// A face lies elsewhere than datum's build has it, and no number datum reads tells.
    wrong: bool,
    /// What the saved versions say of themselves.
    said: Vec<String>,
}

/// The document a script works on.
#[derive(Clone, Debug, Default)]
enum Active {
    #[default]
    None,
    Saved(String),
    New(Doc),
}

#[derive(Debug, Default)]
struct Fusion {
    docs: BTreeMap<String, Doc>,
    active: Active,
    /// The part whose build comes out wrong, so that its check fails.
    misbuilt: Option<&'static str>,
    /// What was done, one word and a document each.
    did: Vec<String>,
}

/// The string after the first `mark` in `code`: `Some(None)` for a `null`.
fn literal(code: &str, mark: &str) -> Option<Option<String>> {
    let rest = &code[code.find(mark)? + mark.len()..];
    if rest.starts_with("null") {
        return Some(None);
    }
    let rest = rest.strip_prefix('\'')?;
    Some(Some(rest[..rest.find('\'')?].to_string()))
}

impl Fusion {
    fn named(&mut self, name: &str) -> &mut Doc {
        let found = self.docs.values_mut().find(|d| d.name == name);
        found.unwrap_or_else(|| panic!("no `{name}`"))
    }

    fn doc(&mut self) -> &mut Doc {
        match &mut self.active {
            Active::Saved(id) => self.docs.get_mut(id).expect("the active document"),
            Active::New(doc) => doc,
            Active::None => panic!("no active document"),
        }
    }

    fn tool(&mut self, name: &str, args: &Value) -> Value {
        match (name, args["tool"].as_str()) {
            ("start_fusion", _) => json!({ "engine_session_id": "s" }),
            (_, Some("MCP.ExecuteTypeScript")) => {
                let code = args["arguments"]["code"].as_str().expect("a script");
                match self.script(code) {
                    Ok(result) => json!({ "ok": true, "result": result }),
                    Err(why) => json!({ "ok": false, "error": { "message": why } }),
                }
            }
            (_, Some("MCP.Documents")) => {
                self.save(&args["arguments"]);
                json!({ "ok": true })
            }
            _ => json!({ "ok": true }),
        }
    }

    fn save(&mut self, how: &Value) {
        if let Active::New(doc) = &self.active {
            let mut doc = doc.clone();
            doc.name = how["name"].as_str().expect("a name").to_string();
            let id = format!("urn:{}", doc.name.replace(' ', "-"));
            self.docs.insert(id.clone(), doc);
            self.active = Active::Saved(id);
        }
        let doc = self.doc();
        doc.version += 1;
        doc.said
            .extend(how["description"].as_str().map(str::to_string));
        let did = format!("save {}", doc.name);
        self.did.push(did);
    }

    /// What a script would answer, told by what is in it.
    fn script(&mut self, code: &str) -> Result<Value, String> {
        // (Some are minified.)
        let code = &code.replace(", ", ",").replace(['"', '`'], "'");
        let has = |text: &str| code.contains(text);
        let id = literal(code, "findFileById(").flatten();
        let id = id.filter(|id| self.docs.contains_key(id));
        if has("dataFiles.item(i)") && has("x.fileExtension") {
            let row = |(id, d): (&String, &Doc)| {
                json!([id, d.name, d.version, "f3d", "", format!("v{}", d.version)])
            };
            let files: Vec<Value> = self.docs.iter().map(row).collect();
            return Ok(json!({ "ok": true, "app": "1", "open": [], "files": files }));
        }
        if has("const IDS: string[][] =") {
            let rows = self.docs.iter().filter(|(id, _)| code.contains(*id));
            let rows: Vec<Value> = rows
                .map(|(id, d)| {
                    let mut row = json!({ "id": id, "name": d.name, "version": d.version,
                        "revision": format!("1|v{}", d.version), "vis": 0, "stale": false,
                        "outdated": false, "lost": false, "refs": [] });
                    for (k, v) in &d.attributes {
                        row[k] = json!(v);
                    }
                    row["sig_now"] = row["sig"].clone();
                    row
                })
                .collect();
            return Ok(json!({ "ok": true, "rows": rows }));
        }
        if has("datumEdit(DESIGN,S)") {
            let id = id.expect("the part that is edited");
            let name = self.docs[&id].name.clone();
            self.did.push(format!("compare {name}"));
            self.active = Active::Saved(id);
            if self.doc().wrong {
                return Err(
                    "datum: not editable: the finished part has a face elsewhere than the \
                            new build"
                        .into(),
                );
            }
            return Ok(json!({ "ok": true, "edit": { "changed": 0, "points": 0 } }));
        }
        if has("datumClear(d,0)") {
            self.active = Active::Saved(id.expect("the part that is cleared"));
            self.doc().wrong = false;
            let did = format!("rebuild {}", self.doc().name);
            self.did.push(did);
            return Ok(json!({ "ok": true, "kept": 0, "removed": 0 }));
        }
        if has("set('key',") {
            for key in ["key", "fp", "structure", "parts"] {
                match literal(code, &format!("set('{key}',")) {
                    Some(Some(v)) => self.doc().attributes.insert(key.into(), v),
                    Some(None) => self.doc().attributes.remove(key),
                    None => None,
                };
            }
            let sig = "2:sig".to_string();
            self.doc().attributes.insert("sig".into(), sig);
            return Ok(json!({ "ok": true }));
        }
        let id_asked = id.clone();
        if has("documents.open(file,true)") {
            if let Some(id) = id {
                self.active = Active::Saved(id);
            }
            if has("const READS") {
                let did = format!("update {}", self.doc().name);
                self.did.push(did);
            }
        }
        if has("documents.add(") {
            self.active = Active::New(Doc::default());
        }
        for key in ["export", "parameters"] {
            let stamp = literal(code, &format!("attributes.add('datum','{key}',"));
            if let Some(Some(stamp)) = stamp {
                self.doc().attributes.insert(key.into(), stamp);
            }
        }
        if let Some(name) = self.misbuilt.filter(|n| has(&format!("checkPart('{n}',"))) {
            self.doc().wrong = true;
            return Err(format!(
                "datum check: {name}: volume 3900 mm3, datum built 4000 mm3"
            ));
        }
        let (at, name) = match &self.active {
            Active::Saved(id) => (id.clone(), self.docs[id].name.clone()),
            _ => (String::new(), String::new()),
        };
        let v = id_asked.map_or(0, |id| self.docs[&id].version);
        Ok(json!({ "ok": true, "id": at, "name": name, "v": v, "marks": [], "stale": [] }))
    }
}

/// Answer the requests of one connection.
fn answer(fusion: &Mutex<Fusion>, stream: TcpStream) -> std::io::Result<()> {
    let mut from = BufReader::new(stream.try_clone()?);
    let mut to = stream;
    loop {
        let mut len = 0;
        loop {
            let mut line = String::new();
            if from.read_line(&mut line)? == 0 {
                return Ok(());
            }
            if line.trim().is_empty() {
                break;
            }
            if let Some(n) = line.to_ascii_lowercase().strip_prefix("content-length:") {
                len = n.trim().parse().expect("a length");
            }
        }
        let mut body = vec![0; len];
        from.read_exact(&mut body)?;
        let ask: Value = serde_json::from_slice(&body).expect("a JSON-RPC message");
        let result = match ask["method"].as_str() {
            Some("tools/call") => {
                let (name, args) = (&ask["params"]["name"], &ask["params"]["arguments"]);
                let mut fusion = fusion.lock().unwrap();
                json!({ "structuredContent": fusion.tool(name.as_str().unwrap(), args) })
            }
            _ => json!({}),
        };
        let reply = json!({ "jsonrpc": "2.0", "id": ask["id"], "result": result }).to_string();
        write!(
            to,
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{reply}",
            reply.len()
        )?;
    }
}

/// A folder in Fusion and an export to push into it.
struct Bench {
    dir: PathBuf,
    url: String,
    fusion: Arc<Mutex<Fusion>>,
}

impl Bench {
    fn new(name: &str) -> Self {
        let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
            .join(format!("fusion_push_{name}_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let server = TcpListener::bind("127.0.0.1:0").unwrap();
        let url = format!("http://{}/mcp", server.local_addr().unwrap());
        let fusion = Arc::new(Mutex::new(Fusion::default()));
        let shared = fusion.clone();
        std::thread::spawn(move || {
            for stream in server.incoming().flatten() {
                let fusion = shared.clone();
                std::thread::spawn(move || answer(&fusion, stream));
            }
        });
        Bench { dir, url, fusion }
    }

    fn datum(&self, args: &[&str]) -> String {
        let (good, said, wrong) = self.run(args);
        assert!(good, "{args:?}\n{said}\n{wrong}");
        said
    }

    /// Whether it ended well, and its two outputs.
    fn run(&self, args: &[&str]) -> (bool, String, String) {
        let out = Command::new(env!("CARGO_BIN_EXE_datum"))
            .args(args)
            .current_dir(&self.dir)
            .env("DATUM_FUSION_MCP_URL", &self.url)
            .env("DATUM_FUSION_TOKEN", "none")
            .env("DATUM_FUSION_SCAN_CACHE", "off")
            .env("DATUM_GATE_CACHE", "off")
            .env("NO_COLOR", "1")
            .output()
            .expect("run datum");
        let [said, wrong] = [out.stdout, out.stderr].map(|b| String::from_utf8(b).unwrap());
        (out.status.success(), said, wrong)
    }

    fn export(&self, source: &str) {
        let _ = std::fs::remove_dir_all(self.dir.join("out"));
        std::fs::write(self.dir.join("rig.datum"), source).unwrap();
        self.datum(&[
            "export",
            "rig.datum",
            "--target",
            "fusion",
            "--documents",
            "-o",
            "out",
        ]);
    }

    /// What a push of the export did.
    fn push(&self, more: &[&str]) -> (Vec<String>, String) {
        self.fusion().did.clear();
        let mut args = vec!["fusion-push", "out/rig.fusion.ts", "--folder", "urn:f"];
        args.extend(more);
        let said = self.datum(&args);
        (self.fusion().did.clone(), said)
    }

    fn fusion(&self) -> MutexGuard<'_, Fusion> {
        self.fusion.lock().unwrap()
    }
}

// Value: protects=a part that an older datum may have edited in place and left with a face at its old
// place is compared face by face once, rebuilt whole only where a face is elsewhere, and stamped, so
// that the push after it touches nothing; fails_when=it stays `unchanged` for ever (issue #62), is
// compared again by every push, or keeps the wrong face; why_new=nothing pushed twice against one
// folder; seam=the scripts sent to the server; no_claim=that Fusion's faces compare as the script
// expects (docs/targets/FUSION.md §14.3)
#[test]
fn a_part_an_older_datum_may_have_edited_is_compared_once() {
    let bench = Bench::new("compared");
    bench.export(RIG);
    bench.push(&[]);
    assert_eq!(bench.push(&[]).0, [""; 0]);

    for name in ["plate", "block"] {
        bench.fusion().named(name).attributes.remove("parts");
    }
    bench.fusion().named("plate").wrong = true;
    let (did, said) = bench.push(&["--dry-run"]);
    assert_eq!(did, [""; 0]);
    assert!(said.contains("rebuild   part       `block`"), "{said}");
    assert!(said.contains("compared with a new build once"), "{said}");

    let (did, said) = bench.push(&[]);
    assert_eq!(
        did,
        [
            "compare plate",
            "rebuild plate",
            "save plate",
            "compare block",
            "save block",
            "save rig"
        ],
        "{said}"
    );
    assert!(!bench.fusion().named("plate").wrong);
    assert_eq!(bench.fusion().named("plate").said, ["datum: rebuilt"]);
    let block = bench.fusion().named("block").clone();
    assert_eq!(block.said, ["datum: compared face by face"]);
    assert_eq!(block.attributes["parts"], block.attributes["fp"]);
    assert_eq!(bench.push(&[]).0, [""; 0]);

    // The older datum saved it again, with other values and then with these: `fp` is what it was,
    // but `parts` goes with every part it saves.
    bench.fusion().named("block").attributes.remove("parts");
    let (did, said) = bench.push(&[]);
    assert_eq!(did, ["compare block", "save block", "save rig"], "{said}");
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=a part whose values change is only updated when it was compared before, and stays
// stamped then; one that was not is held against a new build, by an export that does so; fails_when=
// an update stamps a part whose faces nobody looked at (its checks see volume, area and box only),
// or an export of datum v0.36.0.0, whose edit compares no face, counts as a comparison; why_new=the
// test above changes nothing in the design; seam=as above; no_claim=as above
#[test]
fn a_value_updates_a_compared_part_and_compares_another() {
    let bench = Bench::new("values");
    // (The block reads no parameter: what happens to it is not asked here.)
    let push = || {
        let (mut did, said) = bench.push(&[]);
        did.retain(|d| !d.ends_with(" block"));
        (did, said)
    };
    bench.export(RIG);
    push();

    bench.export(&RIG.replace("40mm", "45mm"));
    let (did, said) = push();
    let updated = [
        "save rig parameters",
        "update plate",
        "save plate",
        "save rig",
    ];
    assert_eq!(did, updated, "{said}");
    assert_eq!(push().0, [""; 0]);

    bench.fusion().named("plate").attributes.remove("parts");
    bench.export(&RIG.replace("40mm", "50mm"));
    let (did, said) = push();
    let compared = [
        "save rig parameters",
        "compare plate",
        "save plate",
        "save rig",
    ];
    assert_eq!(did, compared, "{said}");
    assert_eq!(push().0, [""; 0]);

    bench.fusion().named("plate").attributes.remove("parts");
    let edit = bench.dir.join("out/rig.plate.fusion.edit.ts");
    let older = std::fs::read_to_string(&edit)
        .unwrap()
        .replace("datumFaces(", "older(");
    std::fs::write(&edit, older).unwrap();
    let (did, said) = push();
    assert_eq!(did, ["rebuild plate", "save plate", "save rig"], "{said}");
}

// Value: protects=a part that is saved although its check failed (`--keep-going`) does not count as
// compared, so that the next push holds it against a new build and mends it; fails_when=it is stamped
// like one that was built well: every later push calls the wrong part `unchanged`; why_new=no build of the
// stand-in failed its check; seam=as above; no_claim=as above
#[test]
fn a_part_that_failed_its_check_does_not_count_as_compared() {
    let bench = Bench::new("failed");
    bench.export(RIG);
    let push = ["fusion-push", "out/rig.fusion.ts", "--folder", "urn:f"];
    let failing = |name| {
        bench.fusion().misbuilt = Some(name);
        let (good, said, wrong) = bench.run(&[&push[..], &["--keep-going"]].concat());
        assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
        bench.fusion().misbuilt = None;
        let part = bench.fusion().named(name).clone();
        assert!(part.wrong);
        assert_ne!(part.attributes["parts"], part.attributes["fp"]);
    };
    // New, and then rebuilt in its document.
    failing("plate");
    let mends = |rebuilt: &str| {
        let (did, said) = bench.push(&[]);
        assert_eq!(did[..2], ["compare plate", "rebuild plate"], "{said}");
        assert!(did.contains(&"save rig".to_string()), "{rebuilt}: {did:?}");
        assert!(!bench.fusion().named("plate").wrong);
        assert_eq!(bench.push(&[]).0, [""; 0]);
    };
    mends("new");
    bench.export(&RIG.replace("20mm, 5mm), 1mm", "20mm, 5mm), 2mm"));
    // (Its edit in place is refused.)
    bench.fusion().named("plate").wrong = true;
    failing("plate");
    mends("changed");
}

// Value: protects=a part whose check fails in Fusion every time holds nothing else up with
// `--keep-going`: the other parts and the assembly are pushed and it is named at the end, whether it was
// saved so before (then it is left as it is), its values changed, or an older datum saved it; without
// the option the push stops there; fails_when=the failed check of a scratch build ends the push (no
// part after it is ever updated again), or each push makes a new version of the part; why_new=the
// failed part above is mended before the next push; seam=edit_part, Found::failed_check; no_claim=as
// above
#[test]
fn a_part_that_fails_its_check_every_time_holds_nothing_up() {
    let bench = Bench::new("failing");
    let push = |more: &[&str]| {
        bench.fusion().did.clear();
        let push = ["fusion-push", "out/rig.fusion.ts", "--folder", "urn:f"];
        let (good, said, wrong) = bench.run(&[&push[..], more].concat());
        assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
        assert!(wrong.contains("part `plate`") || more.is_empty(), "{wrong}");
        (bench.fusion().did.clone(), said)
    };
    let keep = &["--keep-going"][..];
    bench.fusion().misbuilt = Some("plate");
    bench.export(RIG);
    push(keep);
    let failed = bench.fusion().named("plate").clone();

    let thicker = RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)");
    bench.export(&thicker);
    let (did, said) = push(keep);
    let others = ["rebuild block", "save block", "save rig"];
    assert_eq!(did, others, "{said}");
    assert!(said.contains("left as it is"), "{said}");
    assert_eq!(bench.fusion().named("plate").version, failed.version);
    assert_eq!(push(keep).0, [""; 0]);
    assert_eq!(push(&[]).0, [""; 0]);

    // Its values change (the block reads none of them, but it has the parameter in its document).
    bench.export(&thicker.replace("40mm", "45mm"));
    let (mut did, said) = push(keep);
    did.retain(|d| !d.ends_with(" block") && d != "save rig parameters");
    let rebuilt = ["rebuild plate", "save plate", "save rig"];
    assert_eq!(did, rebuilt, "{said}");
    assert_eq!(push(keep).0, [""; 0]);

    // Saved by a datum that says nothing of its faces.
    bench.fusion().named("plate").attributes.remove("parts");
    let (did, said) = push(keep);
    assert_eq!(did, rebuilt, "{said}");
    assert_eq!(push(keep).0, [""; 0]);
}
