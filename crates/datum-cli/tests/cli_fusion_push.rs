//! `datum fusion-push` into a folder that is there already, against a stand-in for the Fusion MCP
//! server on this machine: which documents get a new version, and how. The stand-in keeps what the
//! scripts stamp on each document and knows of each part whether a face lies elsewhere than the
//! export has it. It runs no script, so what a script does in Fusion is not shown here. It also
//! answers as the Fusion of a desktop does (`--local`).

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
    /// A value that an edit in place sets is another one than in the export.
    off: bool,
    /// What it uses has a newer version.
    stale: bool,
    /// One of its sketches is visible.
    sketch: bool,
    /// The marks that its build set in the timeline: the group and the hash of what is before it.
    marks: Vec<(u64, String)>,
    /// What the saved versions say of themselves.
    said: Vec<String>,
}

/// The document a script works on.
#[derive(Clone, Debug, Default)]
enum Active {
    #[default]
    None,
    Saved(String),
    /// The last one of [`Fusion::unsaved`].
    New,
}

#[derive(Debug, Default)]
struct Fusion {
    docs: BTreeMap<String, Doc>,
    /// The open documents that were never saved.
    unsaved: Vec<Doc>,
    active: Active,
    /// The part whose build comes out wrong, so that its check fails.
    misbuilt: Option<&'static str>,
    /// What was done, one word and a document each.
    did: Vec<String>,
    /// The folder of the export that is pushed, and another one that takes its place as soon as
    /// something was done (or nothing does, if there is no such folder).
    meanwhile: Option<[PathBuf; 2]>,
    /// The parts tell their marks, so that a rebuild may go on after the groups that are the same.
    resumes: bool,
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

/// The marks that a script sets.
fn marks_in(code: &str) -> Vec<(u64, String)> {
    let calls = code.split("TLM(").skip(1);
    let mark = |call: &str| {
        let (group, hash) = call.split_once(",'")?;
        Some((group.parse().ok()?, hash.split_once('\'')?.0.to_string()))
    };
    calls.filter_map(mark).collect()
}

impl Fusion {
    fn named(&mut self, name: &str) -> &mut Doc {
        let found = self.docs.values_mut().find(|d| d.name == name);
        found.unwrap_or_else(|| panic!("no `{name}`"))
    }

    fn doc(&mut self) -> &mut Doc {
        match &mut self.active {
            Active::Saved(id) => self.docs.get_mut(id).expect("the active document"),
            Active::New => self.unsaved.last_mut().expect("the new document"),
            Active::None => panic!("no active document"),
        }
    }

    fn tool(&mut self, name: &str, args: &Value) -> Value {
        let reply = self.reply(name, args);
        if let Some([pushed, other]) = self.meanwhile.take_if(|_| !self.did.is_empty()) {
            std::fs::remove_dir_all(&pushed).unwrap();
            if other.exists() {
                std::fs::rename(other, pushed).unwrap();
            }
        }
        reply
    }

    fn reply(&mut self, name: &str, args: &Value) -> Value {
        match (name, args["tool"].as_str()) {
            ("start_fusion", _) => json!({ "engine_session_id": "s" }),
            ("fusion_mcp_execute", _) => {
                let code = args["object"]["script"].as_str().expect("a script");
                match self.script(code) {
                    Ok(result) => json!({ "success": true, "result": result }),
                    Err(why) => json!({ "success": false, "error": why }),
                }
            }
            (_, Some("MCP.ExecuteTypeScript")) => {
                let code = args["arguments"]["code"].as_str().expect("a script");
                match self.script(code) {
                    Ok(result) => json!({ "ok": true, "result": result }),
                    Err(why) => json!({ "ok": false, "error": { "message": why } }),
                }
            }
            (_, Some("MCP.Documents")) => {
                let word = |k: &str| args["arguments"][k].as_str();
                self.save(word("name"), word("description"));
                json!({ "ok": true })
            }
            _ => json!({ "ok": true }),
        }
    }

    fn save(&mut self, name: Option<&str>, what: Option<&str>) {
        if let Active::New = self.active {
            let mut doc = self.unsaved.pop().expect("the new document");
            doc.name = name.expect("a name").to_string();
            let id = format!("urn:{}", doc.name.replace(' ', "-"));
            self.docs.insert(id.clone(), doc);
            self.active = Active::Saved(id);
        }
        let doc = self.doc();
        doc.version += 1;
        doc.said.extend(what.map(str::to_string));
        let did = format!("save {}", doc.name);
        self.did.push(did);
    }

    /// Close the documents that were never saved and are marked with one of these values.
    fn close_unsaved(&mut self, marks: &[Option<String>]) {
        let marked = |d: &Doc| {
            let of = |k: &str| d.attributes.get(k);
            let mut values = [of("scratch"), of("run")].into_iter().flatten();
            values.any(|v| marks.iter().flatten().any(|m| m == v))
        };
        self.unsaved.retain(|d| !marked(d));
        if let (Active::New, true) = (&self.active, self.unsaved.is_empty()) {
            self.active = Active::None;
        }
    }

    /// What a script would answer, told by what is in it.
    fn script(&mut self, code: &str) -> Result<Value, String> {
        // What a build does at its end, when the document is saved in the same call.
        if let Some((build, ending)) = code.split_once("const datumBuilt = ") {
            let built = self.script(build)?;
            let saved = self.script(ending)?;
            let save = self.did.pop().expect("the document is saved");
            self.did.push(format!("build and {save}"));
            return Ok(json!({ "ok": true, "built": built, "saved": saved }));
        }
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
                        "revision": format!("1|v{}", d.version), "vis": u8::from(d.sketch),
                        "stale": d.stale, "outdated": false, "lost": false, "refs": [] });
                    for (k, v) in &d.attributes {
                        row[k] = json!(v);
                    }
                    row["sig_now"] = row["sig"].clone();
                    row
                })
                .collect();
            return Ok(json!({ "ok": true, "rows": rows }));
        }
        if has("const UPS:") {
            let of = code.split_once("][] = ").expect("the uploads").1;
            let of = of
                .split_once(";const look")
                .or(of.split_once("; const look"));
            let list = of.expect("their end").0.replace('\'', "\"");
            let ups: Vec<Value> = serde_json::from_str(&list).expect("a list");
            let row = |up: &Value| {
                let (name, id) = (up[0].as_str().unwrap(), up[1].as_str().unwrap());
                let there =
                    |(k, d): &(&String, &Doc)| d.name == name || name.is_empty() && *k == id;
                let (id, doc) = self.docs.iter().find(there).expect("a saved document");
                json!({ "id": id, "name": doc.name, "version": doc.version, "revision": "" })
            };
            let rows: Vec<Value> = ups.iter().map(row).collect();
            return Ok(json!({ "ok": true, "rows": rows }));
        }
        if has("closed: ds.length") || has("closed: shut.length") {
            self.close_unsaved(
                &["a.value === ", "r.value === "].map(|m| literal(code, m).flatten()),
            );
            return Ok(json!({ "ok": true }));
        }
        if has("// Parameter check") {
            self.did.push("check".into());
            return Ok(json!({ "ok": true }));
        }
        if has("datumEdit(DESIGN,S)") {
            let id = id.expect("the part that is edited");
            let name = self.docs[&id].name.clone();
            self.did.push(format!("compare {name}"));
            let mut builds = self
                .unsaved
                .iter()
                .filter_map(|d| d.attributes.get("scratch"));
            if !builds.any(|token| has(&format!("'{token}'"))) {
                return Err("datum: not editable: the new build is not open".into());
            }
            self.active = Active::Saved(id);
            if self.doc().wrong {
                return Err(
                    "datum: not editable: the finished part has a face elsewhere than the \
                            new build"
                        .into(),
                );
            }
            let changed = u8::from(std::mem::take(&mut self.doc().off));
            return Ok(json!({ "ok": true, "edit": { "changed": changed, "points": 0 } }));
        }
        if has("datumClear(d,0)") {
            self.active = Active::Saved(id.expect("the part that is cleared"));
            self.doc().wrong = false;
            let did = format!("rebuild {}", self.doc().name);
            self.did.push(did);
            return Ok(json!({ "ok": true, "kept": 0, "removed": 0 }));
        }
        if has("datumClear(d,POS)") {
            let did = format!("resume {}", self.doc().name);
            self.did.push(did);
            return Ok(json!({ "ok": true, "kept": 1, "removed": 1 }));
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
            self.doc().sketch = false;
            let [new, version] = ["doc.saveAs(", "doc.save("].map(|m| literal(code, m).flatten());
            if new.is_some() || version.is_some() {
                self.save(new.as_deref(), version.as_deref());
            }
            return Ok(json!({ "ok": true }));
        }
        let id_asked = id.clone();
        if has("documents.open(file,true)") {
            if let Some(id) = id {
                self.active = Active::Saved(id);
            }
            if has("const READS") {
                self.doc().stale = false;
                let did = format!("update {}", self.doc().name);
                self.did.push(did);
            }
        }
        if has("documents.add(") {
            self.unsaved.push(Doc::default());
            self.active = Active::New;
        }
        for (group, hash) in marks_in(code) {
            let marks = &mut self.doc().marks;
            marks.retain(|(g, _)| *g < group);
            marks.push((group, hash));
        }
        for key in ["export", "parameters", "scratch", "run"] {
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
        let marks = match self.docs.get(&at).filter(|_| self.resumes) {
            Some(doc) => doc
                .marks
                .iter()
                .map(|(g, h)| json!([g, h, g + 1]))
                .collect(),
            None => Vec::new(),
        };
        Ok(json!({ "ok": true, "id": at, "name": name, "v": v, "marks": marks, "stale": [] }))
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
            Some("tools/list") => json!({ "tools": [{ "name": "fusion_mcp_execute" }] }),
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
    /// The Fusion is one on this machine.
    local: bool,
    /// Where datum keeps what it read of the documents.
    scans: PathBuf,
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
        Bench {
            dir,
            url,
            fusion,
            local: false,
            scans: "off".into(),
        }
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
            .env("DATUM_FUSION_LOCAL_URL", &self.url)
            .env("DATUM_FUSION_TOKEN", "none")
            .env("DATUM_FUSION_SCAN_CACHE", &self.scans)
            .env("DATUM_GATE_CACHE", "off")
            .env("NO_COLOR", "1")
            .output()
            .expect("run datum");
        let [said, wrong] = [out.stdout, out.stderr].map(|b| String::from_utf8(b).unwrap());
        (out.status.success(), said, wrong)
    }

    fn export(&self, source: &str) {
        self.export_with(source, &[]);
    }

    fn export_with(&self, source: &str, more: &[&str]) {
        let _ = std::fs::remove_dir_all(self.dir.join("out"));
        std::fs::write(self.dir.join("rig.datum"), source).unwrap();
        let args = ["export", "rig.datum", "--target", "fusion", "--documents"];
        self.datum(&[&args[..], &["-o", "out"], more].concat());
    }

    /// The export as datum v0.36.0.0 wrote it: an edit in place compares no face.
    fn export_of_an_older_datum(&self, source: &str) {
        self.export(source);
        for part in ["plate", "block"] {
            let edit = self.dir.join(format!("out/rig.{part}.fusion.edit.ts"));
            let script = std::fs::read_to_string(&edit).unwrap();
            assert!(script.contains("datumFaces("));
            std::fs::write(&edit, script.replace("datumFaces(", "older(")).unwrap();
        }
    }

    fn try_push(&self, more: &[&str]) -> (bool, String, String) {
        self.fusion().did.clear();
        let push = ["fusion-push", "out/rig.fusion.ts", "--folder", "urn:f"];
        let local: &[&str] = if self.local { &["--local"] } else { &[] };
        self.run(&[&push[..], local, more].concat())
    }

    /// What a push of the export did.
    fn push(&self, more: &[&str]) -> (Vec<String>, String) {
        let (good, said, wrong) = self.try_push(more);
        assert!(good, "{more:?}\n{said}\n{wrong}");
        (self.fusion().did.clone(), said)
    }

    /// Whether the part says of itself that each of its faces was compared.
    fn is_compared(&self, name: &str) -> bool {
        let fusion = &mut self.fusion();
        let said = &fusion.named(name).attributes;
        said.contains_key("fp") && said.get("parts") == said.get("fp")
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
// stamped then; one that was not is held against a new build; fails_when=an update stamps a part
// whose faces nobody looked at (its checks see volume, area and box only); why_new=the test above
// changes nothing in the design; seam=as above; no_claim=as above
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
}

// Value: protects=an export of a datum whose edit in place compares no face makes no part of a folder
// anew, which would break every joint on a raw face of it: where a part needs to be compared, or was
// changed and needs the edit, the push ends before it touches anything and says to export again; a new
// folder, parts that were compared and new values go on, and `--force` rebuilds; fails_when=such a part
// is rebuilt whole without a word, also when the update of a compared one does not follow, or an old
// export is refused where it does no harm; why_new=the other exports are of this datum; seam=
// refuse_blind_edits; no_claim=as above
#[test]
fn an_export_of_an_older_datum_makes_no_part_anew() {
    let bench = Bench::new("older");
    bench.export_of_an_older_datum(RIG);
    bench.push(&[]);
    assert!(bench.is_compared("plate") && bench.is_compared("block"));
    assert_eq!(bench.push(&[]).0, [""; 0]);
    bench.export_of_an_older_datum(&RIG.replace("40mm", "45mm"));
    let (did, said) = bench.push(&[]);
    assert!(did.contains(&"update plate".into()), "{said}");
    assert!(!did.iter().any(|d| d.starts_with("rebuild")), "{did:?}");

    let refused = |parts: &str, more: &[&str]| {
        let before = bench.fusion().docs.clone();
        let (good, said, wrong) = bench.try_push(more);
        let why =
            format!("the export was written by an older datum, whose edit in place of {parts} ");
        assert!(
            !good && wrong.contains("[E0929]") && wrong.contains(&why),
            "{said}\n{wrong}"
        );
        assert!(wrong.contains("export the design again"), "{wrong}");
        let versions = |docs: &BTreeMap<String, Doc>| -> Vec<u64> {
            docs.values().map(|d| d.version).collect()
        };
        assert_eq!(versions(&before), versions(&bench.fusion().docs));
        bench.fusion().did.clone()
    };
    for name in ["plate", "block"] {
        bench.fusion().named(name).attributes.remove("parts");
    }
    for more in [&[][..], &["--dry-run"], &["--keep-going"]] {
        assert_eq!(refused("`plate`, `block`", more), [""; 0]);
    }
    assert_eq!(refused("`block`", &["--only", "block"]), [""; 0]);
    // The first exports had no script for an edit in place at all.
    let index = bench.dir.join("out/rig.fusion.ts");
    let listed = std::fs::read_to_string(&index).unwrap();
    let left = listed.lines().filter(|l| !l.starts_with("//   EDIT "));
    let left = left.collect::<Vec<_>>().join("\n");
    assert!(left.len() < listed.len());
    std::fs::write(&index, left).unwrap();
    assert_eq!(refused("`plate`, `block`", &[]), [""; 0]);
    let (did, said) = bench.push(&["--force"]);
    let anew = [
        "rebuild plate",
        "save plate",
        "rebuild block",
        "save block",
        "save rig",
    ];
    assert_eq!(did, anew, "{said}");
    assert!(bench.is_compared("plate") && bench.is_compared("block"));

    // Compared, but another design now, which an edit in place may follow. (Its structure is told by
    // a recipe that is not compared.)
    let structure = "1:0".to_string();
    let mut fusion = bench.fusion();
    let plate = &mut fusion.named("plate").attributes;
    let known = plate.insert("structure".into(), structure).unwrap();
    drop(fusion);
    bench.export_of_an_older_datum(
        &RIG.replace("40mm", "45mm")
            .replace("5mm), 1mm", "5mm), 2mm"),
    );
    assert_eq!(refused("`plate`", &[]), [""; 0]);
    let mut fusion = bench.fusion();
    let plate = &mut fusion.named("plate").attributes;
    plate.insert("structure".into(), known);
    drop(fusion);

    // The checks of the update fail: nobody knew that before.
    bench.export_of_an_older_datum(&RIG.replace("40mm", "50mm"));
    bench.fusion().misbuilt = Some("plate");
    let before = bench.fusion().named("plate").version;
    let (good, said, wrong) = bench.try_push(&[]);
    assert!(!good && wrong.contains("[E0929]"), "{said}\n{wrong}");
    assert!(wrong.contains("in place of `plate` "), "{wrong}");
    let did = bench.fusion().did.clone();
    assert!(did.contains(&"update plate".into()), "{did:?}");
    assert!(!did.contains(&"rebuild plate".into()), "{did:?}");
    assert_eq!(bench.fusion().named("plate").version, before);
}

// Value: protects=a part that is saved although its check failed (`--keep-going`) does not count as
// compared, so that the next push holds it against a new build and mends it; fails_when=it is stamped
// like one that was built well: every later push calls the wrong part `unchanged`; why_new=no build of the
// stand-in failed its check; seam=as above; no_claim=as above
#[test]
fn a_part_that_failed_its_check_does_not_count_as_compared() {
    let bench = Bench::new("failed");
    bench.export(RIG);
    let failing = |name| {
        bench.fusion().misbuilt = Some(name);
        let (good, said, wrong) = bench.try_push(&["--keep-going"]);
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
// part after it is ever updated again), each push makes a new version of the part, or leaves the failed
// build open in the session; why_new=the failed part above is mended before the next push; seam=
// edit_part, Found::failed_check; no_claim=as above
#[test]
fn a_part_that_fails_its_check_every_time_holds_nothing_up() {
    let bench = Bench::new("failing");
    let push = |more: &[&str]| {
        let (good, said, wrong) = bench.try_push(more);
        assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
        assert!(wrong.contains("part `plate`") || more.is_empty(), "{wrong}");
        let fusion = bench.fusion();
        assert_eq!(fusion.unsaved.len(), 0, "{:?}", fusion.unsaved);
        (fusion.did.clone(), said)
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

// Value: protects=the last step of a push (stale references, a visible sketch) saves a part with what is
// known of its faces: one that was compared stays so, one that was not becomes nothing better;
// fails_when=it takes the stamp off (the next push compares the part again, for ever) or gives it to
// a part whose faces nobody looked at; why_new=no document of the other tests is tidied; seam=
// finalize; no_claim=as above
#[test]
fn the_last_step_changes_nothing_of_what_is_known_of_the_faces() {
    let bench = Bench::new("last");
    bench.export(RIG);
    bench.push(&[]);
    bench.fusion().named("block").attributes.remove("parts");
    for stale in [true, false] {
        for name in ["plate", "block"] {
            let mut fusion = bench.fusion();
            let part = fusion.named(name);
            (part.stale, part.sketch) = (stale, !stale);
        }
        // (It goes to the last step at once.)
        let (did, said) = bench.push(&["--checks-only"]);
        let tidied: &[&str] = match stale {
            true => &["update plate", "save plate", "update block", "save block"],
            false => &["save plate", "save block"],
        };
        assert_eq!(did, [tidied, &["save rig"]].concat(), "{said}");
        assert!(bench.is_compared("plate") && !bench.is_compared("block"));
    }
}

// Value: protects=in the user's own Fusion a part is built, stamped and saved in one call, with the stamp
// that its faces are known, and one whose check fails is neither saved nor left open; fails_when=the
// stamp of that call is another one than that of a cloud session, so that the next push compares every
// part again; why_new=the other pushes go to a cloud session; seam=desktop::after_build, stamp_js;
// no_claim=as above
#[test]
fn a_fusion_on_this_machine_stamps_a_part_in_the_call_that_builds_it() {
    let mut bench = Bench::new("local");
    bench.local = true;
    bench.export(RIG);
    bench.fusion().misbuilt = Some("plate");
    let (good, said, wrong) = bench.try_push(&[]);
    assert!(!good && wrong.contains("E0926"), "{said}\n{wrong}");
    let mut fusion = bench.fusion();
    assert_eq!(fusion.did, ["save rig parameters"]);
    assert_eq!(fusion.unsaved.len(), 0, "{:?}", fusion.unsaved);
    fusion.misbuilt = None;
    drop(fusion);

    let (did, said) = bench.push(&[]);
    let built = ["build and save plate", "build and save block", "save rig"];
    assert_eq!(did, built, "{said}");
    assert!(bench.is_compared("plate") && bench.is_compared("block"));
    assert_eq!(bench.push(&[]).0, [""; 0]);

    bench.fusion().named("block").attributes.remove("parts");
    let (did, said) = bench.push(&[]);
    assert_eq!(did, ["compare block", "save block", "save rig"], "{said}");
    assert!(bench.is_compared("block"));
    bench.export(&RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)"));
    let (did, said) = bench.push(&[]);
    let anew = ["rebuild block", "build and save block", "save rig"];
    assert_eq!(did, anew, "{said}");
    assert!(bench.is_compared("block"));
    assert_eq!(bench.push(&[]).0, [""; 0]);
}

// Value: protects=the parameter checks, which take minutes, run after a part was changed and not after
// one was only compared and stamped; fails_when=the stamp that every part of an older datum gets once
// starts them, or an edit that did change something counts as a stamp and they are left out;
// why_new=no other export here has a parameter check; seam=only_stamped; no_claim=as above
#[test]
fn only_a_real_change_starts_the_parameter_checks() {
    let bench = Bench::new("checks");
    bench.export_with(RIG, &["--param-check", "w=45mm"]);
    // What a push did, and how many steps of the checks ran.
    let push = || {
        let (mut did, said) = bench.push(&[]);
        let all = did.len();
        did.retain(|d| d != "check");
        (all - did.len(), did, said)
    };
    let (every, _, said) = push();
    assert!(every > 0, "{said}");
    assert_eq!(push().0, 0);
    for off in [false, true] {
        let mut fusion = bench.fusion();
        let block = fusion.named("block");
        block.attributes.remove("parts");
        block.off = off;
        drop(fusion);
        let (checks, did, said) = push();
        assert_eq!(did, ["compare block", "save block", "save rig"], "{said}");
        assert_eq!(checks, if off { every } else { 0 }, "{said}");
    }
}

// Value: protects=a scan opens no part again that it read at this version; fails_when=the stamp of a
// part's faces keeps its record out of the store, as that of an assembly does, and every push opens
// every part; why_new=the store is switched off in the other tests; seam=scan_cache::eligible;
// no_claim=how long Fusion takes to open one
#[test]
fn a_scan_opens_a_part_it_has_read_only_once() {
    let mut bench = Bench::new("scans");
    bench.scans = bench.dir.join("scans");
    bench.export(RIG);
    bench.push(&[]);
    // (The assembly is walked again.)
    let (_, said) = bench.push(&["--dry-run"]);
    assert!(
        said.contains("scan: reused 3 of 4 saved document(s)"),
        "{said}"
    );
}

// Value: protects=a push runs the files that it checked and stamps what it built, whatever happens to the
// export's folder while it runs: another export is written there, or it is deleted; and a file it cannot
// read ends it before it does anything; fails_when=a file is read again after a decision, so that a part
// is built anew without `--force` since its edit now compares no face, or one that was only tidied gets
// the stamp of the next export and stays as it is for ever; why_new=nothing touches the export in the
// other tests; seam=fusion_push::files; no_claim=an export that is written while a push starts
#[test]
fn a_push_runs_the_files_that_it_checked() {
    let bench = Bench::new("meanwhile");
    let [out, other] = ["out", "other"].map(|d| bench.dir.join(d));
    bench.export(RIG);
    bench.push(&[]);

    let compared = [
        "compare plate",
        "save plate",
        "compare block",
        "save block",
        "save rig",
    ];
    for older in [true, false] {
        if older {
            bench.export_of_an_older_datum(RIG);
            std::fs::rename(&out, &other).unwrap();
        }
        bench.export(RIG);
        let mut fusion = bench.fusion();
        for name in ["plate", "block"] {
            fusion.named(name).attributes.remove("parts");
        }
        fusion.meanwhile = Some([out.clone(), other.clone()]);
        drop(fusion);
        let (did, said) = bench.push(&[]);
        assert_eq!(did, compared, "{said}");
        assert!(bench.fusion().meanwhile.is_none() && out.exists() == older);
    }

    // The next export has a thicker block. This push only hides a sketch of the block.
    bench.export(&RIG.replace("box(10mm, 10mm, 10mm)", "box(10mm, 10mm, 12mm)"));
    std::fs::rename(&out, &other).unwrap();
    bench.export(RIG);
    let mut fusion = bench.fusion();
    fusion.named("plate").attributes.remove("parts");
    fusion.named("block").sketch = true;
    fusion.meanwhile = Some([out.clone(), other]);
    drop(fusion);
    let (did, said) = bench.push(&[]);
    let hidden = [&compared[..2], &["save rig", "save block", "save rig"]].concat();
    assert_eq!(did, hidden, "{said}");
    let (did, said) = bench.push(&[]);
    assert!(did.contains(&"save block".to_string()), "{did:?}\n{said}");
    assert_eq!(bench.push(&[]).0, [""; 0]);

    std::fs::remove_file(out.join("rig.block.fusion.edit.ts")).unwrap();
    let (good, said, wrong) = bench.try_push(&[]);
    assert!(
        !good && wrong.contains("[E0925]") && wrong.contains("cannot read"),
        "{said}\n{wrong}"
    );
    assert_eq!(bench.fusion().did, [""; 0]);
}

// Value: protects=a rebuild that goes on after the groups which are the same needs no folder and leaves
// nothing in the user's: the scripts for the rest are made and run; fails_when=they are written beside the
// export, or the push fails there after it has cleared the open part; why_new=no part of the stand-in was
// ever resumed; seam=resume_part, Files::put; no_claim=what the scripts do in Fusion
#[test]
fn a_resumed_part_writes_nothing_beside_the_export() {
    let bench = Bench::new("resumed");
    bench.fusion().resumes = true;
    bench.export(RIG);
    bench.push(&[]);
    let out = bench.dir.join("out");
    let files = || -> Vec<PathBuf> {
        let listed = std::fs::read_dir(&out).unwrap();
        let mut files: Vec<PathBuf> = listed.map(|f| f.unwrap().path()).collect();
        files.sort();
        files
    };
    let plate = "fillet(box(w, 20mm, 5mm), 1mm)";
    for (hole, stays) in [("30mm", true), ("20mm", false)] {
        let hole = format!("cut({plate}, move(box(4mm, 4mm, 20mm), {hole}, 8mm, -5mm))");
        bench.export(&RIG.replace(plate, &hole));
        let exported = files();
        if !stays {
            // The folder goes as soon as the part is cleared.
            bench.fusion().meanwhile = Some([out.clone(), bench.dir.join("none")]);
        }
        let (did, said) = bench.push(&[]);
        assert_eq!(did, ["resume plate", "save plate", "save rig"], "{said}");
        assert!(said.contains("rig.plate.fusion.resume-01.ts"), "{said}");
        assert_eq!(out.exists(), stays);
        if stays {
            assert_eq!(files(), exported);
        }
    }
}
