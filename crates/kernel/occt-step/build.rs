// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Makes the Rust of the entity classes from `src/entities/entities.tbl`: one file per package of OCCT, and the lists
//! by which the reader finds a class. The table says at its top what its lines mean.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;
use std::{env, fs};

const PACKAGES: [(&str, &str); 7] = [
    ("StepBasic", "step_basic"),
    ("StepGeom", "step_geom"),
    ("StepShape", "step_shape"),
    ("StepRepr", "step_repr"),
    ("StepVisual", "step_visual"),
    ("StepAP214", "step_ap214"),
    ("HeaderSection", "header_section"),
];

/// How a field is read and written: what stands behind its name in a list of parameters.
#[derive(Clone, Default, PartialEq)]
struct Attr {
    read_optional: bool,
    write_optional: bool,
    msg: Option<String>,
    item: Option<String>,
    flags: Vec<String>,
}

#[derive(Clone)]
enum Param {
    Field(String, Attr),
    /// `*`, a value that follows from others.
    Derived(String),
    /// Written from the field, but not read (`-name`).
    WriteOnly(String),
}

#[derive(Default, Clone)]
struct Part {
    name: String,
    short: String,
    params: Vec<Param>,
    check: Option<String>,
    nocheck: bool,
    reads: bool,
    writes: bool,
}

#[derive(Default)]
struct Class {
    name: String,
    base: Option<String>,
    fields: Vec<(String, String, Attr)>,
    step: Vec<String>,
    alias: Vec<Vec<String>>,
    complex: Vec<Vec<String>>,
    check: Option<String>,
    params: Option<Vec<Param>>,
    parts: Vec<Part>,
    by_name: bool,
    unsorted: bool,
    custom: Vec<String>,
    share: Option<Vec<String>>,
    not_complex: bool,
    write_nothing: bool,
    unless_failed: bool,
}

struct Enum {
    name: String,
    values: Vec<(String, String)>,
}

struct Select {
    name: String,
    cases: Vec<(String, i32, bool)>,
    member: Option<String>,
}

#[derive(Default)]
struct Table {
    classes: Vec<Class>,
    enums: Vec<Enum>,
    selects: Vec<Select>,
    names: Vec<(String, String)>,
}

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=src/entities/entities.tbl");
    let text = fs::read_to_string("src/entities/entities.tbl").expect("the entity table");
    let table = parse(&text);
    let out = env::var("OUT_DIR").expect("OUT_DIR");
    for (package, module) in PACKAGES {
        let rust = Writer::new(&table).package(package);
        fs::write(Path::new(&out).join(format!("{module}.rs")), rust).expect("write the entity classes");
    }
    fs::write(Path::new(&out).join("classes.rs"), Writer::new(&table).lists()).expect("write the class lists");
}

// ---- the table ----

fn attr(text: &str, line: usize) -> Attr {
    let mut a = Attr::default();
    let mut rest = text.trim();
    if let Some(r) = rest.strip_prefix('?') {
        rest = r;
        (a.read_optional, a.write_optional) = (true, true);
        if let Some(r) = rest.strip_prefix('r') {
            rest = r;
            a.write_optional = false;
        } else if let Some(r) = rest.strip_prefix('w') {
            rest = r;
            a.read_optional = false;
        }
    }
    let quoted = |r: &mut &str| -> Option<String> {
        let s = r.strip_prefix('"')?;
        let end = s.find('"').unwrap_or_else(|| panic!("line {line}: open quote"));
        *r = &s[end + 1..];
        Some(s[..end].to_string())
    };
    if let Some(r) = rest.strip_prefix('=') {
        rest = r;
        a.msg = quoted(&mut rest);
        if let Some(r) = rest.strip_prefix('/') {
            rest = r;
            a.item = quoted(&mut rest);
        }
    }
    a.flags = rest.split('|').map(str::trim).filter(|f| !f.is_empty()).map(str::to_string).collect();
    a
}

fn split_outside_quotes(text: &str) -> Vec<&str> {
    let (mut out, mut start, mut quoted) = (Vec::new(), 0, false);
    for (i, c) in text.char_indices() {
        match c {
            '"' => quoted = !quoted,
            ',' if !quoted => {
                out.push(text[start..i].trim());
                start = i + 1;
            }
            _ => {}
        }
    }
    out.push(text[start..].trim());
    out.retain(|s| !s.is_empty());
    out
}

fn parse(text: &str) -> Table {
    enum In {
        None,
        Class,
        Enum,
        Select,
    }
    let mut t = Table::default();
    let mut at = In::None;
    // The parameters are taken apart once all fields are known.
    let mut later: Vec<(usize, Option<usize>, String, usize)> = Vec::new();
    for (n, raw) in text.lines().enumerate() {
        let line = n + 1;
        let l = raw.trim();
        if l.is_empty() || l.starts_with('#') {
            continue;
        }
        let (word, rest) = l.split_once(' ').map_or((l, ""), |(a, b)| (a, b.trim()));
        if !raw.starts_with(' ') {
            match word {
                "class" => {
                    let (name, base) = rest.split_once(" : ").map_or((rest, None), |(a, b)| (a, Some(b.to_string())));
                    t.classes.push(Class { name: name.to_string(), base, ..Class::default() });
                    at = In::Class;
                }
                "enum" => {
                    t.enums.push(Enum { name: rest.to_string(), values: Vec::new() });
                    at = In::Enum;
                }
                "select" => {
                    t.selects.push(Select { name: rest.to_string(), cases: Vec::new(), member: None });
                    at = In::Select;
                }
                "name" => {
                    let (long, short) = rest.split_once(' ').unwrap_or_else(|| panic!("line {line}: name LONG SHORT"));
                    t.names.push((long.to_string(), short.to_string()));
                }
                _ => panic!("line {line}: {word}"),
            }
            continue;
        }
        match at {
            In::None => panic!("line {line}: outside of everything"),
            In::Enum => {
                let e = t.enums.last_mut().unwrap();
                e.values.push((word.to_string(), rest.to_string()));
            }
            In::Select => {
                let s = t.selects.last_mut().unwrap();
                if word == "member" {
                    s.member = Some(rest.to_string());
                    continue;
                }
                let (class, no) = word.split_once('=').map_or((word, s.cases.len() as i32 + 1), |(c, n)| {
                    (c, n.parse().unwrap_or_else(|_| panic!("line {line}: case number")))
                });
                s.cases.push((class.to_string(), no, rest == "exactly"));
            }
            In::Class => {
                let k = t.classes.len() - 1;
                let c = &mut t.classes[k];
                let words = || rest.split(' ').map(str::to_string).collect::<Vec<_>>();
                if let Some(name) = word.strip_suffix(':') {
                    let end = rest.find(' ').unwrap_or(rest.len());
                    c.fields.push((name.to_string(), rest[..end].to_string(), attr(&rest[end..], line)));
                    continue;
                }
                match word {
                    "step" => c.step = words(),
                    "alias" => c.alias.push(words()),
                    "complex" => c.complex.push(words()),
                    "check" => c.check = Some(rest.trim_matches('"').to_string()),
                    "read" => {
                        c.by_name = rest.starts_with("named");
                        c.unsorted = rest.ends_with("unsorted");
                    }
                    "params" => {
                        c.params = Some(Vec::new());
                        later.push((k, None, rest.to_string(), line));
                    }
                    "part" | "rpart" | "wpart" => {
                        let mut p = Part { reads: word != "wpart", writes: word != "rpart", ..Part::default() };
                        let (name, mut list) = rest.split_once(' ').unwrap_or((rest, ""));
                        let (name, short) = name.split_once('/').unwrap_or((name, ""));
                        (p.name, p.short) = (name.to_string(), short.to_string());
                        if let Some(i) = list.find("|nocheck") {
                            p.nocheck = true;
                            list = &list[..i];
                        } else if let Some(i) = list.find("|check=") {
                            p.check = Some(list[i + 7..].trim().trim_matches('"').to_string());
                            list = &list[..i];
                        }
                        c.parts.push(p);
                        later.push((k, Some(c.parts.len() - 1), list.to_string(), line));
                    }
                    "custom" => c.custom.push(rest.to_string()),
                    "share" => {
                        c.share = Some(if rest == "nothing" {
                            Vec::new()
                        } else {
                            rest.split(',').map(|s| s.trim().to_string()).collect()
                        });
                    }
                    "notcomplex" => c.not_complex = true,
                    "write" => c.write_nothing = true,
                    "unless_failed" => c.unless_failed = true,
                    _ => panic!("line {line}: {word}"),
                }
            }
        }
    }
    for (k, part, list, line) in later {
        let params: Vec<Param> = split_outside_quotes(&list)
            .into_iter()
            .map(|p| {
                if let Some(n) = p.strip_prefix('*') {
                    return Param::Derived(n.to_string());
                }
                if let Some(n) = p.strip_prefix('-') {
                    return Param::WriteOnly(n.to_string());
                }
                let end = p.find(|c: char| !(c.is_alphanumeric() || c == '_')).unwrap_or(p.len());
                let (name, rest) = p.split_at(end);
                let a = match rest {
                    "" => field(&t, k, name).unwrap_or_else(|| panic!("line {line}: no field {name}")).2.clone(),
                    "!" => Attr::default(),
                    _ => attr(rest, line),
                };
                Param::Field(name.to_string(), a)
            })
            .collect();
        match part {
            Some(i) => t.classes[k].parts[i].params = params,
            None => t.classes[k].params = Some(params),
        }
    }
    t
}

fn class<'a>(t: &'a Table, name: &str) -> Option<&'a Class> {
    t.classes.iter().find(|c| c.name == name)
}

/// The classes from the root down to class `k`.
fn chain(t: &Table, k: usize) -> Vec<&Class> {
    let mut out = vec![&t.classes[k]];
    while let Some(b) = out.last().and_then(|c| c.base.as_deref()) {
        out.push(class(t, b).unwrap_or_else(|| panic!("no class {b}")));
    }
    out.reverse();
    out
}

fn field<'a>(t: &'a Table, k: usize, name: &str) -> Option<&'a (String, String, Attr)> {
    chain(t, k).into_iter().rev().find_map(|c| c.fields.iter().find(|f| f.0 == name))
}

fn snake(name: &str) -> String {
    let c: Vec<char> = name.chars().collect();
    let mut out = String::new();
    for (i, &x) in c.iter().enumerate() {
        let before = i.checked_sub(1).map(|j| c[j]);
        let starts = x.is_ascii_uppercase()
            && before.is_some_and(|b| {
                b.is_ascii_lowercase()
                    || b.is_ascii_digit()
                    || (b.is_ascii_uppercase() && c.get(i + 1).is_some_and(char::is_ascii_lowercase))
            });
        if starts {
            out.push('_');
        }
        out.push(x.to_ascii_lowercase());
    }
    out
}

// ---- the Rust ----

struct Writer<'a> {
    t: &'a Table,
    ids: BTreeMap<&'a str, usize>,
    out: String,
}

/// Prints one line of Rust.
macro_rules! line {
    ($w:expr, $($a:tt)*) => { let _ = writeln!($w.out, $($a)*); };
}

impl<'a> Writer<'a> {
    fn new(t: &'a Table) -> Self {
        let ids = t.classes.iter().enumerate().map(|(i, c)| (c.name.as_str(), i)).collect();
        Self { t, ids, out: String::new() }
    }

    fn is_select(&self, name: &str) -> bool {
        self.t.selects.iter().any(|s| s.name == name)
    }

    fn is_enum(&self, name: &str) -> bool {
        self.t.enums.iter().any(|e| e.name == name)
    }

    /// `crate::entities::step_geom::Plane` for `StepGeom_Plane`.
    fn path(&self, name: &str) -> String {
        let (package, class) = name.split_once('_').unwrap_or_else(|| panic!("{name}"));
        let module = PACKAGES.iter().find(|p| p.0 == package).unwrap_or_else(|| panic!("package of {name}")).1;
        format!("crate::entities::{module}::{class}")
    }

    fn rust_type(&self, ty: &str) -> String {
        if let Some(i) = ty.strip_prefix("[[") {
            return match i.strip_suffix("]..]") {
                Some(i) => format!("Vec<Vec<{}>>", self.rust_type(i)),
                None => format!("Grid<{}>", self.rust_type(i.trim_end_matches("]]"))),
            };
        }
        if let Some(i) = ty.strip_prefix('[') {
            return format!("Vec<{}>", self.rust_type(i.trim_end_matches(']')));
        }
        match ty {
            "str" => "Text".into(),
            "int" => "i32".into(),
            "real" => "f64".into(),
            "bool" => "bool".into(),
            "logical" => "Logical".into(),
            "any" => "Handle<Any>".into(),
            "member" => "Handle<SelectMember>".into(),
            "coords" => "Coords".into(),
            "xyz" => "[f64; 3]".into(),
            "direction_count" => "DirectionCount".into(),
            "box_characteristic" => "BoxCharacteristic".into(),
            _ if self.is_enum(ty) || self.is_select(ty) => self.path(ty),
            _ => format!("Handle<{}>", self.path(ty)),
        }
    }

    /// A number, a truth value, a word or a list: undefined is `None`, not a null handle.
    fn is_plain(&self, ty: &str) -> bool {
        matches!(ty, "int" | "real" | "bool" | "logical") || ty.starts_with('[') || self.is_enum(ty)
    }

    fn is_shared(&self, ty: &str) -> bool {
        let t = ty.trim_matches(|c| "[].".contains(c));
        t == "any" || self.is_select(t) || self.ids.contains_key(t)
    }

    fn field_type(&self, ty: &str, a: &Attr) -> String {
        let r = self.rust_type(ty);
        if a.read_optional && self.is_plain(ty) {
            format!("Option<{r}>")
        } else {
            r
        }
    }

    fn package(mut self, package: &str) -> String {
        let prefix = format!("{package}_");
        let t = self.t;
        for e in t.enums.iter().filter(|e| e.name.starts_with(&prefix)) {
            self.enumeration(e);
        }
        for s in t.selects.iter().filter(|s| s.name.starts_with(&prefix)) {
            self.select(s);
        }
        for (k, c) in t.classes.iter().enumerate().filter(|(_, c)| c.name.starts_with(&prefix)) {
            self.class(k, c);
        }
        self.out
    }

    fn enumeration(&mut self, e: &Enum) {
        let name = e.name.split_once('_').unwrap().1;
        line!(self, "/// `{}`.", e.name);
        line!(self, "#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]\npub enum {name} {{");
        for (i, (v, _)) in e.values.iter().enumerate() {
            line!(self, "{}    {v},", if i == 0 { "    #[default]\n" } else { "" });
        }
        line!(self, "}}\nimpl EnumText for {name} {{");
        line!(self, "    const NAME: &'static str = \"{}\";", snake(name));
        line!(self, "    fn text(self) -> &'static str {{\n        match self {{");
        for (v, text) in &e.values {
            line!(self, "            Self::{v} => \"{text}\",");
        }
        line!(self, "        }}\n    }}\n    fn from_text(text: &str) -> Option<Self> {{\n        match text {{");
        for (v, text) in &e.values {
            line!(self, "            \"{text}\" => Some(Self::{v}),");
        }
        line!(self, "            _ => None,\n        }}\n    }}\n}}");
    }

    fn select(&mut self, s: &Select) {
        let name = s.name.split_once('_').unwrap().1;
        line!(self, "/// `{}`: one of", s.name);
        for (c, no, _) in &s.cases {
            line!(self, "/// {no}: `{c}`,");
        }
        if let Some(m) = &s.member {
            line!(self, "/// or a value with a name ({m}).");
        }
        line!(self, "#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]\npub struct {name}(pub Handle<Any>);");
        line!(self, "impl SelectType for {name} {{");
        line!(self, "    const CASES: &'static [(ClassId, i32, bool)] = &[");
        for (c, no, exactly) in &s.cases {
            let id = match c.as_str() {
                "StepBasic_SizeMember" => "ClassId::SIZE_MEMBER".to_string(),
                "StepVisual_NullStyleMember" => "ClassId::NULL_STYLE_MEMBER".to_string(),
                "StepBasic_MeasureValueMember" => "ClassId::MEASURE_VALUE_MEMBER".to_string(),
                "StepData_SelectNamed" => "ClassId::SELECT_NAMED".to_string(),
                _ => format!("{}::CLASS", self.path(c)),
            };
            line!(self, "        ({id}, {no}, {exactly}),");
        }
        line!(self, "    ];");
        if let Some(m) = &s.member {
            let kind = m[..1].to_uppercase() + &m[1..];
            line!(self, "    const MEMBER: Option<MemberClass> = Some(MemberClass::{kind});");
        }
        line!(self, "    fn value(&self) -> Handle<Any> {{\n        self.0\n    }}");
        line!(self, "    fn from_value(value: Handle<Any>) -> Self {{\n        Self(value)\n    }}\n}}");
        line!(self, "impl Shared for {name} {{\n    fn share(&self, list: &mut Vec<Ref<Any>>) {{");
        line!(self, "        list.extend(self.0);\n    }}\n}}");
        line!(self, "impl ToAny for {name} {{\n    fn to_any(self) -> Handle<Any> {{\n        self.0\n    }}\n}}");
        for from in ["Handle<Any>", "Ref<Any>"] {
            let v = if from == "Ref<Any>" { "Some(value)" } else { "value" };
            line!(self, "impl From<{from}> for {name} {{\n    fn from(value: {from}) -> Self {{");
            line!(self, "        Self({v})\n    }}\n}}");
        }
        line!(self, "impl<T: EntityClass> From<Ref<T>> for {name} {{\n    fn from(value: Ref<T>) -> Self {{");
        line!(self, "        Self(Some(value.any()))\n    }}\n}}");
        line!(self, "impl<T: EntityClass> From<Handle<T>> for {name} {{\n    fn from(value: Handle<T>) -> Self {{");
        line!(self, "        Self(value.map(Ref::any))\n    }}\n}}");
    }

    fn class(&mut self, k: usize, c: &Class) {
        let name = c.name.split_once('_').unwrap().1;
        line!(self, "/// `{}`{}.", c.name, c.step.first().map_or(String::new(), |s| format!(", `{s}` in a file")));
        line!(self, "#[derive(Clone, Debug, Default, PartialEq)]\npub struct {name} {{");
        if let Some(b) = &c.base {
            line!(self, "    pub base: {},", self.path(b));
        }
        for (f, ty, a) in &c.fields {
            line!(self, "    pub {f}: {},", self.field_type(ty, a));
        }
        line!(self, "}}\nimpl EntityClass for {name} {{\n    const CLASS: ClassId = ClassId({k});\n}}");
        if let Some(b) = &c.base {
            let b = self.path(b);
            line!(self, "impl std::ops::Deref for {name} {{\n    type Target = {b};");
            line!(self, "    fn deref(&self) -> &Self::Target {{\n        &self.base\n    }}\n}}");
            line!(self, "impl std::ops::DerefMut for {name} {{");
            line!(self, "    fn deref_mut(&mut self) -> &mut Self::Target {{\n        &mut self.base\n    }}\n}}");
        }
        for up in chain(self.t, k).iter().rev().skip(1) {
            let up = self.path(&up.name);
            line!(self, "impl From<Ref<{name}>> for Ref<{up}> {{\n    fn from(r: Ref<{name}>) -> Self {{");
            line!(self, "        r.retype()\n    }}\n}}");
        }
        line!(self, "impl Entity for {name} {{");
        line!(self, "    fn class(&self) -> ClassId {{\n        Self::CLASS\n    }}");
        line!(self, "    fn as_any(&self) -> &dyn std::any::Any {{\n        self\n    }}");
        line!(self, "    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {{\n        self\n    }}");
        if c.base.is_some() {
            line!(self, "    fn base(&self) -> Option<&dyn Entity> {{\n        Some(&self.base)\n    }}");
            line!(self, "    fn base_mut(&mut self) -> Option<&mut dyn Entity> {{\n        Some(&mut self.base)\n    }}");
        }
        if !c.step.is_empty() || !c.alias.is_empty() || !c.complex.is_empty() {
            self.read(k, c);
            self.write(k, c);
        }
        self.share(k, c);
        line!(self, "}}");
    }

    /// The parameters of a class that stands alone in its record.
    fn params(&self, k: usize) -> Vec<Param> {
        self.t.classes[k].params.clone().unwrap_or_else(|| {
            let fields = chain(self.t, k).into_iter().flat_map(|c| &c.fields);
            let fields = fields.filter(|f| !f.2.flags.iter().any(|x| x == "noparam"));
            fields.map(|(n, _, a)| Param::Field(n.clone(), a.clone())).collect()
        })
    }

    fn custom(&self, c: &Class, what: &str) -> Option<String> {
        let name = snake(c.name.split_once('_').unwrap().1);
        c.custom.iter().any(|x| x == what).then(|| format!("special::{what}_{name}"))
    }

    fn read(&mut self, k: usize, c: &Class) {
        line!(self, "    fn read_step(&mut self, cx: &mut ReadCx, num: i32) {{");
        if let Some(f) = self.custom(c, "read") {
            line!(self, "        {f}(self, cx, num);\n    }}");
            return;
        }
        if c.parts.is_empty() {
            let params = self.params(k);
            let own = c.step.first().map(|s| s.to_lowercase());
            let check = c.check.clone().or(own).unwrap_or_else(|| panic!("{}: no name to check", c.name));
            line!(self, "        if !cx.check_nb_params(num, {}, \"{check}\") {{\n            return;\n        }}", params.len());
            self.read_params(k, &params);
            if c.unless_failed {
                line!(self, "        if cx.check.has_failed() {{\n            *self = Self::default();\n        }}");
            }
        } else {
            let reads: Vec<&Part> = c.parts.iter().filter(|p| p.reads).collect();
            if c.by_name || reads.iter().any(|p| !p.short.is_empty()) {
                line!(self, "        let num0 = num;");
            }
            line!(self, "        let mut num = {};", if c.by_name { "0" } else { "num" });
            for (i, p) in reads.iter().enumerate() {
                if c.by_name || !p.short.is_empty() {
                    let found = if c.unsorted && i == 0 { "let mut sorted = " } else if c.unsorted && i + 1 < reads.len() { "sorted &= " } else { "" };
                    line!(self, "        {found}cx.named_for_complex(\"{}\", \"{}\", num0, &mut num);", p.name, p.short);
                } else if i > 0 {
                    line!(self, "        num = cx.data.next_for_complex(num);");
                }
                if !p.nocheck {
                    let check = p.check.clone().unwrap_or_else(|| p.name.to_lowercase());
                    line!(self, "        if !cx.check_nb_params(num, {}, \"{check}\") {{\n            return;\n        }}", p.params.len());
                }
                self.read_params(k, &p.params);
                if c.unsorted && i + 1 < reads.len() {
                    line!(self, "        if !sorted {{\n            num = 0;\n        }}");
                }
            }
        }
        line!(self, "    }}");
    }

    /// The expression that reads one value of type `ty`.
    fn read_value(&self, ty: &str, msg: &str, item: &str, a: &Attr) -> String {
        let flag = |f: &str| a.flags.iter().any(|x| x == f);
        if let Some(i) = ty.strip_prefix("[[") {
            let (how, i) = match i.strip_suffix("]..]") {
                Some(i) => ("read_rows", i),
                None => ("read_grid", i.trim_end_matches("]]")),
            };
            let v = self.read_value(i, item, item, &Attr::default());
            let part = a.flags.iter().find_map(|f| f.strip_prefix("part=")).unwrap_or(msg);
            return format!("cx.{how}(num, @, \"{msg}\", \"{part}\", |cx, num, i| {})", v.replace('@', "i"));
        }
        if let Some(i) = ty.strip_prefix('[') {
            let v = self.read_value(i.trim_end_matches(']'), item, item, &Attr::default());
            let how = if flag("sublist") { "read_sublist" } else if flag("points") { "read_points" } else { "read_list" };
            return format!("cx.{how}(num, @, \"{msg}\", |cx, num, i| {})", v.replace('@', "i"));
        }
        match ty {
            "str" => format!("cx.read_string(num, @, \"{msg}\")"),
            "int" => format!("cx.read_integer(num, @, \"{msg}\")"),
            "real" => format!("cx.read_real(num, @, \"{msg}\")"),
            "bool" => format!("cx.read_boolean(num, @, \"{msg}\")"),
            "logical" => format!("cx.read_logical(num, @, \"{msg}\")"),
            "any" => format!("cx.read_any_entity(num, @, \"{msg}\")"),
            "member" => format!("cx.read_measure(num, @, \"{msg}\")"),
            _ if self.is_select(ty) => format!("cx.read_select::<{}>(num, @, \"{msg}\")", self.path(ty)),
            _ if self.is_enum(ty) => {
                let no = a.flags.iter().find_map(|f| f.strip_prefix("no=")).unwrap_or("@");
                let how = if a.read_optional { "read_optional_enum" } else { "read_enum" };
                format!("cx.{how}::<{}>(num, @, {no}, \"{msg}\", {})", self.path(ty), flag("enum2"))
            }
            _ => format!("cx.read_entity::<{}>(num, @, \"{msg}\")", self.path(ty)),
        }
    }

    fn read_params(&mut self, k: usize, params: &[Param]) {
        for (i, p) in params.iter().enumerate() {
            let i = (i + 1).to_string();
            let (name, a) = match p {
                Param::Field(n, a) => (n, a),
                Param::Derived(n) => {
                    line!(self, "        cx.check_derived(num, {i}, \"{n}\");");
                    continue;
                }
                Param::WriteOnly(_) => continue,
            };
            if let Some(h) = a.flags.iter().find_map(|f| f.strip_prefix("fill=")) {
                let msg = a.msg.as_deref().unwrap_or(name);
                line!(self, "        special::fill_{h}(self, cx, num, {i}, \"{msg}\");");
                continue;
            }
            let ty = field(self.t, k, name).unwrap_or_else(|| panic!("{name}")).1.clone();
            let msg = a.msg.clone().unwrap_or_else(|| name.trim_end_matches('_').to_string());
            let inner = ty.trim_matches(|c| "[].".contains(c));
            let item = a.item.clone().unwrap_or_else(|| match inner.split_once('_') {
                Some((_, class)) if self.ids.contains_key(inner) => snake(class),
                _ => msg.clone(),
            });
            let hook = a.flags.iter().find_map(|f| f.strip_prefix("read="));
            let source = a.flags.iter().find_map(|f| f.strip_prefix("as="));
            let mut v = match (hook, source) {
                (Some(h), _) => format!("special::read_{h}(cx, num, @, \"{msg}\")"),
                (_, Some(s)) => {
                    let into = if self.is_select(&ty) { ".into()" } else { ".map(Into::into)" };
                    format!("cx.read_entity::<{}>(num, @, \"{msg}\"){into}", self.path(s))
                }
                _ => self.read_value(&ty, &msg, &item, a),
            };
            // `@` stands for the number of the parameter.
            v = v.replace('@', &i);
            let strict = a.flags.iter().any(|f| f == "strict");
            let is_option = self.is_plain(&ty) && field(self.t, k, name).unwrap().2.read_optional;
            let v = if is_option && !(self.is_enum(&ty) && a.read_optional) { format!("Some({v})") } else { v };
            let set = if strict {
                format!("let fails = cx.check.nb_fails();\n        self.{name} = {v};\n        if cx.check.nb_fails() > fails {{\n            return;\n        }}")
            } else {
                format!("self.{name} = {v};")
            };
            if a.read_optional {
                line!(self, "        if cx.data.is_param_defined(num, {i}) {{\n        {set}\n        }}");
            } else {
                line!(self, "        {set}");
            }
        }
    }

    fn write(&mut self, k: usize, c: &Class) {
        line!(self, "    fn write_step(&self, w: &mut StepWriter) -> Result<()> {{");
        if let Some(f) = self.custom(c, "write") {
            line!(self, "        {f}(self, w)\n    }}");
            return;
        }
        if c.parts.is_empty() {
            if !c.write_nothing {
                let params = self.params(k);
                self.write_params(k, &params);
            }
        } else {
            for p in c.parts.iter().filter(|p| p.writes) {
                line!(self, "        w.start_entity(\"{}\")?;", p.name);
                self.write_params(k, &p.params);
            }
        }
        line!(self, "        Ok(())\n    }}");
    }

    /// The statement that sends the value `x` (a place, not a reference) of type `ty`.
    fn send(&self, ty: &str, x: &str, a: &Attr) -> String {
        let flag = |f: &str| a.flags.iter().any(|x| x == f);
        if let Some(i) = ty.strip_prefix("[[") {
            let ragged = i.ends_with("]..]");
            let item = self.send(i.trim_end_matches(|c| "].".contains(c)), "*x", &Attr::default());
            let line = if flag("flat") { "" } else { "w.new_line(false); " };
            let join = if ragged || flag("nl") || flag("flat") { "" } else { " w.join_last();" };
            let rows = if ragged { format!("&{x}") } else { format!("{x}.rows()") };
            return format!(
                "w.open_sub(); for row in {rows} {{ {line}w.open_sub(); for x in row {{ {item}{join} }} w.close_sub(); }} w.close_sub();"
            );
        }
        if let Some(i) = ty.strip_prefix('[') {
            let i = i.trim_end_matches(']');
            let item = self.send(i, "*x", &Attr::default());
            let skip = if flag("skipnull") { " if x.to_any().is_none() { continue; }" } else { "" };
            return format!("w.open_sub(); for x in &{x} {{{skip} {item} }} w.close_sub();");
        }
        match ty {
            "str" => format!("w.send_text(&{x});"),
            "int" => format!("w.send_integer({x});"),
            "real" => format!("w.send_real({x});"),
            // `Send` of a truth value is that of a number.
            "bool" if flag("asint") => format!("w.send_integer({x}.into());"),
            "bool" => format!("w.send_boolean({x});"),
            "logical" => format!("w.send_logical({x});"),
            "coords" => format!("w.send_coords(&{x});"),
            _ if self.is_enum(ty) => format!("w.send_enum({}.text());", if x.starts_with('*') { format!("({x})") } else { x.into() }),
            _ => format!("w.send_handle(({x}).to_any());"),
        }
    }

    fn write_params(&mut self, k: usize, params: &[Param]) {
        for p in params {
            let (name, a) = match p {
                Param::Field(n, a) => (n, a.clone()),
                Param::WriteOnly(n) => (n, Attr::default()),
                Param::Derived(_) => {
                    line!(self, "        w.send_derived();");
                    continue;
                }
            };
            let (_, ty, decl) = field(self.t, k, name).unwrap();
            if let Some(h) = a.flags.iter().find_map(|f| f.strip_prefix("write=")) {
                line!(self, "        special::write_{h}(&self.{name}, w);");
                continue;
            }
            let is_option = self.is_plain(ty) && decl.read_optional;
            if is_option {
                let s = self.send(ty, if ty.starts_with('[') { "(*x)" } else { "*x" }, &a);
                line!(self, "        match &self.{name} {{\n            Some(x) => {{ {s} }}\n            None => w.send_undef(),\n        }}");
            } else if a.write_optional {
                let s = self.send(ty, &format!("self.{name}"), &a);
                let some = if ty == "str" { format!("self.{name}.is_some()") } else { format!("self.{name}.to_any().is_some()") };
                line!(self, "        if {some} {{ {s} }} else {{ w.send_undef(); }}");
            } else {
                let s = self.send(ty, &format!("self.{name}"), &a);
                line!(self, "        {s}");
            }
        }
    }

    fn share(&mut self, k: usize, c: &Class) {
        if let Some(f) = self.custom(c, "share") {
            line!(self, "    fn fill_shared(&self, list: &mut Vec<Ref<Any>>) {{\n        {f}(self, list);\n    }}");
            return;
        }
        let names: Vec<String> = c.share.clone().unwrap_or_else(|| {
            let mut params = Vec::new();
            if c.params.is_none() && !c.parts.is_empty() {
                params.extend(c.parts.iter().filter(|p| p.writes).flat_map(|p| p.params.clone()));
            } else {
                params = self.params(k);
            }
            params.into_iter().filter_map(|p| if let Param::Field(n, _) = p { Some(n) } else { None }).collect()
        });
        let shared: Vec<&String> =
            names.iter().filter(|n| self.is_shared(&field(self.t, k, n).unwrap_or_else(|| panic!("{}: {n}", c.name)).1)).collect();
        if shared.is_empty() {
            return;
        }
        line!(self, "    fn fill_shared(&self, list: &mut Vec<Ref<Any>>) {{");
        for n in shared {
            line!(self, "        self.{n}.share(list);");
        }
        line!(self, "    }}");
    }

    fn lists(mut self) -> String {
        let t = self.t;
        line!(self, "/// Every class, by its number.\npub(crate) static CLASSES: [ClassInfo; {}] = [", t.classes.len());
        for c in &t.classes {
            let base = c.base.as_ref().map_or("None".to_string(), |b| format!("Some(ClassId({}))", self.ids[b.as_str()]));
            let read = !c.step.is_empty() || !c.alias.is_empty() || !c.complex.is_empty();
            let make = if read { format!("Some(|| Box::<{}>::default())", self.path(&c.name)) } else { "None".into() };
            line!(
                self,
                "    ClassInfo {{ name: \"{}\", base: {base}, step_type: \"{}\", complex: {}, written: {}, make: {make} }},",
                c.name,
                c.step.first().map_or("?", String::as_str),
                !c.complex.is_empty() && !c.parts.is_empty() && !c.not_complex,
                read || c.write_nothing
            );
        }
        line!(self, "];");
        let (mut names, mut shorts, mut complex) = (Vec::new(), Vec::new(), Vec::new());
        for (i, c) in t.classes.iter().enumerate() {
            for n in std::iter::once(&c.step).chain(&c.alias).filter(|n| !n.is_empty()) {
                names.push((n[0].clone(), i));
                shorts.extend(n[1..].iter().map(|s| (s.clone(), n[0].clone())));
            }
            complex.extend(c.complex.iter().map(|x| (x.clone(), i)));
        }
        shorts.extend(t.names.iter().map(|(l, s)| (s.clone(), l.clone())));
        names.sort();
        shorts.sort();
        complex.sort();
        line!(self, "/// The names of the classes in a file, in order.\npub(crate) static NAMES: [(&str, ClassId); {}] = [", names.len());
        for (n, i) in names {
            line!(self, "    (\"{n}\", ClassId({i})),");
        }
        line!(self, "];\n/// The short names, in order, and the long ones.\npub(crate) static SHORT_NAMES: [(&str, &str); {}] = [", shorts.len());
        for (s, n) in shorts {
            line!(self, "    (\"{s}\", \"{n}\"),");
        }
        line!(self, "];\n/// The records of several types, each with its types in order.\npub(crate) static COMPLEX: [(&[&str], ClassId); {}] = [", complex.len());
        for (x, i) in complex {
            line!(self, "    (&{x:?}, ClassId({i})),");
        }
        line!(self, "];");
        self.out
    }
}
