//! MINIFY: the emitted TypeScript without comments and spare whitespace (oxc's parser and
//! code generator), so more of a script fits one `MCP.ExecuteTypeScript` call.
//!
//! Fusion type-checks every script with the full `@adsk/fusion` declarations (a type error
//! is a compile failure, and a `const enum` member must stay spelled in full), so nothing is
//! renamed and no type is stripped: only the layout changes. The leading `//` lines (the
//! export's mark, the run order the runner reads) are kept verbatim. Deterministic; a script
//! that does not parse is left as it is.

use oxc_allocator::Allocator;
use oxc_codegen::{Codegen, CodegenOptions};
use oxc_parser::Parser;
use oxc_span::SourceType;

/// `script` minified (see the module docs).
pub fn minify(script: &str) -> String {
    let mut head = String::new();
    let mut rest = script;
    while rest.starts_with("//") {
        let end = rest.find('\n').map_or(rest.len(), |i| i + 1);
        head.push_str(&rest[..end]);
        rest = &rest[end..];
    }
    let alloc = Allocator::default();
    let parsed = Parser::new(&alloc, rest, SourceType::ts().with_script(true)).parse();
    if parsed.fatal_error || parsed.diagnostics.has_errors() {
        return script.to_string();
    }
    let code = Codegen::new()
        .with_options(CodegenOptions {
            single_quote: true,
            ..CodegenOptions::minify()
        })
        .build(&parsed.program)
        .code;
    if !head.is_empty() && !head.ends_with('\n') {
        head.push('\n');
    }
    head.push_str(&code);
    if !head.ends_with('\n') {
        head.push('\n');
    }
    head
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_goes_types_and_the_header_stay() {
        let s = "// datum export x 1\n//   PART a: x.a.fusion.ts\ntype D = import('@adsk/fusion').adsk.fusion.Design;\n// a comment\nfunction run() {\n  const d = adsk.core.Application.get().activeProduct as D;\n  const v: number[] = [1, 2];\n  adsk.result = JSON.stringify({ v, op: adsk.fusion.FeatureOperations.JoinFeatureOperation });\n}\n\nrun();\n";
        let m = minify(s);
        assert!(
            m.starts_with("// datum export x 1\n//   PART a: x.a.fusion.ts\n"),
            "{m}"
        );
        assert!(m.contains("as D"), "{m}");
        assert!(m.contains("number[]"), "{m}");
        assert!(
            m.contains("adsk.fusion.FeatureOperations.JoinFeatureOperation"),
            "{m}"
        );
        assert!(m.contains("adsk.result="), "{m}");
        assert!(!m.contains("a comment"), "{m}");
        assert!(m.len() < s.len() * 9 / 10, "{m}");
        assert_eq!(minify(&m), m);
    }

    #[test]
    fn template_data_is_kept_and_a_broken_script_is_left_alone() {
        let s = "function f(): string { return `\n  1,2|AAA=\n  B`; }\n";
        assert!(minify(s).contains("`\n  1,2|AAA=\n  B`"));
        let bad = "function (\n";
        assert_eq!(minify(bad), bad);
    }
}
