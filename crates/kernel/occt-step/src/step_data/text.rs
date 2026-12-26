// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `StepData_StepReaderData::cleanText`, `StepData_StepWriter::CleanTextForSend` and the part of `Resource_Unicode` and
//! `TCollection_ExtendedString` they stand on: the strings of a file and what they mean.

use super::code_pages::CODE_PAGES;
use crate::interface::Check;

/// `Resource_FormatType`: how the strings of a file are encoded, beside the directives of the norm. The Asian encodings
/// of two bytes (SJIS, EUC, GB, GBK, Big5) and the locale of the system are not ported.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(non_camel_case_types)]
pub enum CodePage {
    /// Every byte a character, and no directive read.
    NoConversion,
    #[default]
    Utf8,
    Cp1250,
    Cp1251,
    Cp1252,
    Cp1253,
    Cp1254,
    Cp1255,
    Cp1256,
    Cp1257,
    Cp1258,
    Iso8859_1,
    Iso8859_2,
    Iso8859_3,
    Iso8859_4,
    Iso8859_5,
    Iso8859_6,
    Iso8859_7,
    Iso8859_8,
    Iso8859_9,
    Cp850,
}

/// `Resource_Unicode::ConvertFormatToUnicode`.
fn to_unicode(page: CodePage, text: &[u8], out: &mut Vec<u16>) {
    match page {
        CodePage::NoConversion => out.extend(text.iter().map(|&b| u16::from(b))),
        CodePage::Utf8 => utf8_to_unicode(text, out),
        _ => {
            let upper = &CODE_PAGES[page as usize - CodePage::Cp1250 as usize];
            out.extend(text.iter().map(|&b| {
                let c = if b & 0x80 != 0 { upper[usize::from(b & 0x7f)] } else { u16::from(b) };
                if c == 0 {
                    u16::from(b'?')
                } else {
                    c
                }
            }));
        }
    }
}

/// `TCollection_ExtendedString(text, true)`: bytes that are no UTF-8 are taken as OCCT takes them, either as some other
/// character or, if that has no number in Unicode, the whole text byte by byte.
fn utf8_to_unicode(text: &[u8], out: &mut Vec<u16>) {
    if let Ok(s) = std::str::from_utf8(text) {
        out.extend(s.encode_utf16());
        return;
    }
    const OFFSETS: [u32; 6] = [0, 0x3080, 0xE2080, 0x03C8_2080, 0xFA08_2080, 0x8208_2080];
    let start = out.len();
    let mut i = 0;
    while i < text.len() {
        occt_parallel::tick();
        let more = match text[i] {
            0..=0xBF => 0,
            0xC0..=0xDF => 1,
            0xE0..=0xEF => 2,
            0xF0..=0xF7 => 3,
            0xF8..=0xFB => 4,
            _ => 5,
        };
        let mut c = 0u32;
        for k in 0..=more {
            c = c.wrapping_shl(6).wrapping_add(text.get(i + k).copied().unwrap_or(0).into());
        }
        i += more + 1;
        c = c.wrapping_sub(OFFSETS[more]);
        if c == 0 {
            break;
        }
        if c > 0x10_FFFF {
            out.truncate(start);
            out.extend(text.iter().map(|&b| u16::from(b)));
            return;
        }
        push_utf16(c, out);
    }
}

/// `NCollection_UtfIterator::GetUtf16`: half of a pair, or a number beyond Unicode, is left out.
fn push_utf16(c: u32, out: &mut Vec<u16>) {
    if let Some(c) = char::from_u32(c) {
        out.extend_from_slice(c.encode_utf16(&mut [0; 2]));
    }
}

fn hex(c: u16) -> u16 {
    char::from_u32(c.into()).and_then(|c| c.to_digit(16)).unwrap_or(0) as u16
}

/// What the text of a file means: without its quotes, doubled quotes and line breaks, the directives (`\X2\00E4\X0\`,
/// `\S\`, `\N\`) replaced by their characters.
pub(crate) fn clean_text(text: &[u8], page: CodePage, check: &mut Check) -> Box<str> {
    let Some(inner) = text.get(1..).filter(|t| t.len() > 1) else {
        return Box::default();
    };
    // Nearly every string: nothing in it to replace.
    let inside = &inner[..inner.len() - 1];
    if page == CodePage::Utf8 && !inside.iter().any(|b| matches!(b, b'\\' | b'\'' | b'\n' | b'\r' | 0)) {
        if let Ok(s) = std::str::from_utf8(inside) {
            return s.into();
        }
    }
    let mut s = Vec::with_capacity(inner.len());
    to_unicode(page, inner, &mut s);
    s.pop();
    let (quote, slash) = (u16::from(b'\''), u16::from(b'\\'));
    let is = |i: usize, c: u8| s.get(i) == Some(&u16::from(c));
    let mut out: Vec<u16> = Vec::with_capacity(s.len());
    let mut local = CodePage::Iso8859_1;
    let mut i = 0;
    while i < s.len() {
        occt_parallel::tick();
        let c = s[i];
        let left = s.len() - i;
        if c == slash && left >= 4 {
            let mut new: Vec<u16> = Vec::new();
            let mut end = None;
            if is(i + 1, b'P') && is(i + 3, b'\\') {
                let id = (s[i + 2] & 255) as u8;
                match id.to_ascii_uppercase() {
                    b'A' => local = CodePage::Iso8859_1,
                    b'B' => local = CodePage::Iso8859_2,
                    b'C' => local = CodePage::Iso8859_3,
                    b'D' => local = CodePage::Iso8859_4,
                    b'E' => local = CodePage::Iso8859_5,
                    b'F' => local = CodePage::Iso8859_6,
                    b'G' => local = CodePage::Iso8859_7,
                    b'H' => local = CodePage::Iso8859_8,
                    b'I' => local = CodePage::Iso8859_9,
                    _ => check.add_warning("String control directive \\P*\\ with an unsupported symbol in place of *"),
                }
                end = Some(i + 4);
            } else if is(i + 1, b'S') && is(i + 2, b'\\') {
                to_unicode(local, &[(s[i + 3] | 0x80) as u8], &mut new);
                end = Some(i + 4);
            } else if is(i + 1, b'X') && left >= 5 && is(i + 2, b'\\') {
                new.push(hex(s[i + 3]) << 4 | hex(s[i + 4]));
                end = Some(i + 5);
            } else if is(i + 1, b'X') && is(i + 3, b'\\') {
                let close = (i..s.len()).find(|&k| k + 3 < s.len() && s[k] == slash && is(k + 1, b'X') && is(k + 2, b'0') && is(k + 3, b'\\'));
                let digits = s.get(i + 4..close.unwrap_or(s.len())).unwrap_or(&[]);
                let after = s.len() - (i + 4);
                if is(i + 2, b'2') && after > 3 {
                    let step = if digits.len() % 4 == 0 { 4 } else { 3 };
                    if digits.len() % step != 0 {
                        new.push(u16::from(b'?'));
                        check.add_warning("String control directive \\X2\\ is followed by number of digits not multiple of 4");
                    } else {
                        new.extend(digits.chunks(step).map(|d| d.iter().fold(0, |n, &x| n << 4 | hex(x))));
                    }
                } else if is(i + 2, b'4') && after > 7 {
                    if digits.len() % 8 != 0 {
                        new.push(u16::from(b'?'));
                        check.add_warning("String control directive \\X4\\ is followed by number of digits not multiple of 8");
                    } else {
                        for d in digits.chunks(8) {
                            push_utf16(d.iter().fold(0, |n, &x| n << 4 | u32::from(hex(x))), &mut new);
                        }
                    }
                }
                end = Some(close.map_or(s.len(), |k| k + 4));
            }
            if let Some(end) = end {
                if page == CodePage::NoConversion {
                    out.extend_from_slice(&s[i..end]);
                } else {
                    // A character 0 ends a string of C.
                    out.extend(new.into_iter().filter(|&c| c != 0));
                }
                i = end;
                continue;
            }
        }
        if left >= 2 {
            if s[i + 1] == c && (c == quote || c == slash) {
                out.push(c);
                i += 2;
                continue;
            }
            if c == slash && left >= 3 && is(i + 2, b'\\') {
                let sign = if is(i + 1, b'N') { b'\n' } else if is(i + 1, b'T') { b'\t' } else { 0 };
                if sign != 0 {
                    out.push(sign.into());
                    i += 3;
                    continue;
                }
            }
        }
        if c != u16::from(b'\n') && c != u16::from(b'\r') {
            out.push(c);
        }
        i += 1;
    }
    // Half of a pair of surrogates is left out.
    char::decode_utf16(out).filter_map(std::result::Result::ok).collect::<String>().into()
}

/// Doubles quotes and backslashes and turns line breaks and tabs into directives. Directives that are in the text stay.
pub(crate) fn clean_text_for_send(text: &[u8], out: &mut Vec<u8>) {
    let is = |i: usize, c: u8| text.get(i) == Some(&c);
    let mut i = 0;
    while i < text.len() {
        occt_parallel::tick();
        let mut directive = 0;
        if text[i] == b'\\' {
            if is(i + 1, b'X') && is(i + 3, b'\\') {
                if matches!(text[i + 2], b'2' | b'4' | b'0') {
                    directive = 4;
                    if text[i + 2] != b'0' {
                        if let Some(k) = text[i + 4..].windows(4).position(|w| w == b"\\X0\\") {
                            directive = 4 + k + 4;
                        }
                    }
                }
            } else if is(i + 1, b'X') && is(i + 4, b'\\') {
                if text[i + 2].is_ascii_hexdigit() && text[i + 3].is_ascii_hexdigit() {
                    directive = 5;
                }
            } else if is(i + 2, b'\\') {
                if matches!(text[i + 1], b'S' | b'N' | b'T') {
                    directive = 3;
                }
            } else if is(i + 1, b'P') && is(i + 3, b'\\') && text[i + 2].is_ascii_alphabetic() {
                directive = 4;
            }
        }
        if directive > 0 {
            out.extend_from_slice(&text[i..i + directive]);
            i += directive;
            continue;
        }
        match text[i] {
            b'\'' => out.extend_from_slice(b"''"),
            b'\\' => out.extend_from_slice(b"\\\\"),
            b'\n' => out.extend_from_slice(b"\\N\\"),
            b'\t' => out.extend_from_slice(b"\\T\\"),
            c => out.push(c),
        }
        i += 1;
    }
}
