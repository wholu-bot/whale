//! Directory sweep: list the regular files in a directory whose names
//! match a wildcard pattern. Results come back sorted by path; a
//! missing/unreadable directory yields an empty list rather than an
//! error. Subdirectories are not entered and directory entries
//! themselves are not returned.

use std::collections::HashSet;
use std::path::{Path, PathBuf};

/// fnmatch-style pattern matching for names:
/// - `*` any run of characters (including empty)
/// - `?` any single character
/// - `[abc]` one character from the set; `[a-z]` ranges; `[!abc]` negates
/// - `\x` literal `x` (escapes the next character anywhere)
///
/// A `]` immediately after `[` or `[!` is a literal member, `-` between
/// two characters is a range (literal at the ends), and an unterminated
/// `[` matches a literal `[`. Matching is memoized, so pathological
/// patterns like `*a*a*b` stay fast on long strings.
pub fn wildcard_match(pattern: &str, text: &str) -> bool {
    let pattern_chars: Vec<char> = pattern.chars().collect();
    let text_chars: Vec<char> = text.chars().collect();
    let mut memo: HashSet<(usize, usize)> = HashSet::new();
    match_at(&pattern_chars, 0, &text_chars, 0, &mut memo)
}

fn match_at(
    pattern: &[char],
    mut p: usize,
    text: &[char],
    mut t: usize,
    memo: &mut HashSet<(usize, usize)>,
) -> bool {
    // Iterative spine with recursion only at '*': the positions after a
    // star are retried for every text offset, memoized on failure.
    loop {
        if p >= pattern.len() {
            return t >= text.len();
        }
        match pattern[p] {
            '*' => {
                // Collapse runs of stars.
                while p < pattern.len() && pattern[p] == '*' {
                    p += 1;
                }
                if p >= pattern.len() {
                    return true;
                }
                for rest in t..=text.len() {
                    if memo.contains(&(p, rest)) {
                        continue;
                    }
                    if match_at(pattern, p, text, rest, memo) {
                        return true;
                    }
                    memo.insert((p, rest));
                }
                return false;
            }
            '?' => {
                if t >= text.len() {
                    return false;
                }
                p += 1;
                t += 1;
            }
            '\\' => {
                if p + 1 >= pattern.len() {
                    // Trailing backslash matches a literal backslash.
                    if t < text.len() && text[t] == '\\' {
                        p += 1;
                        t += 1;
                        continue;
                    }
                    return false;
                }
                if t >= text.len() || text[t] != pattern[p + 1] {
                    return false;
                }
                p += 2;
                t += 1;
            }
            '[' => {
                if t >= text.len() {
                    return false;
                }
                let Some((matched, next)) = match_class(pattern, p, text[t]) else {
                    // Unterminated '[' is a literal '['.
                    if text[t] != '[' {
                        return false;
                    }
                    p += 1;
                    t += 1;
                    continue;
                };
                if !matched {
                    return false;
                }
                p = next;
                t += 1;
            }
            literal => {
                if t >= text.len() || text[t] != literal {
                    return false;
                }
                p += 1;
                t += 1;
            }
        }
    }
}

/// Evaluates a `[...]` class starting at `pattern[start] == '['` against
/// one character. Returns `(matched, index_after_class)`, or `None` when
/// the class is unterminated.
fn match_class(pattern: &[char], start: usize, ch: char) -> Option<(bool, usize)> {
    let mut i = start + 1;
    let negate = i < pattern.len() && pattern[i] == '!';
    if negate {
        i += 1;
    }
    let mut matched = false;
    let mut first = true;
    while i < pattern.len() {
        // ']' as the very first member is a literal.
        if pattern[i] == ']' && !first {
            return Some((matched != negate, i + 1));
        }
        first = false;
        let lo = pattern[i];
        // Range only when '-' is followed by a non-']' character.
        if i + 2 < pattern.len() && pattern[i + 1] == '-' && pattern[i + 2] != ']' {
            let hi = pattern[i + 2];
            if lo <= ch && ch <= hi {
                matched = true;
            }
            i += 3;
        } else {
            if lo == ch {
                matched = true;
            }
            i += 1;
        }
    }
    None
}

/// Lists the regular files directly inside `directory` whose names
/// match `pattern`, sorted by path. A missing/unreadable directory
/// yields an empty list.
pub fn glob(directory: &Path, pattern: &str) -> Vec<PathBuf> {
    let mut matches = Vec::new();
    let Ok(entries) = std::fs::read_dir(directory) else {
        return matches;
    };
    for entry in entries.flatten() {
        let Ok(file_type) = entry.file_type() else {
            continue;
        };
        if !file_type.is_file() {
            continue;
        }
        let path = entry.path();
        let name = path
            .file_name()
            .map(|name| name.to_string_lossy().into_owned())
            .unwrap_or_default();
        if wildcard_match(pattern, &name) {
            matches.push(path);
        }
    }
    matches.sort();
    matches
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wildcard_basics() {
        assert!(wildcard_match("*.rs", "lib.rs"));
        assert!(wildcard_match("*.rs", ".rs"));
        assert!(!wildcard_match("*.rs", "lib.cpp"));
        assert!(wildcard_match("a?c", "abc"));
        assert!(!wildcard_match("a?c", "ac"));
        assert!(wildcard_match("*a*a*b", "aaab"));
        assert!(!wildcard_match("*a*a*b", "aaa"));
        assert!(wildcard_match("", ""));
        assert!(!wildcard_match("", "x"));
        assert!(wildcard_match("*", "anything"));
    }

    #[test]
    fn wildcard_classes_and_escapes() {
        assert!(wildcard_match("[abc]x", "bx"));
        assert!(!wildcard_match("[abc]x", "dx"));
        assert!(wildcard_match("[a-z]", "q"));
        assert!(!wildcard_match("[a-z]", "Q"));
        assert!(wildcard_match("[!a-z]", "Q"));
        assert!(wildcard_match("[]]", "]"));
        assert!(wildcard_match("[!]]", "a"));
        assert!(!wildcard_match("[!]]", "]"));
        assert!(wildcard_match("[-a]", "-"));
        assert!(wildcard_match("[a-]", "-"));
        assert!(wildcard_match("[", "["));
        assert!(!wildcard_match("[", "a"));
        assert!(wildcard_match(r"\*", "*"));
        assert!(!wildcard_match(r"\*", "x"));
        assert!(wildcard_match(r"a\]b", "a]b"));
    }

    #[test]
    fn glob_lists_matching_regular_files_sorted() {
        let dir = std::env::temp_dir().join("whale_sweep_test_fixture");
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("fixture dir");
        std::fs::write(dir.join("b.rs"), b"").expect("write b");
        std::fs::write(dir.join("a.rs"), b"").expect("write a");
        std::fs::write(dir.join("c.cpp"), b"").expect("write c");
        std::fs::create_dir_all(dir.join("sub.rs")).expect("subdir");

        let found = glob(&dir, "*.rs");
        let names: Vec<String> = found
            .iter()
            .map(|p| p.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert_eq!(names, vec!["a.rs".to_string(), "b.rs".to_string()]);

        let _ = std::fs::remove_dir_all(&dir);
        assert!(glob(&dir, "*").is_empty());
    }
}
