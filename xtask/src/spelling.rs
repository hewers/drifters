//! Spelling, in American English, checked against a dictionary.
//!
//! Every word in every file git knows of must be in aspell's `en_US`
//! dictionary, which is SCOWL's American word list, or in `spelling.txt`.
//! That takes in prose, comments, messages and identifiers alike, an
//! identifier being split into its words at underscores, digits and changes of
//! case. A British, Canadian or Australian spelling is not in the American
//! dictionary, so it fails as a typo does, and no list of them is kept
//! anywhere: the dictionary decides.
//!
//! `spelling.txt` holds what is right here though the dictionary does not know
//! it: names, domain terms, abbreviations, keywords, and the identifiers of
//! file formats and APIs this repository reads but does not name. An entry
//! matches without regard to case, and is either a word or a whole identifier,
//! such as `elapsedRealtimeNanos`, so that a name from outside is accepted
//! without accepting its words everywhere. The list is checked too: an entry
//! the American dictionary already knows is refused as redundant, and so is
//! one that the British, Canadian or Australian dictionary knows and the
//! American does not, so the list cannot let a spelling from those in.
//!
//! `cargo xtask spelling` prints each unknown word with aspell's suggestions
//! and where it appears, and fails if there is one. `--list` prints the
//! unknown words alone, for review. It needs `aspell` and its English
//! dictionaries: `apt-get install aspell aspell-en`.
//!
//! Not read: URLs and email addresses, hexadecimal and `#` colors, a backslash
//! and the letter after it (an escape such as `\n`, or in Markdown a LaTeX
//! command), letters from outside the Latin alphabet, which in this repository
//! are math, words shorter than four letters, which are almost all
//! abbreviations, the protobuf bindings `cargo xtask proto` generates from
//! schemas that are read, and anything between `spellchecker:off` and
//! `spellchecker:on`, which is for text that has to quote another spelling: a
//! published title, or a changelog's record of an old name. What no dictionary
//! can check is phrasing.

use std::collections::{BTreeMap, BTreeSet};
use std::error::Error;
use std::fs;
use std::io::Write;
use std::process::{Command, Stdio};

use crate::repo_root;

/// The words that are right here though the dictionary does not know them.
const WORDS: &str = "spelling.txt";

/// The dictionary: `en_US` alone, without the variant lists that widen it, is
/// the strictest American list aspell has.
const DICTIONARY: &str = "en_US";

/// The other English dictionaries, which `spelling.txt` may not borrow from.
const OTHER_ENGLISH: &[&str] = &["en_GB-ise", "en_GB-ize", "en_CA", "en_AU"];

/// Shorter words are almost all abbreviations, and no British spelling is one.
const SHORTEST: usize = 4;

/// Files never read: generated from files that are, or not text.
const SKIPPED_FILES: &[&str] = &["crates/drifters-proto/src/generated.rs", WORDS];
const SKIPPED_DIRS: &[&str] = &["datasets/"];
const SKIPPED_SUFFIXES: &[&str] = &[
    ".lock", ".svg", ".png", ".jpg", ".pdf", ".npy", ".gz", ".bin", ".ico", ".zip",
];

pub fn run(flags: &[String]) -> Result<(), Box<dyn Error>> {
    let list = flags.iter().any(|f| f == "--list");
    let root = repo_root();
    let entries = entries(&fs::read_to_string(root.join(WORDS))?);
    let known: BTreeSet<String> = entries.iter().map(|e| e.to_lowercase()).collect();

    let mut found: BTreeMap<String, Vec<(String, usize)>> = BTreeMap::new();
    let mut used = BTreeSet::new();
    for path in tracked_files()? {
        if skipped(&path) {
            continue;
        }
        let Ok(text) = fs::read_to_string(root.join(&path)) else {
            continue; // not UTF-8, so not text
        };
        let markdown = path.ends_with(".md");
        for (number, line) in checked_text(&text).lines().enumerate() {
            for word in words(line, markdown, &known, &mut used) {
                found
                    .entry(word)
                    .or_default()
                    .push((path.clone(), number + 1));
            }
        }
    }

    let words: Vec<&str> = found.keys().map(String::as_str).collect();
    let unknown: Vec<(&str, Vec<String>)> = words
        .iter()
        .zip(aspell(DICTIONARY, &words)?)
        .filter_map(|(word, verdict)| verdict.map(|suggestions| (*word, suggestions)))
        .collect();
    if list {
        for (word, _) in &unknown {
            println!("{word}");
        }
        return Ok(());
    }
    for (word, suggestions) in &unknown {
        let places = &found[*word];
        let hint = if suggestions.is_empty() {
            String::new()
        } else {
            format!("  (did you mean {}?)", suggestions.join(", "))
        };
        println!("{word}{hint}");
        for (path, line) in places.iter().take(5) {
            println!("    {path}:{line}");
        }
        if places.len() > 5 {
            println!("    and {} more", places.len() - 5);
        }
    }

    let refused = refused_entries(&entries, &used)?;
    for (entry, why) in &refused {
        println!("{WORDS}: {entry}: {why}");
    }

    if unknown.is_empty() && refused.is_empty() {
        println!("every word is in the {DICTIONARY} dictionary or {WORDS}");
        return Ok(());
    }
    let mut problems = Vec::new();
    if !unknown.is_empty() {
        problems.push(format!(
            "{} word(s) are in neither the {DICTIONARY} dictionary nor {WORDS}: correct \
             each, or if it is right here, add it to {WORDS}",
            unknown.len()
        ));
    }
    if !refused.is_empty() {
        problems.push(format!("{} entry(s) in {WORDS} are refused", refused.len()));
    }
    Err(problems.join("; ").into())
}

/// The entries of `spelling.txt`. A `#` starts a comment.
fn entries(text: &str) -> Vec<String> {
    text.lines()
        .map(|line| line.split('#').next().unwrap_or("").trim())
        .filter(|entry| !entry.is_empty())
        .map(str::to_owned)
        .collect()
}

/// The entries of `spelling.txt` that may not be there, and why: one no file
/// has, one the American dictionary knows already, or one another English
/// dictionary knows and the American does not.
fn refused_entries(
    entries: &[String],
    used: &BTreeSet<String>,
) -> Result<Vec<(String, String)>, Box<dyn Error>> {
    let lowercase: Vec<String> = entries.iter().map(|e| e.to_lowercase()).collect();
    let lowercase: Vec<&str> = lowercase.iter().map(String::as_str).collect();
    let verdicts = aspell(DICTIONARY, &lowercase)?;
    let mut others = Vec::new();
    for dictionary in OTHER_ENGLISH {
        others.push((dictionary, aspell(dictionary, &lowercase)?));
    }
    let mut refused = Vec::new();
    for (i, entry) in entries.iter().enumerate() {
        if !used.contains(lowercase[i]) {
            refused.push((entry.clone(), "no file has it".to_owned()));
        } else if verdicts[i].is_none() {
            refused.push((
                entry.clone(),
                format!("the {DICTIONARY} dictionary has it already"),
            ));
        } else if let Some((dictionary, _)) =
            others.iter().find(|(_, answers)| answers[i].is_none())
        {
            refused.push((
                entry.clone(),
                format!("{dictionary} spells it so, and {DICTIONARY} does not"),
            ));
        }
    }
    Ok(refused)
}

/// Every file git tracks or would track, relative to the root.
fn tracked_files() -> Result<Vec<String>, Box<dyn Error>> {
    let output = Command::new("git")
        .current_dir(repo_root())
        .args([
            "ls-files",
            "-z",
            "--cached",
            "--others",
            "--exclude-standard",
        ])
        .output()?;
    if !output.status.success() {
        return Err("git ls-files failed".into());
    }
    let mut files: Vec<String> = String::from_utf8(output.stdout)?
        .split('\0')
        .filter(|p| !p.is_empty())
        .map(str::to_owned)
        .collect();
    files.sort();
    files.dedup();
    // A file deleted but not yet staged is still listed.
    files.retain(|p| repo_root().join(p).is_file());
    Ok(files)
}

fn skipped(path: &str) -> bool {
    SKIPPED_FILES.contains(&path)
        || SKIPPED_DIRS.iter().any(|d| path.starts_with(d))
        || SKIPPED_SUFFIXES.iter().any(|s| path.ends_with(s))
}

/// The text with every `spellchecker:off` … `spellchecker:on` region blanked,
/// keeping its line breaks so that line numbers still point at the file.
fn checked_text(text: &str) -> String {
    const OFF: &str = "spellchecker:off";
    const ON: &str = "spellchecker:on";
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(start) = rest.find(OFF) {
        out.push_str(&rest[..start]);
        let after = &rest[start..];
        let end = after.find(ON).map_or(after.len(), |e| e + ON.len());
        out.extend(after[..end].chars().filter(|&c| c == '\n'));
        rest = &after[end..];
    }
    out.push_str(rest);
    out
}

/// The words of one line that are to be looked up: split, filtered, and not
/// already known. Each entry of `known` that matches goes into `used`.
fn words(
    line: &str,
    markdown: bool,
    known: &BTreeSet<String>,
    used: &mut BTreeSet<String>,
) -> Vec<String> {
    let line = without_unread(line, markdown);
    let mut out = Vec::new();
    for (before, run) in runs(&line) {
        if known.contains(&run.to_lowercase()) {
            used.insert(run.to_lowercase());
            continue;
        }
        if hexadecimal(&run) || (before == Some('#') && color(&run)) {
            continue;
        }
        for word in split_identifier(&run) {
            if word.chars().count() < SHORTEST {
                continue;
            }
            if known.contains(&word.to_lowercase()) {
                used.insert(word.to_lowercase());
            } else {
                out.push(word);
            }
        }
    }
    out
}

/// The line with link targets, URLs, email addresses and backslash escapes
/// blanked.
fn without_unread(line: &str, markdown: bool) -> String {
    let line = without_link_targets(line);
    let mut out = String::with_capacity(line.len());
    for (i, token) in line.split(' ').enumerate() {
        if i > 0 {
            out.push(' ');
        }
        let unread = ["http://", "https://", "www."]
            .iter()
            .any(|prefix| token.contains(prefix))
            || token
                .split('@')
                .nth(1)
                .is_some_and(|host| host.contains('.'));
        if unread {
            out.push_str(&" ".repeat(token.chars().count()));
            continue;
        }
        let mut chars = token.chars().peekable();
        while let Some(c) = chars.next() {
            if c != '\\' {
                out.push(c);
                continue;
            }
            // An escape is a backslash and one letter; a LaTeX command, in
            // Markdown, is a backslash and every letter after it.
            out.push(' ');
            while chars.peek().is_some_and(char::is_ascii_alphabetic) {
                chars.next();
                if !markdown {
                    break;
                }
            }
        }
    }
    out
}

/// The line with the target of each Markdown or rustdoc link, `[text](target)`,
/// blanked: a path, a URL, or a heading's anchor, whose words are read where
/// the heading is.
fn without_link_targets(line: &str) -> String {
    let mut out = String::with_capacity(line.len());
    let mut rest = line;
    while let Some(start) = rest.find("](") {
        out.push_str(&rest[..start + 2]);
        let target = &rest[start + 2..];
        let end = target.find([')', ' ']).unwrap_or(target.len());
        out.push_str(&" ".repeat(target[..end].chars().count()));
        rest = &target[end..];
    }
    out.push_str(rest);
    out
}

/// A letter of the Latin alphabet, accented or not. Greek and the rest are
/// math here, not words.
fn alphabetic(c: char) -> bool {
    c.is_ascii_alphabetic() || (matches!(c, 'À'..='ɏ' | 'Ḁ'..='ỿ') && c.is_alphabetic())
}

/// A string literal's prefix in Python or Rust, which an apostrophe after it
/// does not join to the next word: `f'{name}'`, `b'x'`.
const STRING_PREFIXES: &[&str] = &["b", "f", "r", "u", "br", "rb", "fr", "rf"];

/// Maximal runs of Latin letters, digits, underscores and inner apostrophes,
/// each with the character before it.
fn runs(line: &str) -> Vec<(Option<char>, String)> {
    let chars: Vec<char> = line
        .chars()
        .map(|c| if c == '’' { '\'' } else { c })
        .collect();
    let mut out = Vec::new();
    let mut current = String::new();
    let mut start = 0;
    for (i, &c) in chars.iter().enumerate() {
        let inner_apostrophe = c == '\''
            && !current.is_empty()
            && !STRING_PREFIXES.contains(&current.as_str())
            && chars.get(i + 1).is_some_and(|&n| alphabetic(n));
        if alphabetic(c) || c.is_ascii_digit() || c == '_' || inner_apostrophe {
            if current.is_empty() {
                start = i;
            }
            current.push(c);
        } else if !current.is_empty() {
            let before = start.checked_sub(1).map(|b| chars[b]);
            out.push((before, std::mem::take(&mut current)));
        }
    }
    if !current.is_empty() {
        let before = start.checked_sub(1).map(|b| chars[b]);
        out.push((before, current));
    }
    out
}

/// A hexadecimal literal or hash, which is not words: `0x` and anything, or
/// hex digits alone with at least one decimal digit among them.
fn hexadecimal(run: &str) -> bool {
    let lower = run.to_ascii_lowercase();
    lower.starts_with("0x")
        || (lower.chars().all(|c| c.is_ascii_hexdigit())
            && lower.chars().any(|c| c.is_ascii_digit()))
}

/// The digits of a color: three, four, six or eight hex digits after a `#`.
fn color(run: &str) -> bool {
    matches!(run.len(), 3 | 4 | 6 | 8) && run.chars().all(|c| c.is_ascii_hexdigit())
}

/// The words of an identifier or a word: split at underscores, digits and
/// changes of case, so `normalized_innovation` and `GinsEngine` are read as
/// two words each. A possessive `'s` is dropped, and an acronym's plural is
/// read as the acronym.
fn split_identifier(run: &str) -> Vec<String> {
    let mut out = Vec::new();
    for part in run.split(|c: char| c == '_' || c.is_ascii_digit()) {
        let part = part.strip_suffix("'s").unwrap_or(part).trim_matches('\'');
        if part.is_empty() {
            continue;
        }
        let letters: Vec<char> = part.chars().collect();
        let acronym_plural = letters.len() > 2
            && letters.last() == Some(&'s')
            && letters[..letters.len() - 1]
                .iter()
                .all(|c| c.is_uppercase());
        if acronym_plural {
            out.push(letters[..letters.len() - 1].iter().collect());
            continue;
        }
        let mut word = String::new();
        for (i, &c) in letters.iter().enumerate() {
            let previous = i.checked_sub(1).map(|p| letters[p]);
            let next = letters.get(i + 1);
            let boundary = c.is_uppercase()
                && previous.is_some_and(|p| {
                    p.is_lowercase() || (p.is_uppercase() && next.is_some_and(|n| n.is_lowercase()))
                });
            if boundary && !word.is_empty() {
                out.push(std::mem::take(&mut word));
            }
            word.push(c);
        }
        if !word.is_empty() {
            out.push(word);
        }
    }
    out
}

/// For each word, `None` if the dictionary has it, or else up to three of
/// aspell's suggestions.
///
/// Each word goes on a line of its own, and aspell answers each line with a
/// line per word it read there and then an empty line, so its answers are
/// matched to the words by position, not by how it spells them back.
fn aspell(dictionary: &str, words: &[&str]) -> Result<Vec<Option<Vec<String>>>, Box<dyn Error>> {
    let mut child = Command::new("aspell")
        .args(["-a", "-d", dictionary, "--encoding=utf-8", "--mode=none"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|e| {
            format!("running aspell: {e}. Install it: apt-get install aspell aspell-en")
        })?;
    let mut input = String::new();
    for word in words {
        // `^` makes the rest of the line text to check, whatever it starts with.
        input.push('^');
        input.push_str(word);
        input.push('\n');
    }
    let mut stdin = child.stdin.take().expect("stdin is piped");
    let writer = std::thread::spawn(move || stdin.write_all(input.as_bytes()));
    let output = child.wait_with_output()?;
    writer.join().expect("the writer does not panic")?;
    if !output.status.success() {
        return Err(format!("aspell failed; is the {dictionary} dictionary installed?").into());
    }
    let output = String::from_utf8(output.stdout)?;
    // The first line names aspell's version.
    let lines: Vec<&str> = output.lines().skip(1).collect();
    let answers: Vec<&[&str]> = lines.split(|line| line.is_empty()).collect();
    if answers.len() < words.len() {
        return Err(format!("aspell answered fewer lines than it was given ({dictionary})").into());
    }
    Ok(answers[..words.len()]
        .iter()
        .map(|answer| {
            // `& word count offset: one, two` has suggestions; `# word offset` has none.
            let miss = answer
                .iter()
                .find(|l| l.starts_with('&') || l.starts_with('#'))?;
            Some(
                miss.split_once(':')
                    .map(|(_, list)| {
                        list.split(',')
                            .map(str::trim)
                            .take(3)
                            .map(str::to_owned)
                            .collect()
                    })
                    .unwrap_or_default(),
            )
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(line: &str) -> Vec<String> {
        words(line, false, &BTreeSet::new(), &mut BTreeSet::new())
    }

    #[test]
    fn identifiers_are_read_word_by_word() {
        assert_eq!(read("normalized_innovation"), ["normalized", "innovation"]);
        assert_eq!(read("GinsEngine::new"), ["Gins", "Engine"]);
        assert_eq!(read("ECEFPosition"), ["ECEF", "Position"]);
        assert_eq!(read("the IMUs' rates"), ["rates"]);
    }

    #[test]
    fn a_possessive_is_read_as_its_word() {
        assert_eq!(read("Kalman's gain"), ["Kalman", "gain"]);
        assert_eq!(read("isn't wrong"), ["isn't", "wrong"]);
        assert_eq!(read("O'Keefe"), ["O'Keefe"]);
    }

    #[test]
    fn a_string_prefix_is_not_joined_to_the_string() {
        assert_eq!(read("f'datasets/{name}'"), ["datasets", "name"]);
    }

    #[test]
    fn what_is_not_words_is_not_read() {
        assert!(read("https://example.com/path www.example.com/path a@b.org").is_empty());
        assert_eq!(
            read("[the test](testing.md#layer-schulers-oscillation)"),
            ["test"]
        );
        assert!(read("0xdeadbeef 4c1f8dbeac \"#facade\"").is_empty());
        assert_eq!(read("facade"), ["facade"]);
        assert_eq!(read(r"println!(\nafter)"), ["println", "after"]);
        assert_eq!(read(r"\cdots"), ["dots"]);
        assert!(
            words(
                r"$x \cdots y$",
                true,
                &BTreeSet::new(),
                &mut BTreeSet::new()
            )
            .is_empty()
        );
        assert_eq!(read("δlon_rate u₂xy"), ["rate"]);
    }

    #[test]
    fn known_words_and_identifiers_pass() {
        let entries = entries("# a comment\nGins  # a name\nelapsedRealtimeNanos\n");
        let known = entries.iter().map(|e| e.to_lowercase()).collect();
        let mut used = BTreeSet::new();
        assert_eq!(
            words("GinsEngine elapsedRealtimeNanos", false, &known, &mut used),
            ["Engine"]
        );
        assert_eq!(used, known);
    }

    #[test]
    fn a_marked_region_is_blanked_but_keeps_its_lines() {
        let text = "one\n<!-- spellchecker:off -->text\nmore<!-- spellchecker:on --> two\nthree";
        assert_eq!(checked_text(text), "one\n<!-- \n --> two\nthree");
    }
}
