//! The repository README opens with the example from the ESKF crate's README,
//! which runs there as a doctest. This keeps the copy the same, so the first
//! code a reader sees is code that compiles and runs.

/// The first ```` ```rust ```` block in `markdown`, fences included.
fn first_rust_block(markdown: &str) -> &str {
    let start = markdown.find("```rust\n").expect("a rust block");
    let body = start + "```rust\n".len();
    let end = body + markdown[body..].find("\n```\n").expect("a closing fence");
    &markdown[start..end + "\n```\n".len()]
}

#[test]
fn the_quick_start_is_the_doctested_eskf_example() {
    let root = include_str!("../../../README.md");
    let eskf = include_str!("../../drifters-eskf/README.md");
    let quick_start = &root[root.find("## Quick start").expect("a quick start")..];
    assert_eq!(
        first_rust_block(quick_start),
        first_rust_block(eskf),
        "the README's quick start has drifted from crates/drifters-eskf/README.md"
    );
}
