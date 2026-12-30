//! Designs of real robots that come with the framework, each a `<name>.ron` with its body in `<name>/body.ron`.

use std::path::Path;

macro_rules! robots {
    ($($name:literal),* $(,)?) => {
        /// The robots that come with the framework.
        pub const NAMES: [&str; [$($name),*].len()] = [$($name),*];

        /// (name, design, body) of each, as text in the program itself.
        const FILES: &[(&str, &str, &str)] = &[$((
            $name,
            include_str!(concat!("../robots/", $name, ".ron")),
            include_str!(concat!("../robots/", $name, "/body.ron")),
        )),*];
    };
}

robots!("so101", "lekiwi", "open-duck-mini");

/// The design of one of [`NAMES`], the text of its `<name>.ron`. It is in the program, so it is there on any
/// computer.
pub fn design(name: &str) -> Option<&'static str> {
    FILES.iter().find(|f| f.0 == name).map(|f| f.1)
}

/// Its body, the text of its `<name>/body.ron`.
pub fn body(name: &str) -> Option<&'static str> {
    FILES.iter().find(|f| f.0 == name).map(|f| f.2)
}

/// Where the robots were on the computer that compiled, for tools and tests that run there. A program for another
/// computer takes [`design`] and [`body`]. A build script of a crate that depends on framework finds the same
/// folder in `DEP_FRAMEWORK_ROBOTS`.
pub fn folder() -> &'static Path {
    Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/robots"))
}
