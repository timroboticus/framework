//! Designs of real robots that come with the framework, each a `<name>.ron` with its body in `<name>/body.ron`.

use std::path::Path;

/// The robots in [`folder`].
pub const NAMES: [&str; 3] = ["so101", "lekiwi", "open-duck-mini"];

/// Where the robots are. A build script of a crate that depends on framework finds the same folder in
/// `DEP_FRAMEWORK_ROBOTS`.
pub fn folder() -> &'static Path {
    Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/robots"))
}
