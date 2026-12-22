fn main() {
    let dir = std::env::var("CARGO_MANIFEST_DIR").unwrap();
    println!("cargo::metadata=robots={dir}/robots");
    println!("cargo::rerun-if-changed=build.rs");
}
