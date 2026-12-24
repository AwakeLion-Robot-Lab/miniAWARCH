use std::env;
use std::path::PathBuf;
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=../fbs/bench_nested.fbs");
    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR not set"));
    let fbs_path = PathBuf::from("../fbs/bench_nested.fbs");
    let flatc = env::var("FLATC_BIN").unwrap_or_else(|_| "flatc".to_string());

    let status = Command::new(&flatc)
        .args([
            "--rust",
            "--schema",
            "--binary",
            "-o",
            out_dir.to_str().expect("utf-8 OUT_DIR"),
            fbs_path.to_str().expect("utf-8 fbs path"),
        ])
        .status()
        .unwrap_or_else(|e| panic!("failed to run flatc ({}): {}", flatc, e));

    assert!(
        status.success(),
        "flatc failed generating Rust FlatBuffers bindings"
    );
}
