use std::{env, fs, path::PathBuf, process::Command};

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    if env::var_os("CARGO_FEATURE_RATTLE").is_none() {
        return;
    }
    assert_eq!(env::var("TARGET").unwrap(), "x86_64-unknown-linux-gnu");
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../prototypes");
    for path in [
        "betaflight_filters",
        "MODULE.bazel",
        ".bazelrc",
        "../rattle/build/rattle",
    ] {
        println!("cargo:rerun-if-changed={}", root.join(path).display());
    }
    let status = Command::new("bazel")
        .current_dir(&root)
        .args([
            "build",
            "//betaflight_filters:bf_bridge",
            "//betaflight_filters:libbetaflight_filters_rattle.so",
        ])
        .status()
        .expect("could not start Bazel in the Rattle prototypes workspace");
    assert!(status.success(), "Rattle build or proof check failed");
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let lib = "libbetaflight_filters_rattle.so";
    let staged = out.join("rattle.tmp");
    fs::copy(root.join("bazel-bin/betaflight_filters").join(lib), &staged).unwrap();
    fs::rename(staged, out.join(lib)).unwrap();
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=dylib=betaflight_filters_rattle");
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", out.display());
}
