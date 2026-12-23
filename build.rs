fn main() {
    println!("cargo:rerun-if-changed=assets/cansim.ico");
    println!("cargo:rerun-if-changed=build.rs");

    let target = std::env::var("TARGET").unwrap_or_default();
    if !target.contains("windows") {
        return;
    }

    let manifest = std::env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR");
    let out_dir = std::env::var("OUT_DIR").expect("OUT_DIR");
    let ico = std::path::Path::new(&manifest).join("assets/cansim.ico");
    let rc = std::path::Path::new(&out_dir).join("cansim.rc");
    let obj = std::path::Path::new(&out_dir).join("cansim_res.o");
    let ico_path = ico.display().to_string().replace('\\', "/");
    std::fs::write(&rc, format!("1 ICON \"{ico_path}\"\n")).expect("write cansim.rc");

    let windres = if target.contains("gnu") {
        "x86_64-w64-mingw32-windres"
    } else {
        "windres"
    };
    let status = std::process::Command::new(windres)
        .arg("-O")
        .arg("coff")
        .arg("-i")
        .arg(&rc)
        .arg("-o")
        .arg(&obj)
        .status()
        .unwrap_or_else(|e| panic!("failed to run {windres}: {e}"));
    if !status.success() {
        panic!("{windres} failed to compile the CanSim icon resource");
    }
    println!("cargo:rustc-link-arg-bins={}", obj.display());
}
