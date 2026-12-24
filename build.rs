fn main() {
    println!("cargo:rerun-if-changed=assets/cansim.ico");
    println!("cargo:rerun-if-changed=build.rs");

    let target = std::env::var("TARGET").unwrap_or_default();
    if target.contains("windows") && target.contains("gnu") {
        // OpenH264 is C++. Keep the portable exe free of libstdc++-6.dll.
        if let Ok(out) = std::process::Command::new("x86_64-w64-mingw32-g++")
            .arg("-print-file-name=libstdc++.a")
            .output()
        {
            let path = String::from_utf8_lossy(&out.stdout);
            let lib = std::path::Path::new(path.trim());
            if let Some(dir) = lib.parent() {
                if dir.as_os_str() != "" && dir.as_os_str() != "." {
                    println!("cargo:rustc-link-search=native={}", dir.display());
                }
            }
        }
        println!("cargo:rustc-link-lib=static=stdc++");
        // Append after any dependency `-lstdc++` so the GNU linker keeps the static archive.
        println!("cargo:rustc-link-arg-bins=-Wl,-Bstatic");
        println!("cargo:rustc-link-arg-bins=-lstdc++");
        println!("cargo:rustc-link-arg-bins=-Wl,-Bdynamic");
    }
    if !target.contains("windows") {
        // OpenH264 is C++; rust-lld does not search the host GCC libstdc++ directory.
        if let Ok(out) = std::process::Command::new("g++")
            .arg("-print-file-name=libstdc++.so")
            .output()
        {
            let path = String::from_utf8_lossy(&out.stdout);
            let lib = std::path::Path::new(path.trim());
            if let Some(dir) = lib.parent() {
                if dir.as_os_str() != "" && dir.as_os_str() != "." {
                    println!("cargo:rustc-link-search=native={}", dir.display());
                }
            }
        }
        println!("cargo:rustc-link-lib=dylib=stdc++");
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
