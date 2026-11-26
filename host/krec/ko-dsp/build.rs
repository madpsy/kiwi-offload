// Builds kweb's DSP (header-only C++, kweb/src/dsp.hpp) and pffft into the crate, through shim/ko_dsp.cpp.
use std::path::PathBuf;

fn main() {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..");
    let kweb = root.join("kweb/src");
    let pffft = root.join("third_party/pffft");
    for f in [kweb.join("dsp.hpp"), pffft.join("pffft.c"), pffft.join("pffft.h"), "shim/ko_dsp.cpp".into()] {
        println!("cargo:rerun-if-changed={}", f.display());
    }
    cc::Build::new().file(pffft.join("pffft.c")).include(&pffft).opt_level(3).warnings(false).compile("pffft");
    let mut b = cc::Build::new();
    b.cpp(true).file("shim/ko_dsp.cpp").include(&kweb).include(&pffft).opt_level(3).define("_USE_MATH_DEFINES", None);
    if b.get_compiler().is_like_msvc() {
        b.flag("/std:c++17").flag("/EHsc");
    } else {
        b.flag("-std=gnu++17").flag("-fno-math-errno");
    }
    // Windows (MinGW): the C++ runtime linked in statically, so krec.exe needs no libstdc++-6.dll beside it
    let target = std::env::var("TARGET").unwrap_or_default();
    if target.contains("windows-gnu") {
        b.cpp_link_stdlib(None);
        let gxx = b.get_compiler().path().to_path_buf();
        if let Ok(o) = std::process::Command::new(&gxx).arg("-print-file-name=libstdc++.a").output() {
            let p = PathBuf::from(String::from_utf8_lossy(&o.stdout).trim());
            if let Some(dir) = p.parent().filter(|d| d.is_absolute()) {
                println!("cargo:rustc-link-search=native={}", dir.display());
            }
        }
        println!("cargo:rustc-link-lib=static=stdc++");
    }
    b.compile("ko_dsp");
}
