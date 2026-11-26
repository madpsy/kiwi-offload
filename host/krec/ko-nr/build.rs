// Builds HamNoise (third_party/hamnoise: C and C++, its networks' weights in headers) into the crate.
//
// The second models' engine keeps its state in file-level variables: one stream per kind. Two are needed (A in one
// ear, B in the other), so the engine is built twice, its entry points renamed (kn0_..., kn1_...).
use std::path::PathBuf;

fn main() {
    let v = PathBuf::from("third_party/hamnoise");
    println!("cargo:rerun-if-changed=third_party/hamnoise");
    println!("cargo:rerun-if-changed=shim/ko_nr.c");
    // -ffast-math: the networks are plain loops of multiply-adds, which it lets the compiler vectorise: 2.6 times
    // faster (15 % of a core instead of 39 % for the voice model), the output the same to -105 dB
    let fast = |b: &mut cc::Build| {
        b.opt_level(3).warnings(false);
        if !b.get_compiler().is_like_msvc() {
            b.flag("-ffast-math").flag("-fno-math-errno");
        } else {
            b.flag("/fp:fast");
        }
    };
    let mut c = cc::Build::new();
    c.file(v.join("core/src/denoise_audio.c")).file(v.join("core/src/denoise_gru.c")).file("shim/ko_nr.c");
    c.include(v.join("core/include")).include(v.join("core/generated")).define("_USE_MATH_DEFINES", None);
    fast(&mut c);
    if !c.get_compiler().is_like_msvc() {
        c.flag("-std=c11");
    }
    c.compile("ko_nr_v1");
    let target = std::env::var("TARGET").unwrap_or_default();
    for inst in 0..2 {
        let mut b = cc::Build::new();
        b.cpp(true).file(v.join("v2/voice_v2_engine.cpp")).include(v.join("v2")).include(v.join("v2/generated"));
        b.define("DENOISE_WEB_TARGET_CW", "1").define("DENOISE_WEB_TARGET_VOICE", "1").define("_USE_MATH_DEFINES", None);
        for f in ["voice_v2_init", "voice_v2_reset", "voice_v2_process_hop", "cw_v2_init", "cw_v2_reset", "cw_v2_process_hop"] {
            b.define(f, format!("kn{inst}_{f}").as_str());
        }
        fast(&mut b);
        if b.get_compiler().is_like_msvc() {
            b.flag("/std:c++17").flag("/EHsc");
        } else {
            b.flag("-std=gnu++17");
        }
        // Windows (MinGW): the C++ runtime linked in statically (as ko-dsp does)
        if target.contains("windows-gnu") {
            b.cpp_link_stdlib(None);
            if inst == 0 {
                let gxx = b.get_compiler().path().to_path_buf();
                if let Ok(o) = std::process::Command::new(&gxx).arg("-print-file-name=libstdc++.a").output() {
                    let p = PathBuf::from(String::from_utf8_lossy(&o.stdout).trim());
                    if let Some(dir) = p.parent().filter(|d| d.is_absolute()) {
                        println!("cargo:rustc-link-search=native={}", dir.display());
                    }
                }
                println!("cargo:rustc-link-lib=static=stdc++");
            }
        }
        b.compile(&format!("ko_nr_v2_{inst}"));
    }
}
