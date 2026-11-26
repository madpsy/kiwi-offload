// Also puts ONNX Runtime's library (third_party/onnxruntime: Microsoft's, gzipped, checked by its SHA-256) beside the
// programs built, so a plain cargo build or run has the neural networks.
//
// Builds FFTW (single precision, static: third_party/fftw-3.3.10.tar.gz, checked by its SHA-256), ubersdr_wsprd's
// decoders (vendor/wsprd) and the skimmer's CW network (vendor/skimmer) with the floating-point options its own builds use, so the decodes are the same as its
// jt9's and wsprd's; then shim/ko_decode.cpp, the C API the Rust side calls.
use std::path::{Path, PathBuf};
use std::process::Command;

const FFTW: &str = "fftw-3.3.10";
const FFTW_SHA256: &str = "56c932549852cddcfafdab3820b0200c7742675be92179e59e6215b340e26467";

fn run(c: &mut Command, what: &str) {
    let st = c.status().unwrap_or_else(|e| panic!("{what}: {e}"));
    assert!(st.success(), "{what} failed");
}

fn sha256(p: &Path) -> String {
    for (cmd, args) in [("shasum", vec!["-a", "256"]), ("sha256sum", vec![])] {
        if let Ok(o) = Command::new(cmd).args(&args).arg(p).output() {
            if o.status.success() {
                return String::from_utf8_lossy(&o.stdout).split_whitespace().next().unwrap_or("").to_string();
            }
        }
    }
    panic!("no shasum or sha256sum to check {}", p.display());
}

/// FFTW as ubersdr_wsprd builds it: float, static, SSE2 and AVX on x86-64 (not AVX2: its codelets round differently,
/// and FT8 is to decode as WSJT-X does), NEON on arm64; its own aligned malloc (MinGW has no memalign).
fn build_fftw(out: &Path, target: &str, cc: &Path) -> PathBuf {
    let prefix = out.join("fftw");
    let lib = prefix.join("lib/libfftw3f.a");
    if lib.exists() {
        return prefix;
    }
    let tgz = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("third_party").join(format!("{FFTW}.tar.gz"));
    assert_eq!(sha256(&tgz), FFTW_SHA256, "{} is not FFTW 3.3.10's release", tgz.display());
    let src = out.join(FFTW);
    let _ = std::fs::remove_dir_all(&src);
    run(Command::new("tar").arg("xzf").arg(&tgz).arg("-C").arg(out), "unpacking FFTW");
    let mut c = Command::new("sh");
    c.current_dir(&src)
        .arg("./configure")
        .arg("-q")
        .arg(format!("--prefix={}", prefix.display()))
        .args(["--enable-float", "--disable-shared", "--enable-static", "--disable-fortran", "--disable-doc", "--with-our-malloc"])
        .env("CC", cc)
        .env("CFLAGS", "-O3 -fPIC");
    if target.starts_with("x86_64") {
        c.args(["--enable-sse2", "--enable-avx"]);
    } else if target.starts_with("aarch64") {
        c.arg("--enable-neon");
    }
    if target.contains("windows-gnu") {
        c.arg("--host=x86_64-w64-mingw32");
    } else if target.contains("apple") {
        c.env("CFLAGS", format!("-O3 -fPIC -arch {}", if target.starts_with("aarch64") { "arm64" } else { "x86_64" }));
    }
    run(&mut c, "FFTW's configure");
    let jobs = std::env::var("NUM_JOBS").unwrap_or_else(|_| "4".into());
    run(Command::new("make").current_dir(&src).arg(format!("-j{jobs}")).arg("-s"), "building FFTW");
    run(Command::new("make").current_dir(&src).args(["install", "-s"]), "installing FFTW");
    prefix
}

/// ONNX Runtime for the target: (its file in third_party/onnxruntime, the name the program loads it by, its SHA-256).
fn ort_for(target: &str) -> Option<(&'static str, &'static str, &'static str)> {
    Some(if target.starts_with("aarch64-apple-darwin") {
        ("onnxruntime-1.31.1-osx-arm64-libonnxruntime.dylib.gz", "libonnxruntime.dylib", "2685dc296147c47b0dbd8e0615547b12fc0c445d158d1f374cbd0705d9626fdc")
    } else if target.starts_with("x86_64") && target.contains("linux") {
        ("onnxruntime-1.31.1-linux-x64-libonnxruntime.so.gz", "libonnxruntime.so.1", "a96f132e5eb5ca04e23a7d2fc1078fb95aa591e8d71d0f237702ece3a1e0f4ea")
    } else if target.starts_with("aarch64") && target.contains("linux") {
        ("onnxruntime-1.31.1-linux-arm64-libonnxruntime.so.gz", "libonnxruntime.so.1", "7e17c55d675be73f67a218dbecb55522395f61dafb3da03ebc7ade56a4c2f813")
    } else if target.starts_with("x86_64") && target.contains("windows") {
        ("onnxruntime-1.31.1-win-x64-onnxruntime.dll.gz", "onnxruntime.dll", "cb2fa518b18356617f6f9f460c012501da2819ec7e5c1d80bd8f5de20492db0c")
    } else {
        return None;
    })
}

/// Unpack the target's ONNX Runtime (checked) and copy it beside the programs this build makes: the profile's folder
/// (krec, krec.exe) and its deps/ (the tests); on Windows with the Visual C++ runtime it needs.
fn place_ort(here: &Path, out: &Path, target: &str) {
    use sha2::Digest;
    let Some((gz, name, sha)) = ort_for(target) else {
        println!("cargo:warning=no ONNX Runtime for {target}: the decoders' networks will need one installed");
        return;
    };
    let dir = here.join("third_party/onnxruntime");
    println!("cargo:rerun-if-changed={}", dir.join(gz).display());
    let lib = out.join(name);
    let ok = |p: &Path| std::fs::read(p).is_ok_and(|b| format!("{:x}", sha2::Sha256::digest(&b)) == sha);
    if !ok(&lib) {
        let f = std::fs::File::open(dir.join(gz)).unwrap_or_else(|e| panic!("{gz}: {e}"));
        let mut d = flate2::read::GzDecoder::new(f);
        let mut b = Vec::new();
        std::io::Read::read_to_end(&mut d, &mut b).unwrap_or_else(|e| panic!("{gz}: {e}"));
        let got = format!("{:x}", sha2::Sha256::digest(&b));
        assert_eq!(got, sha, "{gz}: not Microsoft's ONNX Runtime 1.31.1 (SHA-256 {got})");
        std::fs::write(&lib, &b).unwrap();
    }
    // OUT_DIR is target/[TRIPLE/]PROFILE/build/ko-decode-HASH/out (or build/ko-decode/HASH/out): the profile's folder
    // is the one holding build/
    let Some(profile) = out.ancestors().find(|p| p.file_name().is_some_and(|n| n == "build")).and_then(|b| b.parent()) else { return };
    let mut files = vec![(lib, name.to_string())];
    if target.contains("windows") {
        for e in std::fs::read_dir(dir.join("vcruntime")).into_iter().flatten().flatten() {
            if e.path().extension().is_some_and(|x| x == "dll") {
                files.push((e.path(), e.file_name().to_string_lossy().into_owned()));
            }
        }
    }
    for d in [profile.to_path_buf(), profile.join("deps")] {
        let _ = std::fs::create_dir_all(&d);
        for (src, n) in &files {
            let dst = d.join(n);
            if std::fs::metadata(&dst).map(|m| m.len()).ok() != std::fs::metadata(src).map(|m| m.len()).ok() {
                let _ = std::fs::copy(src, &dst);
            }
        }
    }
}

fn main() {
    let here = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let out = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    let target = std::env::var("TARGET").unwrap();
    let vendor = here.join("vendor/wsprd");
    let skim = here.join("vendor/skimmer");
    println!("cargo:rerun-if-changed=shim");
    println!("cargo:rerun-if-changed=vendor");
    println!("cargo:rerun-if-changed=build.rs");

    place_ort(&here, &out, &target);
    let cc = cc::Build::new().get_compiler().path().to_path_buf();
    let fftw = build_fftw(&out, &target, &cc);

    let x86 = target.starts_with("x86_64");
    let base = |b: &mut cc::Build| {
        b.cpp(true)
            .include(&vendor)
            .include(&skim)
            .include(here.join("vendor/onnxruntime"))
            .include(fftw.join("include"))
            .opt_level(2)
            .warnings(false)
            .flag("-std=gnu++17")
            .flag("-ffp-contract=off");
        if x86 {
            b.flag("-march=x86-64-v3");
        }
        if target.contains("apple") {
            b.flag("-include").flag(here.join("shim/compat_apple.h").to_str().unwrap());
        }
        if target.contains("windows") {
            for d in ["_USE_MATH_DEFINES", "NOMINMAX", "WIN32_LEAN_AND_MEAN"] {
                b.define(d, None);
            }
            b.define("_POSIX_THREAD_SAFE_FUNCTIONS", "200112L");
        }
    };
    // FT8, FT4, FT2 (and the FT8 code FST4W shares): no fused multiply-add either, as jt9's builds
    let ft = |f: &str| f.starts_with("ft8") || f.starts_with("ft4") || f.starts_with("ft2") || f == "packjt77.cpp" || f == "ft_fast_subtract.cpp";
    let mut srcs: Vec<String> = std::fs::read_dir(&vendor)
        .unwrap()
        .filter_map(|e| e.ok()?.file_name().into_string().ok())
        .filter(|n| n.ends_with(".cpp"))
        .collect();
    srcs.sort();
    let mut a = cc::Build::new();
    base(&mut a);
    let mut b = cc::Build::new();
    base(&mut b);
    if x86 {
        b.flag("-mno-fma");
    }
    for f in &srcs {
        if ft(f) { b.file(vendor.join(f)) } else { a.file(vendor.join(f)) };
    }
    for e in std::fs::read_dir(&skim).unwrap().flatten() {
        if e.path().extension().is_some_and(|x| x == "cpp") {
            a.file(e.path());
        }
    }
    b.file(here.join("shim/ko_decode.cpp"));
    // Windows (MinGW): the C++ runtime linked in statically (as ko-dsp's)
    if target.contains("windows-gnu") {
        a.cpp_link_stdlib(None);
        b.cpp_link_stdlib(None);
    }
    a.compile("ko_decode_other");
    b.compile("ko_decode_ft");
    println!("cargo:rustc-link-search=native={}", fftw.join("lib").display());
    println!("cargo:rustc-link-lib=static=fftw3f");
    if !target.contains("windows") {
        println!("cargo:rustc-link-lib=dylib=dl");
    }
}
