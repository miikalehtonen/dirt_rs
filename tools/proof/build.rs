use std::{env, fs, path::PathBuf};
fn main() {
    // Include the real mixer inside an isolated module so its private PCM
    // entry point can be used without opening a sound device or editing it.
    println!("cargo:rerun-if-changed=../../src/audio.rs");
    let audio = fs::read_to_string("../../src/audio.rs").unwrap();
    let output = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("mixer.rs");
    fs::write(output, audio.replacen("//!", "//", 1)).unwrap();
}
