use std::io::{self, Read as _};

fn main() {
    let mut input = String::new();
    let limit = (dft_atpg_wasm::MAX_STDIN_BYTES + 1) as u64;
    if let Err(err) = io::stdin().take(limit).read_to_string(&mut input) {
        println!(
            "{}",
            dft_atpg_wasm::error_json("io_error", &err.to_string())
        );
        return;
    }
    println!("{}", dft_atpg_wasm::run_workbench(&input));
}
