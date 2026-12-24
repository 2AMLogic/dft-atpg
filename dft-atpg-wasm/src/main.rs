use std::io::{self, Read as _};

fn main() {
    let mut input = String::new();
    let limit = (dft_atpg_wasm::MAX_STDIN_BYTES + 1) as u64;
    if let Err(err) = io::stdin().take(limit).read_to_string(&mut input) {
        let mut w = dft_atpg_wasm::json::JsonWriter::new();
        w.raw("{\"ok\":false,\"error_kind\":\"io_error\",\"error\":");
        w.str(&err.to_string());
        w.raw("}");
        println!("{}", w.finish());
        return;
    }
    println!("{}", dft_atpg_wasm::run_workbench(&input));
}
