//! whale_packer CLI: wrap a file in the WHLPACK1 obfuscating pack
//! (RLE + XOR keystream), or unwrap it back.
//!
//! Usage:
//!   whale_packer pack <input> <output> [--seed <u64>]
//!   whale_packer unpack <input> <output>
//!
//! Packing is obfuscation against casual inspection of shipped data
//! files. The seed travels in the header, so anyone with this tool can
//! unpack — it is a wrapper, not a lock.

use std::process::ExitCode;

fn parse_seed(args: &[String]) -> Result<Option<u64>, String> {
    let mut seed = None;
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--seed" {
            let value = args
                .get(i + 1)
                .ok_or_else(|| "--seed needs a value".to_string())?;
            seed = Some(
                value
                    .parse::<u64>()
                    .map_err(|_| format!("invalid --seed value '{value}'"))?,
            );
            i += 2;
        } else {
            i += 1;
        }
    }
    Ok(seed)
}

fn positional_args(args: &[String]) -> Vec<String> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < args.len() {
        if args[i] == "--seed" {
            i += 2;
        } else {
            out.push(args[i].clone());
            i += 1;
        }
    }
    out
}

fn run() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.is_empty() {
        return Err(
            "usage: whale_packer pack|unpack <input> <output> [--seed <u64>]".to_string(),
        );
    }
    let command = args[0].as_str();
    let rest = &args[1..];
    let positionals = positional_args(rest);
    if positionals.len() != 2 {
        return Err(
            "usage: whale_packer pack|unpack <input> <output> [--seed <u64>]".to_string(),
        );
    }
    let input = &positionals[0];
    let output = &positionals[1];
    let bytes = std::fs::read(input).map_err(|e| format!("could not read {input}: {e}"))?;
    match command {
        "pack" => {
            let seed = parse_seed(rest)?.unwrap_or_else(whale_packer::random_seed);
            let packed = whale_packer::pack_bytes(&bytes, seed);
            std::fs::write(output, &packed)
                .map_err(|e| format!("could not write {output}: {e}"))?;
            println!(
                "packed {input} ({} bytes) -> {output} ({} bytes), seed={seed}",
                bytes.len(),
                packed.len()
            );
            Ok(())
        }
        "unpack" => {
            let unpacked = whale_packer::unpack_bytes(&bytes)
                .ok_or_else(|| format!("{input} is not a valid WHLPACK1 file"))?;
            std::fs::write(output, &unpacked)
                .map_err(|e| format!("could not write {output}: {e}"))?;
            println!(
                "unpacked {input} ({} bytes) -> {output} ({} bytes)",
                bytes.len(),
                unpacked.len()
            );
            Ok(())
        }
        other => Err(format!("unknown command '{other}' (expected pack|unpack)")),
    }
}

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("whale_packer: {message}");
            ExitCode::FAILURE
        }
    }
}
