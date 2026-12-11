// CLI de Wayfarer (seccion 3 de TASK.md).
//
//   wayfarer --solve-file <ruta>   imprime "COST n" + "PATH ..." o
//                                  "UNREACHABLE" (exit 0); mapa invalido o
//                                  ilegible: exit 2
//   wayfarer --gen <seed>          imprime un mapa con garantias (seccion 4)
//   wayfarer --selftest            verificacion completa (seccion 5)

mod gen;
mod map;
mod selftest;
mod solve;

use std::process::exit;

const USAGE: &str = "uso:\n  wayfarer --solve-file <ruta>\n  wayfarer --gen <seed>\n  wayfarer --selftest";

fn main() {
    let args: Vec<String> = std::env::args().collect();
    exit(run(&args));
}

fn run(args: &[String]) -> i32 {
    if args.len() == 2 && args[1] == "--selftest" {
        return selftest::run();
    }
    if args.len() == 2 && args[1] == "--help" {
        println!("{}", USAGE);
        return 0;
    }
    if args.len() == 3 && args[1] == "--solve-file" {
        return solve_file(&args[2]);
    }
    if args.len() == 3 && args[1] == "--gen" {
        return gen_cmd(&args[2]);
    }
    eprintln!("{}", USAGE);
    1
}

fn solve_file(path: &str) -> i32 {
    let text = match std::fs::read_to_string(path) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("no se puede leer '{}': {}", path, e);
            return 2;
        }
    };
    let map = match map::parse_map(&text) {
        Ok(m) => m,
        Err(e) => {
            eprintln!("mapa invalido: {}", e);
            return 2;
        }
    };
    match solve::solve(&map, map.max_fuel, true) {
        Ok(Some(sol)) => {
            let movstr: String = sol
                .moves
                .iter()
                .map(|&m| map::DIR_CHARS[m as usize])
                .collect();
            println!("COST {}", sol.cost);
            println!("PATH {}", movstr);
            0
        }
        Ok(None) => {
            println!("UNREACHABLE");
            0
        }
        Err(e) => {
            eprintln!("error interno: {}", e);
            1
        }
    }
}

fn gen_cmd(s: &str) -> i32 {
    let seed = match s.parse::<u64>() {
        Ok(v) if v >= 1 => v,
        _ => {
            eprintln!("seed invalida: '{}' (debe ser un entero >= 1)", s);
            return 1;
        }
    };
    match gen::generate(seed) {
        Ok(text) => {
            print!("{}", text);
            0
        }
        Err(e) => {
            eprintln!("error generando: {}", e);
            1
        }
    }
}
