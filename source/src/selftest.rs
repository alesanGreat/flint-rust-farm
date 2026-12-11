// Selftest (seccion 5 de TASK.md). Cada afirmacion sobre correccion o
// garantias que aparece en NOTES.md esta respaldada por un caso de aqui.
//
// El brute force de la seccion de cross-check es INDEPENDIENTE del solver:
// Dijkstra plano sobre (posicion, direccion, combustible), sin heuristica y
// sin el recorte de la dimension t del solver. Si el modelo de estado estuviera
// incompleto (por ejemplo, si la direccion no contara), divergiria.

use crate::gen::{generate, Rng};
use crate::map::{parse_map, replay, Map, DIRS, NO_DIR};
use crate::solve::solve;
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::time::Instant;

// ---------------- mapas a mano (costos calculados a mano) ----------------

// MAP_A: TURN_COST=3 y todo el terreno cuesta 0. S y G comparten fila pero hay
// muro en el medio: toda ruta baja y vuelve a subir, con dos cambios de
// direccion (D->R y R->U). El primer movimiento nunca paga giro, asi que el
// costo minimo es 3 + 3 = 6.
const MAP_A: &str = "3 2 9 0 3\nS#G\n...\n";

// MAP_B: MAXFUEL=8 y cruzar la fila cuesta 12 movimientos: la ruta recta es
// imposible y la unica estacion F esta en la fila de arriba (columna 6). La
// ruta optima es RRRRR, U (entra a F y paga REFUEL_COST=2), D (media vuelta:
// paga TURN_COST=5 UNA sola vez), RRRRRRR. Giros: R->U (5), U->D (5), D->R
// (5). COST = 2 + 15 = 17.
const MAP_B: &str = "13 2 8 2 5\n....#F#......\nS...........G\n";

// MAP_D: el unico camino a G pasa por F; entrar a F cobra REFUEL_COST=7
// SIEMPRE (aqui el tanque ni siquiera estaba vacio) y recarga. R, R sin
// giros. COST = 7.
const MAP_D: &str = "3 2 50 7 9\nSFG\n###\n";

// MAP_E: desde S el unico movimiento posible es R, que entra al portal 'a' y
// deja al jugador en la otra casilla 'a' MIRANDO AUN A LA DERECHA (la
// direccion se conserva al teleportarse). Luego U gira (TURN_COST=6) y entra
// a G. COST = 6. Si el portal reseteara la direccion, U no pagaria giro y el
// costo seria 0: el 6 demuestra la conservacion.
const MAP_E: &str = "3 3 9 0 6\nSa.\n#.G\n..a\n";

// MAP_F: la meta solo se alcanza via portal: RRR entra al 'a' de la fila 1,
// sale en el de la fila 3 y RR entra a G. Todo en linea recta (sin giros) y
// todo el terreno cuesta 0. COST = 0. Tapiando los dos portales el mapa queda
// sin solucion.
const MAP_F: &str = "5 3 9 0 4\nS..a.\n####.\n..a.G\n";

// MAP_G1: pasillo de 11 con MAXFUEL=5 y sin estaciones: llegar a G exige 10
// movimientos y el tanque da para 5. Sin combustible no hay camino:
// UNREACHABLE.
const MAP_G1: &str = "11 2 5 0 0\nS.........G\n###########\n";

// MAP_G2: el mismo pasillo con MAXFUEL=10: la ruta recta de 10 R llega a G
// gastando el tanque justo (cada movimiento arranca con combustible >= 1).
// COST = 0.
const MAP_G2: &str = "11 2 10 0 0\nS.........G\n###########\n";

// MAP_H: MAXFUEL=5. Ruta: R ('.'), R ('2'), R (portal 'a' de la fila 1, sale
// en la fila 3), R ('3'), U (G, giro=2). COST = 0 + 2 + 0 + 3 + 2 = 7, con
// exactamente 5 movimientos (= MAXFUEL). La alternativa caminando por la
// columna 1 ('9') cuesta 13. COST = 7.
const MAP_H: &str = "4 3 5 3 2\nS.2a\n9##G\n..a3\n";

// MAP_R1: como MAP_A pero con TURN_COST=5: dos giros = 10. Demuestra que el
// primer movimiento no paga giro y el segundo si (D gratis, R paga 5, U paga
// 5). COST = 10.
const MAP_R1: &str = "3 2 9 0 5\nS#G\n...\n";

// MAP_I: DOS pares de portal ('a' y 'b') en el mismo mapa. Desde S el unico
// movimiento es R sobre 'a' (teleporta a la fila 3); alla el unico camino util
// son cuatro R hasta el 'b' de la fila 3 (teleporta a la fila 1) y de ahi D, D
// hasta G. El unico giro de la ruta es R->D. COST = 4 (todo el terreno cuesta
// 0; 7 movimientos <= MAXFUEL 9).
const MAP_I: &str = "7 3 9 0 4\nSa....b\n######.\n.a...bG\n";

// ---------------- mapas invalidos: cada uno debe ser rechazado ----------------

const INVALID: &[(&str, &str)] = &[
    ("vacio", ""),
    ("solo cabecera sin filas", "3 2 9 0 3"),
    ("cabecera con 4 campos", "3 2 9 0\nS#G\n...\n"),
    ("cabecera no entera", "3 2 x 0 3\nS#G\n...\n"),
    ("W fuera de rango", "1 2 9 0 3\n##\n##\n"),
    ("H fuera de rango", "3 65 9 0 3\nS#G\n...\n"),
    ("MAXFUEL 0", "3 2 0 0 3\nS#G\n...\n"),
    ("REFUEL_COST 1001", "3 2 9 1001 3\nS#G\n...\n"),
    ("TURN_COST negativo", "3 2 9 0 -1\nS#G\n...\n"),
    ("filas de mas", "3 2 9 0 3\nS#G\n...\n...\n"),
    ("fila corta", "3 2 9 0 3\nS#\n...\n"),
    ("fila larga", "3 2 9 0 3\nS#GG\n...\n"),
    ("dos S", "3 2 9 0 3\nS#G\nS..\n"),
    ("sin G", "3 2 9 0 3\nS#.\n...\n"),
    ("caracter invalido", "3 2 9 0 3\nS#G\n..X\n"),
    ("portal suelto", "3 2 9 0 3\nSaG\n...\n"),
    ("portal triple", "3 2 9 0 3\nSaa\nG.a\n"),
    ("portal b suelto con a par", "3 2 9 0 3\nSab\nGb.\n"),
];

// ---------------- infraestructura del selftest ----------------

struct Tally {
    ok: u32,
    total: u32,
    fails: Vec<String>,
}

impl Tally {
    fn new() -> Tally {
        Tally {
            ok: 0,
            total: 0,
            fails: Vec::new(),
        }
    }
    fn expect(&mut self, cond: bool, what: &str) {
        self.total += 1;
        if cond {
            self.ok += 1;
        } else {
            self.fails.push(what.to_string());
        }
    }
}

fn mv(s: &str) -> Result<Vec<u8>, String> {
    s.bytes()
        .map(|c| match c {
            b'U' => Ok(0),
            b'D' => Ok(1),
            b'L' => Ok(2),
            b'R' => Ok(3),
            _ => Err(format!("movimiento invalido '{}'", c as char)),
        })
        .collect()
}

// Dijkstra plano sobre (pos, dir, combustible): referencia independiente.
fn brute(map: &Map, max_fuel: u64) -> Option<u64> {
    let n = map.w * map.h;
    let fd = (max_fuel + 1) as usize;
    let mut dist = vec![u64::MAX; n * 5 * fd];
    let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
    let s = (map.start * 5 + NO_DIR as usize) * fd + max_fuel as usize;
    dist[s] = 0;
    heap.push(Reverse((0, s)));
    let mut best: Option<u64> = None;
    while let Some(Reverse((d, idx))) = heap.pop() {
        if dist[idx] != d {
            continue;
        }
        if let Some(b) = best {
            if d >= b {
                break;
            }
        }
        let f = idx % fd;
        if f == 0 {
            continue; // sin combustible: callejon sin salida desde este estado
        }
        let q = idx / fd;
        let dir = (q % 5) as u8;
        let pos = q / 5;
        let w = map.w;
        let h = map.h;
        let x = pos % w;
        let y = pos / w;
        for m in 0..4u8 {
            let (dx, dy) = DIRS[m as usize];
            let nx = x as isize + dx;
            let ny = y as isize + dy;
            if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
                continue;
            }
            let v = ny as usize * w + nx as usize;
            if map.wall[v] {
                continue;
            }
            let mut c = d + map.tcost[v];
            if dir != NO_DIR && dir != m {
                c += map.turn_cost;
            }
            if map.is_g[v] {
                if best.map_or(true, |b| c < b) {
                    best = Some(c);
                }
                continue;
            }
            let mut nf = f - 1;
            let mut np = v;
            if map.is_f[v] {
                c += map.refuel_cost;
                nf = fd - 1;
            } else if map.pair[v] != v {
                np = map.pair[v];
            }
            let ni = (np * 5 + m as usize) * fd + nf;
            if c < dist[ni] {
                dist[ni] = c;
                heap.push(Reverse((c, ni)));
            }
        }
    }
    best
}

// Mapa aleatorio chico (5x4) para el cross-check. Solo usa el Rng del
// generador (determinista, sin aleatoriedad del sistema).
fn random_tiny(rng: &mut Rng) -> Option<(String, u64)> {
    let w = 5usize;
    let h = 4usize;
    let mut g = vec![b'.'; w * h];
    for x in 0..w {
        g[x] = b'#';
        g[(h - 1) * w + x] = b'#';
    }
    for y in 0..h {
        g[y * w] = b'#';
        g[y * w + w - 1] = b'#';
    }
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let r = rng.below(100);
            g[y * w + x] = if r < 25 {
                b'#'
            } else if r < 65 {
                b'0' + rng.between(1, 9) as u8
            } else {
                b'.'
            };
        }
    }
    let mut frees: Vec<usize> = (1..h - 1)
        .flat_map(|y| (1..w - 1).map(move |x| y * w + x))
        .filter(|&i| g[i] != b'#' && i != w + 1)
        .collect();
    if frees.is_empty() {
        return None;
    }
    let gi = frees.remove(rng.below(frees.len() as u64) as usize);
    g[gi] = b'G';
    g[w + 1] = b'S';
    if rng.pct(1, 2) && frees.len() >= 2 {
        let p1 = frees.remove(rng.below(frees.len() as u64) as usize);
        let p2 = frees.remove(rng.below(frees.len() as u64) as usize);
        g[p1] = b'a';
        g[p2] = b'a';
    }
    if rng.pct(3, 5) && !frees.is_empty() {
        let fi = frees.remove(rng.below(frees.len() as u64) as usize);
        g[fi] = b'F';
    }
    let max_fuel = rng.between(2, 6);
    let refuel = rng.between(0, 5);
    let turn = rng.between(0, 5);
    let mut s = format!("{} {} {} {} {}\n", w, h, max_fuel, refuel, turn);
    for y in 0..h {
        for x in 0..w {
            s.push(g[y * w + x] as char);
        }
        s.push('\n');
    }
    Some((s, max_fuel))
}

fn cli(exe: &std::path::Path, args: &[&str]) -> (i32, String, String) {
    match std::process::Command::new(exe).args(args).output() {
        Ok(o) => (
            o.status.code().unwrap_or(-1),
            String::from_utf8_lossy(&o.stdout).into_owned(),
            String::from_utf8_lossy(&o.stderr).into_owned(),
        ),
        Err(e) => (-1, String::new(), format!("spawn: {}", e)),
    }
}

fn parse_cli_solution(out: &str) -> Option<(u64, Vec<u8>)> {
    let mut parts = out.splitn(2, '\n');
    let l1 = parts.next()?;
    let rest = parts.next()?;
    let mut parts2 = rest.splitn(2, '\n');
    let l2 = parts2.next()?;
    let tail = parts2.next().unwrap_or("");
    let cost: u64 = l1.strip_prefix("COST ")?.parse().ok()?;
    let pathstr = l2.strip_prefix("PATH ")?;
    if !tail.trim().is_empty() {
        return None;
    }
    let moves = mv(pathstr).ok()?;
    Some((cost, moves))
}

fn hand(t: &mut Tally, name: &str, text: &str, expected: Option<u64>) {
    let map = match parse_map(text) {
        Ok(m) => m,
        Err(e) => {
            t.expect(false, &format!("{}: parse: {}", name, e));
            return;
        }
    };
    match (solve(&map, map.max_fuel, true), expected) {
        (Ok(Some(s)), Some(e)) => {
            t.expect(s.cost == e, &format!("{}: COST {} (esperado {})", name, s.cost, e));
            match replay(&map, map.max_fuel, &s.moves) {
                Ok(c) => t.expect(c == s.cost, &format!("{}: replay {} != COST {}", name, c, s.cost)),
                Err(er) => t.expect(false, &format!("{}: ruta invalida: {}", name, er)),
            }
            t.expect(
                brute(&map, map.max_fuel) == Some(e),
                &format!("{}: brute != {}", name, e),
            );
        }
        (Ok(None), None) => {
            t.expect(
                brute(&map, map.max_fuel).is_none(),
                &format!("{}: brute dice que si es alcanzable", name),
            );
        }
        (Ok(Some(s)), None) => {
            t.expect(false, &format!("{}: esperaba UNREACHABLE, dio {}", name, s.cost));
        }
        (Ok(None), Some(e)) => {
            t.expect(false, &format!("{}: esperaba COST {}, dio UNREACHABLE", name, e));
        }
        (Err(e), _) => {
            t.expect(false, &format!("{}: solve error: {}", name, e));
        }
    }
}

// Todas las garantias de la seccion 4 sobre un mapa ya parseado.
fn gen_checks(t: &mut Tally, m: &Map, seed: u64) -> Option<u64> {
    t.expect(m.w >= 18 && m.w <= 24, &format!("seed {}: W={} (18..24)", seed, m.w));
    t.expect(m.h >= 14 && m.h <= 18, &format!("seed {}: H={} (14..18)", seed, m.h));
    t.expect(m.count_f() >= 2, &format!("seed {}: solo {} F", seed, m.count_f()));
    t.expect(m.portal_pairs() >= 1, &format!("seed {}: sin pares de portal", seed));
    let sol = match solve(m, m.max_fuel, true) {
        Ok(Some(s)) => s,
        Ok(None) => {
            t.expect(false, &format!("seed {}: el mapa no es resoluble", seed));
            return None;
        }
        Err(e) => {
            t.expect(false, &format!("seed {}: solve error: {}", seed, e));
            return None;
        }
    };
    let cost = sol.cost;
    t.expect(
        cost >= 40 && cost <= 260,
        &format!("seed {}: COST={} fuera de 40..260", seed, cost),
    );
    match replay(m, m.max_fuel, &sol.moves) {
        Ok(c) => t.expect(c == cost, &format!("seed {}: replay(PATH)={} != COST={}", seed, c, cost)),
        Err(e) => t.expect(false, &format!("seed {}: PATH invalida: {}", seed, e)),
    }
    // el combustible importa: con MAXFUEL 9999 el costo baja estrictamente
    match solve(&m.with_fuel(9999), 9999, false) {
        Ok(Some(s)) => t.expect(
            s.cost < cost,
            &format!("seed {}: C(9999)={} no es < COST={}", seed, s.cost, cost),
        ),
        _ => t.expect(false, &format!("seed {}: C(9999) inalcanzable", seed)),
    }
    // el portal importa: tapiados, peor o inalcanzable
    let walled_ok = match solve(&m.walled_portals(), m.max_fuel, false) {
        Ok(None) => true,
        Ok(Some(s)) => s.cost > cost,
        Err(_) => false,
    };
    t.expect(walled_ok, &format!("seed {}: tapiar portales no encarece", seed));
    Some(cost)
}

pub fn run() -> i32 {
    let t0 = Instant::now();
    println!("=== SELFTEST WAYFARER ===");
    let mut t = Tally::new();

    // [1] mapas invalidos
    println!("[1/6] mapas invalidos...");
    for (name, text) in INVALID {
        t.expect(
            parse_map(text).is_err(),
            &format!("invalido '{}': el parser debe rechazarlo", name),
        );
    }
    t.expect(
        parse_map("3 2 9 0 3\nS#G\n...").is_ok(),
        "mapa valido sin LF final debe aceptarse",
    );
    println!("  casos hasta aqui: {}/{}", t.ok, t.total);

    // [2] reglas y mapas a mano
    println!("[2/6] reglas y mapas a mano...");
    hand(&mut t, "MAP_A", MAP_A, Some(6));
    hand(&mut t, "MAP_B", MAP_B, Some(17));
    hand(&mut t, "MAP_D", MAP_D, Some(7));
    hand(&mut t, "MAP_E", MAP_E, Some(6));
    hand(&mut t, "MAP_F", MAP_F, Some(0));
    hand(&mut t, "MAP_G1", MAP_G1, None);
    hand(&mut t, "MAP_G2", MAP_G2, Some(0));
    hand(&mut t, "MAP_H", MAP_H, Some(7));
    hand(&mut t, "MAP_R1", MAP_R1, Some(10));
    hand(&mut t, "MAP_I", MAP_I, Some(4));
    let mb = parse_map(MAP_B).unwrap();
    t.expect(
        replay(&mb, mb.max_fuel, &mv("RRRRRUDRRRRRRR").unwrap()) == Ok(17),
        "MAP_B: replay de RRRRRUDRRRRRRR = 17 (la media vuelta U->D paga una sola vez)",
    );
    let md = parse_map(MAP_D).unwrap();
    t.expect(
        replay(&md, md.max_fuel, &mv("RR").unwrap()) == Ok(7),
        "MAP_D: replay de RR = 7 (entrar a F cobra siempre)",
    );
    let mr1 = parse_map(MAP_R1).unwrap();
    t.expect(
        replay(&mr1, mr1.max_fuel, &mv("DRRU").unwrap()) == Ok(10),
        "MAP_R1: replay de DRRU = 10 (primer movimiento sin giro, el segundo si)",
    );
    let mf = parse_map(MAP_F).unwrap();
    t.expect(
        matches!(solve(&mf.walled_portals(), mf.max_fuel, false), Ok(None)),
        "MAP_F tapiado: debe quedar UNREACHABLE",
    );
    println!("  casos hasta aqui: {}/{}", t.ok, t.total);

    // [3] cross-check solver vs brute force independiente
    println!("[3/6] cross-check vs brute force (mapas 5x4 aleatorios)...");
    let mut rng = Rng::new(0xC0FFEE);
    let mut made = 0usize;
    for k in 0..15usize {
        let (text, mfuel) = match random_tiny(&mut rng) {
            Some(v) => v,
            None => continue,
        };
        let m = match parse_map(&text) {
            Ok(m) => m,
            Err(e) => {
                t.expect(false, &format!("tiny {}: mapa generado invalido: {}", k, e));
                continue;
            }
        };
        let b = brute(&m, mfuel);
        match solve(&m, mfuel, true) {
            Ok(Some(s)) => {
                made += 1;
                t.expect(
                    Some(s.cost) == b,
                    &format!("tiny {}: COST {} vs brute {:?}", k, s.cost, b),
                );
                match replay(&m, mfuel, &s.moves) {
                    Ok(c) => t.expect(c == s.cost, &format!("tiny {}: replay {} != COST {}", k, c, s.cost)),
                    Err(e) => t.expect(false, &format!("tiny {}: PATH invalida: {}", k, e)),
                }
            }
            Ok(None) => {
                made += 1;
                t.expect(
                    b.is_none(),
                    &format!("tiny {}: solver UNREACHABLE pero brute {:?}", k, b),
                );
            }
            Err(e) => t.expect(false, &format!("tiny {}: solve error: {}", k, e)),
        }
    }
    t.expect(made >= 12, "cross-check: se generaron suficientes mapas");
    println!("  mapas cross-checkeados: {}, casos hasta aqui: {}/{}", made, t.ok, t.total);

    // [4] CLI
    println!("[4/6] CLI (--solve-file / --gen / exit codes)...");
    let exe = std::env::current_exe().unwrap_or_else(|_| std::path::PathBuf::from("wayfarer.exe"));
    let dir = std::env::temp_dir().join(format!("wayfarer-selftest-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let f_a = dir.join("map_a.txt");
    let f_u = dir.join("map_g1.txt");
    let f_i = dir.join("invalid.txt");
    let _ = std::fs::write(&f_a, MAP_A);
    let _ = std::fs::write(&f_u, MAP_G1);
    let _ = std::fs::write(&f_i, "3 2 9 0 3\nS#G\n..X\n");
    let a_str = f_a.to_str().unwrap().to_string();
    let u_str = f_u.to_str().unwrap().to_string();
    let i_str = f_i.to_str().unwrap().to_string();

    let (code, out, err) = cli(&exe, &["--solve-file", a_str.as_str()]);
    t.expect(code == 0, &format!("CLI: MAP_A exit {} ({})", code, err.trim()));
    if code == 0 {
        match parse_cli_solution(&out) {
            Some((cost, path)) => {
                t.expect(cost == 6, &format!("CLI: MAP_A COST {} (esperado 6)", cost));
                match replay(&parse_map(MAP_A).unwrap(), 9, &path) {
                    Ok(c) => t.expect(c == cost, &format!("CLI: MAP_A replay(PATH)={} != COST {}", c, cost)),
                    Err(e) => t.expect(false, &format!("CLI: MAP_A PATH invalida: {}", e)),
                }
            }
            None => t.expect(false, "CLI: MAP_A salida sin COST/PATH bien formados"),
        }
    }
    let (code, out, _) = cli(&exe, &["--solve-file", u_str.as_str()]);
    t.expect(
        code == 0 && out == "UNREACHABLE\n",
        &format!("CLI: MAP_G1 exit {} salida {:?}", code, out),
    );
    let (code, _, err) = cli(&exe, &["--solve-file", i_str.as_str()]);
    t.expect(code == 2, &format!("CLI: mapa invalido exit {} ({})", code, err.trim()));
    let (code, _, _) = cli(&exe, &["--solve-file", "C:/no/existe/wayfarer-x.txt"]);
    t.expect(code == 2, &format!("CLI: archivo inexistente exit {}", code));
    let (code, _, _) = cli(&exe, &[]);
    t.expect(code == 1, &format!("CLI: sin argumentos exit {}", code));
    let (code, _, _) = cli(&exe, &["--bogus"]);
    t.expect(code == 1, &format!("CLI: flag desconocido exit {}", code));
    let (code, _, _) = cli(&exe, &["--gen", "0"]);
    t.expect(code == 1, &format!("CLI: --gen 0 exit {}", code));
    let (code, _, _) = cli(&exe, &["--gen", "abc"]);
    t.expect(code == 1, &format!("CLI: --gen abc exit {}", code));
    let (code, out, err) = cli(&exe, &["--gen", "1"]);
    t.expect(code == 0, &format!("CLI: --gen 1 exit {} ({})", code, err.trim()));
    if code == 0 {
        match parse_map(&out) {
            Ok(m) => {
                gen_checks(&mut t, &m, 1);
            }
            Err(e) => t.expect(false, &format!("CLI: --gen 1 imprimio un mapa invalido: {}", e)),
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
    println!("  casos hasta aqui: {}/{}", t.ok, t.total);

    // [5] garantias del generador, seeds 1..=200
    println!("[5/6] garantias del generador, seeds 1..=200...");
    let mut cmin = u64::MAX;
    let mut cmax = 0u64;
    let mut csum = 0u64;
    let mut ncost = 0u64;
    let mut gmax_ms = 0u128;
    let mut gsum_ms = 0u128;
    for seed in 1..=200u64 {
        if seed % 50 == 1 {
            println!("  seed {}...", seed);
        }
        let tg = Instant::now();
        let text = match generate(seed) {
            Ok(x) => x,
            Err(e) => {
                t.expect(false, &format!("seed {}: generate fallo: {}", seed, e));
                continue;
            }
        };
        let dms = tg.elapsed().as_millis();
        if dms > gmax_ms {
            gmax_ms = dms;
        }
        gsum_ms += dms;
        t.expect(
            dms <= 250,
            &format!("seed {}: generacion {} ms (tope 250)", seed, dms),
        );
        let text2 = match generate(seed) {
            Ok(x) => x,
            Err(e) => {
                t.expect(false, &format!("seed {}: re-generate fallo: {}", seed, e));
                continue;
            }
        };
        t.expect(text == text2, &format!("seed {}: generate no es determinista", seed));
        match parse_map(&text) {
            Ok(m) => {
                if let Some(c) = gen_checks(&mut t, &m, seed) {
                    cmin = cmin.min(c);
                    cmax = cmax.max(c);
                    csum += c;
                    ncost += 1;
                }
            }
            Err(e) => t.expect(false, &format!("seed {}: mapa impreso invalido: {}", seed, e)),
        }
    }
    t.expect(ncost == 200, &format!("seeds verificadas: {} de 200", ncost));
    println!("  casos hasta aqui: {}/{}", t.ok, t.total);

    // [6] resumen
    println!("[6/6] resumen");
    println!("SELFTEST RESUMEN:");
    println!(
        "  casos: {} ejecutados, {} ok, {} fallos",
        t.total,
        t.ok,
        t.fails.len()
    );
    if ncost > 0 {
        println!(
            "  seeds 1..=200: {} mapas, COST min {}, prom {:.1}, max {}",
            ncost,
            cmin,
            csum as f64 / ncost as f64,
            cmax
        );
    }
    println!(
        "  generacion: max {} ms, prom {:.1} ms por seed",
        gmax_ms,
        gsum_ms as f64 / 200.0
    );
    println!("  tiempo total del selftest: {} ms", t0.elapsed().as_millis());
    if t.fails.is_empty() {
        println!("SELFTEST OK");
        0
    } else {
        println!("SELFTEST FALLO:");
        for f in &t.fails {
            println!("  - {}", f);
        }
        1
    }
}
