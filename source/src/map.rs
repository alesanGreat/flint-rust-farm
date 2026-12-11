// Modelo del mapa (seccion 1 de TASK.md): parseo estricto y simulador de rutas.
// El simulador (replay) es una implementacion independiente de las reglas de la
// seccion 2: todo costo que afirma el solver se re-verifica contra el.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

// U, D, L, R: deltas (dx, dy).
pub const DIRS: [(isize, isize); 4] = [(0, -1), (0, 1), (-1, 0), (1, 0)];
pub const DIR_CHARS: [char; 4] = ['U', 'D', 'L', 'R'];
pub const NO_DIR: u8 = 4;

pub struct Map {
    pub w: usize,
    pub h: usize,
    pub max_fuel: u64,
    pub refuel_cost: u64,
    pub turn_cost: u64,
    pub wall: Vec<bool>,
    pub tcost: Vec<u64>,
    pub is_f: Vec<bool>,
    pub is_g: Vec<bool>,
    pub pair: Vec<usize>,
    pub start: usize,
}

impl Map {
    pub fn cells(&self) -> usize {
        self.w * self.h
    }

    pub fn count_f(&self) -> usize {
        self.is_f.iter().filter(|f| **f).count()
    }

    pub fn portal_pairs(&self) -> usize {
        let mut n = 0;
        for i in 0..self.pair.len() {
            if self.pair[i] > i {
                n += 1;
            }
        }
        n
    }

    pub fn with_fuel(&self, max_fuel: u64) -> Map {
        Map {
            w: self.w,
            h: self.h,
            max_fuel,
            refuel_cost: self.refuel_cost,
            turn_cost: self.turn_cost,
            wall: self.wall.clone(),
            tcost: self.tcost.clone(),
            is_f: self.is_f.clone(),
            is_g: self.is_g.clone(),
            pair: self.pair.clone(),
            start: self.start,
        }
    }

    pub fn walled_portals(&self) -> Map {
        let mut m = self.with_fuel(self.max_fuel);
        for i in 0..m.pair.len() {
            if m.pair[i] != i {
                m.wall[i] = true;
                m.pair[i] = i;
            }
        }
        m
    }
}

// Clasifica una grilla de caracteres. Lo usan tanto el parser de archivos como
// el generador (que construye la grilla directamente).
pub fn classify_grid(
    w: usize,
    h: usize,
    max_fuel: u64,
    refuel_cost: u64,
    turn_cost: u64,
    grid: &[u8],
) -> Result<Map, String> {
    let n = w * h;
    let mut map = Map {
        w,
        h,
        max_fuel,
        refuel_cost,
        turn_cost,
        wall: vec![false; n],
        tcost: vec![0; n],
        is_f: vec![false; n],
        is_g: vec![false; n],
        pair: vec![0; n],
        start: 0,
    };
    for i in 0..n {
        map.pair[i] = i;
    }
    let mut portal_cnt = [0usize; 5];
    let mut portal_at = [0usize; 5];
    let mut n_start = 0usize;
    let mut n_goal = 0usize;
    let mut start = 0usize;
    for y in 0..h {
        for x in 0..w {
            let i = y * w + x;
            let c = grid[i];
            match c {
                b'#' => map.wall[i] = true,
                b'.' => {}
                b'1'..=b'9' => map.tcost[i] = (c - b'0') as u64,
                b'S' => {
                    n_start += 1;
                    start = i;
                }
                b'G' => {
                    n_goal += 1;
                    map.is_g[i] = true;
                }
                b'F' => map.is_f[i] = true,
                b'a'..=b'e' => {
                    let p = (c - b'a') as usize;
                    if portal_cnt[p] == 0 {
                        portal_at[p] = i;
                    } else if portal_cnt[p] == 1 {
                        map.pair[portal_at[p]] = i;
                        map.pair[i] = portal_at[p];
                    }
                    portal_cnt[p] += 1;
                }
                _ => {
                    return Err(format!(
                        "celda ({},{}) tiene el caracter invalido '{}'",
                        x + 1,
                        y + 1,
                        c as char
                    ))
                }
            }
        }
    }
    if n_start != 1 {
        return Err(format!("debe haber exactamente una 'S' (hay {})", n_start));
    }
    if n_goal == 0 {
        return Err("debe haber al menos una 'G'".to_string());
    }
    for p in 0..5 {
        if portal_cnt[p] != 0 && portal_cnt[p] != 2 {
            return Err(format!(
                "el portal '{}' aparece {} veces (debe ser 0 o 2)",
                (b'a' + p as u8) as char,
                portal_cnt[p]
            ));
        }
    }
    map.start = start;
    Ok(map)
}

pub fn parse_map(text: &str) -> Result<Map, String> {
    let mut lines: Vec<&str> = text
        .split('\n')
        .map(|l| l.strip_suffix('\r').unwrap_or(l))
        .collect();
    while let Some(&"") = lines.last() {
        lines.pop();
    }
    if lines.is_empty() {
        return Err("mapa vacio".to_string());
    }
    let head: Vec<&str> = lines[0].split_whitespace().collect();
    if head.len() != 5 {
        return Err(format!(
            "cabecera: se esperaban 'W H MAXFUEL REFUEL_COST TURN_COST', hay {} campos",
            head.len()
        ));
    }
    let mut vals = [0i64; 5];
    let names = ["W", "H", "MAXFUEL", "REFUEL_COST", "TURN_COST"];
    let ranges = [(2, 64), (2, 64), (1, 999), (0, 1000), (0, 1000)];
    for i in 0..5 {
        vals[i] = head[i]
            .parse::<i64>()
            .map_err(|_| format!("cabecera: {} no es un entero ('{}')", names[i], head[i]))?;
        if vals[i] < ranges[i].0 || vals[i] > ranges[i].1 {
            return Err(format!(
                "cabecera: {}={} fuera de rango ({}..={})",
                names[i],
                vals[i],
                ranges[i].0,
                ranges[i].1
            ));
        }
    }
    let (w, h) = (vals[0] as usize, vals[1] as usize);
    if lines.len() != h + 1 {
        return Err(format!(
            "se esperaban {} filas de mapa, hay {}",
            h,
            lines.len() - 1
        ));
    }
    let mut grid = vec![0u8; w * h];
    for y in 0..h {
        let row = lines[1 + y].as_bytes();
        if row.len() != w {
            return Err(format!(
                "la fila {} mide {} caracteres, se esperaban {}",
                y + 1,
                row.len(),
                w
            ));
        }
        grid[y * w..(y + 1) * w].copy_from_slice(row);
    }
    classify_grid(w, h, vals[2] as u64, vals[3] as u64, vals[4] as u64, &grid)
}

// Simula una ruta bajo las reglas de la seccion 2 y devuelve su costo total.
// Implementacion de referencia: rechaza movimientos invalidos, movimientos sin
// combustible y rutas que no terminan entrando en una 'G'.
pub fn replay(map: &Map, max_fuel: u64, moves: &[u8]) -> Result<u64, String> {
    let w = map.w;
    let h = map.h;
    let mut pos = map.start;
    let mut dir: u8 = NO_DIR;
    let mut fuel = max_fuel;
    let mut cost: u64 = 0;
    for (i, &m) in moves.iter().enumerate() {
        if m > 3 {
            return Err(format!("movimiento {}: codigo invalido", i + 1));
        }
        if fuel == 0 {
            return Err(format!("movimiento {}: sin combustible", i + 1));
        }
        let (dx, dy) = DIRS[m as usize];
        let nx = (pos % w) as isize + dx;
        let ny = (pos / w) as isize + dy;
        if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
            return Err(format!("movimiento {}: fuera del mapa", i + 1));
        }
        let v = ny as usize * w + nx as usize;
        if map.wall[v] {
            return Err(format!("movimiento {}: muro", i + 1));
        }
        fuel -= 1;
        cost += map.tcost[v];
        if dir != NO_DIR && dir != m {
            cost += map.turn_cost;
        }
        dir = m;
        if map.is_g[v] {
            if i + 1 != moves.len() {
                return Err("la ruta sigue despues de entrar en la meta".to_string());
            }
            return Ok(cost);
        }
        if map.is_f[v] {
            cost += map.refuel_cost;
            fuel = max_fuel;
            pos = v;
        } else if map.pair[v] != v {
            pos = map.pair[v];
        } else {
            pos = v;
        }
    }
    Err("la ruta no alcanza la meta".to_string())
}

// Costo minimo "relajado" de cada celda hasta la meta: solo suma terreno, sin
// giros ni recargas, pero SI respeta los teletransportes. Es cota inferior
// admisible del costo restante y consistente para el A* de solve.rs.
pub fn dist_to_goal(map: &Map) -> Vec<u64> {
    let w = map.w;
    let h = map.h;
    let n = w * h;
    let mut rev: Vec<Vec<(usize, u64)>> = vec![Vec::new(); n];
    for y in 0..h {
        for x in 0..w {
            let u = y * w + x;
            if map.wall[u] {
                continue;
            }
            for &(dx, dy) in DIRS.iter() {
                let nx = x as isize + dx;
                let ny = y as isize + dy;
                if nx < 0 || ny < 0 || nx >= w as isize || ny >= h as isize {
                    continue;
                }
                let v = ny as usize * w + nx as usize;
                if map.wall[v] {
                    continue;
                }
                let to = if map.is_g[v] {
                    v
                } else if map.pair[v] != v {
                    map.pair[v]
                } else {
                    v
                };
                rev[to].push((u, map.tcost[v]));
            }
        }
    }
    let mut dist = vec![u64::MAX; n];
    let mut heap: BinaryHeap<Reverse<(u64, usize)>> = BinaryHeap::new();
    for i in 0..n {
        if map.is_g[i] {
            dist[i] = 0;
            heap.push(Reverse((0, i)));
        }
    }
    while let Some(Reverse((d, u))) = heap.pop() {
        if dist[u] != d {
            continue;
        }
        for &(from, wt) in rev[u].iter() {
            let nd = d + wt;
            if nd < dist[from] {
                dist[from] = nd;
                heap.push(Reverse((nd, from)));
            }
        }
    }
    dist
}
