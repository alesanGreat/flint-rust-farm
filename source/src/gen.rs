// Generador de mapas con garantias (seccion 4 de TASK.md).
//
// Toda la aleatoriedad sale de un SplitMix64 sembrado unicamente con la seed:
// la salida es identica en cualquier maquina. El layout se construye asi:
//   1. interior aleatorio (10% muros, resto digitos caros 7-9),
//   2. S a la izquierda, G a la derecha y un par de portales 'a' en filas
//      separadas (|ay1-ay2| >= h/3) para que cruzar el portal ahorre camino,
//   3. 2 o 3 estaciones F: una cerca de S, una cerca del portal de salida y
//      una extra al 60%,
//   4. se talla una caminata S->G con digitos caros (6-9 al 85%) y LUEGO
//      rutas baratas S->portal y portal->G (digitos 1-5 al 80%), que pisan a
//      la caminata donde se cruzan.
// Despues se elige el MAXFUEL mas grande cuyo costo optimo sigue siendo
// ESTRICTAMENTE mayor que c99 (el costo con combustible ilimitado): publicado
// con ese MAXFUEL el combustible importa por construccion, y como c99 esta en
// [40, 220], el costo publicado queda en (c99, 260], dentro de la ventana
// 40..260 exigida. Tapiar los portales rompe la ruta barata: queda la caminata
// tallada (digamos ~300) o el mapa queda inalcanzable; en ambos casos el costo
// tapiado es estrictamente mayor o no hay solucion.

use crate::map::classify_grid;
use crate::solve::solve;

pub struct Rng {
    state: u64,
}

impl Rng {
    pub fn new(seed: u64) -> Rng {
        Rng {
            state: seed.wrapping_add(0x9E3779B97F4A7C15),
        }
    }
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E3779B97F4A7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58476D1CE4E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D049BB133111EB);
        z ^ (z >> 31)
    }
    pub fn below(&mut self, n: u64) -> u64 {
        self.next_u64() % n
    }
    pub fn between(&mut self, a: u64, b: u64) -> u64 {
        a + self.below(b - a + 1)
    }
    pub fn pct(&mut self, num: u64, den: u64) -> bool {
        self.below(den) < num
    }
}

struct Layout {
    w: usize,
    h: usize,
    refuel: u64,
    turn: u64,
    grid: Vec<u8>,
}

fn f_ok(g: &[u8], i: usize) -> bool {
    !matches!(g[i], b'S' | b'G' | b'F' | b'a'..=b'e')
}

// Coloca una 'F' en (x, y) o, si esa celda esta ocupada por S/G/F/portal, en la
// celda reemplazable mas cercana (distancia Manhattan, barrido determinista).
fn put_f(g: &mut [u8], w: usize, h: usize, x: usize, y: usize) {
    let target = y * w + x;
    if f_ok(g, target) {
        g[target] = b'F';
        return;
    }
    let mut best_i = usize::MAX;
    let mut best_d = usize::MAX;
    for yy in 1..h - 1 {
        for xx in 1..w - 1 {
            let i = yy * w + xx;
            if !f_ok(g, i) {
                continue;
            }
            let d = xx.abs_diff(x) + yy.abs_diff(y);
            if d < best_d {
                best_d = d;
                best_i = i;
            }
        }
    }
    if best_i != usize::MAX {
        g[best_i] = b'F';
    }
}

// Tallar un pasillo de from a to: cada celda pisada (salvo S/G/F/portales, que
// son transitables de todos modos) recibe un digito. cheap = ruta barata
// (digitos 1-5 al 80%), si no caminata cara (digitos 6-9 al 85%).
fn carve(rng: &mut Rng, g: &mut [u8], w: usize, h: usize, from: (usize, usize), to: (usize, usize), cheap: bool) {
    let (mut x, mut y) = (from.0 as i64, from.1 as i64);
    let (tx, ty) = (to.0 as i64, to.1 as i64);
    for _ in 0..2 * (w + h) {
        if x == tx && y == ty {
            return;
        }
        let go_x = if x == tx {
            false
        } else if y == ty {
            true
        } else {
            rng.pct(1, 2)
        };
        if go_x {
            x += if tx > x { 1 } else { -1 };
        } else {
            y += if ty > y { 1 } else { -1 };
        }
        let i = y as usize * w + x as usize;
        if !f_ok(g, i) {
            continue;
        }
        g[i] = if cheap {
            if rng.pct(4, 5) {
                b'0' + rng.between(1, 5) as u8
            } else {
                b'0' + rng.between(6, 9) as u8
            }
        } else if rng.pct(17, 20) {
            b'0' + rng.between(6, 9) as u8
        } else {
            b'0' + rng.between(1, 5) as u8
        };
    }
}

fn adj_row(rng: &mut Rng, r: usize, h: usize) -> usize {
    let lo = (r as i64 - 1).max(2);
    let hi = (h as i64 - 3).min(r as i64 + 1);
    rng.between(lo as u64, hi as u64) as usize
}

fn build_layout(rng: &mut Rng) -> Option<Layout> {
    let w = rng.between(18, 24) as usize;
    let h = rng.between(14, 18) as usize;
    let refuel = rng.between(3, 20);
    let turn = rng.between(1, 8);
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
            g[y * w + x] = if r < 10 {
                b'#'
            } else {
                b'0' + rng.between(7, 9) as u8
            };
        }
    }
    let sy = rng.between(2, h as u64 - 3) as usize;
    let gy = rng.between(2, h as u64 - 3) as usize;
    let ay1 = rng.between(2, h as u64 - 3) as usize;
    let min_d = (h as u64) / 3;
    let cands: Vec<usize> = (2..=(h - 3))
        .filter(|r| (*r as u64).abs_diff(ay1 as u64) >= min_d)
        .collect();
    if cands.is_empty() {
        return None;
    }
    let ay2 = cands[rng.below(cands.len() as u64) as usize];
    let ax1 = rng.between(2, 4) as usize;
    let ax2 = w - 1 - rng.between(2, 4) as usize;
    g[sy * w + 1] = b'S';
    g[gy * w + (w - 2)] = b'G';
    g[ay1 * w + ax1] = b'a';
    g[ay2 * w + ax2] = b'a';
    let f1y = adj_row(rng, sy, h);
    put_f(&mut g, w, h, 2, f1y);
    let f2y = adj_row(rng, ay2, h);
    put_f(&mut g, w, h, w - 3, f2y);
    if rng.pct(3, 5) {
        put_f(&mut g, w, h, w / 2, h - 3);
    }
    // primero la caminata cara, despues las rutas baratas del portal
    carve(rng, &mut g, w, h, (1, sy), (w - 2, gy), false);
    carve(rng, &mut g, w, h, (1, sy), (ax1, ay1), true);
    carve(rng, &mut g, w, h, (ax2, ay2), (w - 2, gy), true);
    Some(Layout {
        w,
        h,
        refuel,
        turn,
        grid: g,
    })
}

fn render(lay: &Layout, max_fuel: u64) -> String {
    let mut out = String::new();
    out.push_str(&format!(
        "{} {} {} {} {}\n",
        lay.w, lay.h, max_fuel, lay.refuel, lay.turn
    ));
    for y in 0..lay.h {
        for x in 0..lay.w {
            out.push(lay.grid[y * lay.w + x] as char);
        }
        out.push('\n');
    }
    out
}

// Genera el mapa de una seed. Devuelve Err solo si agota los 200 intentos
// (no se ha observado nunca; cada intento varia el layout de forma
// determinista a partir de la seed).
pub fn generate(seed: u64) -> Result<String, String> {
    let base = seed ^ 0x9E3779B97F4A7C15;
    for attempt in 0..200u64 {
        let mut rng = Rng::new(base ^ attempt.wrapping_mul(0x2545F4914F6CDD1D));
        let lay = match build_layout(&mut rng) {
            Some(l) => l,
            None => continue,
        };
        let map = match classify_grid(lay.w, lay.h, 1, lay.refuel, lay.turn, &lay.grid) {
            Ok(m) => m,
            Err(_) => continue,
        };
        if map.count_f() < 2 || map.portal_pairs() < 1 {
            continue;
        }
        // costo optimo con combustible practicamente ilimitado
        let c99 = match solve(&map, 9999, false) {
            Ok(Some(s)) => s.cost,
            _ => continue,
        };
        if c99 < 40 || c99 > 220 {
            continue;
        }
        // binds(M): con MAXFUEL=M el optimo es ESTRICTAMENTE peor que c99
        // (o inalcanzable). El costo es no creciente en M, asi que binds es
        // monotona y se puede buscar binariamente el M mas grande atado.
        let binds = |m: u64| -> Result<bool, String> {
            match solve(&map, m, false) {
                Ok(None) => Ok(true),
                Ok(Some(s)) => Ok(s.cost > c99),
                Err(e) => Err(e),
            }
        };
        if !binds(1)? {
            continue;
        }
        let mut lo = 1u64;
        let mut hi = 8u64;
        let mut found = false;
        while hi <= 100_000 {
            if !binds(hi)? {
                found = true;
                break;
            }
            lo = hi;
            hi *= 2;
        }
        if !found {
            continue;
        }
        while hi - lo > 1 {
            let mid = lo + (hi - lo) / 2;
            if binds(mid)? {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let m = lo;
        if m > 999 {
            continue;
        }
        let cp = match solve(&map, m, true) {
            Ok(Some(s)) => s.cost,
            _ => continue,
        };
        if cp <= c99 || cp > 260 {
            continue;
        }
        // tapiar los portales debe encarecer o romper el mapa
        let walled = map.walled_portals();
        let walled_ok = match solve(&walled, m, false) {
            Ok(None) => true,
            Ok(Some(s)) => s.cost > cp,
            Err(_) => false,
        };
        if !walled_ok {
            continue;
        }
        return Ok(render(&lay, m));
    }
    Err(format!(
        "generate: agotados los 200 intentos para la seed {}",
        seed
    ))
}
