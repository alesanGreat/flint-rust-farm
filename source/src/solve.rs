// Solver: A* exacto sobre el estado (posicion, direccion, combustible).
//
// Estado: (pos, dir, t) donde dir es la direccion del ultimo movimiento y t son
// los movimientos desde la ultima recarga (combustible = max_fuel - t). Con
// (pos, dir) solo no basta (el combustible decide que rutas son factibles) y con
// (pos, t) tampoco (el costo del proximo movimiento depende de la direccion).
//
// Tope de la dimension t: un tramo de una ruta optima nunca repite el par
// (pos, dir), porque quitar el bucle no aumenta costo ni consumo; hay
// 4*celdas pares distintos, asi que t nunca necesita pasar de
// min(MAXFUEL, 4*celdas). Con ese tope el espacio sigue siendo EXACTO.
//
// Heuristica: distancia relajada hasta la meta (solo terreno, con teletransportes,
// sin giros ni recargas), admisible y consistente; calculada en map.rs.

use crate::map::{dist_to_goal, replay, Map, DIRS, NO_DIR};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

pub struct Solution {
    pub cost: u64,
    pub moves: Vec<u8>,
}

struct Ctx<'a> {
    map: &'a Map,
    max_fuel: u64,
    t_dim: usize,
    dist: Vec<u64>,
    parent: Option<Vec<u32>>,
    pmv: Option<Vec<u8>>,
    best: Option<(u64, u32, u8)>,
    heap: BinaryHeap<Reverse<(u64, u32)>>,
    hc: Vec<u64>,
}

impl<'a> Ctx<'a> {
    // Expande un estado (dir = NO_DIR solo para el arranque desde S).
    fn expand(&mut self, pred: u32, pos: usize, dir: u8, t: usize, g: u64) {
        let map = self.map;
        if (t as u64) >= self.max_fuel {
            return; // combustible 0: no se puede mover
        }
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
            let mut step = map.tcost[v];
            if dir != NO_DIR && dir != m {
                step += map.turn_cost; // la media vuelta tambien paga una sola vez
            }
            let mut nt = t + 1;
            if map.is_f[v] {
                step += map.refuel_cost; // cobra siempre, aunque el tanque este lleno
                nt = 0;
            }
            let ng = g + step;
            if map.is_g[v] {
                if self.best.map_or(true, |b| ng < b.0) {
                    self.best = Some((ng, pred, m));
                }
                continue;
            }
            if nt >= self.t_dim {
                // Tramo con bucle: nunca esta en una ruta optima (nota del tope).
                continue;
            }
            let land = if map.pair[v] != v { map.pair[v] } else { v };
            let hv = self.hc[land];
            if hv == u64::MAX {
                continue; // desde aqui no se llega a ninguna meta
            }
            if let Some(b) = self.best {
                if ng + hv >= b.0 {
                    continue; // no puede mejorar la respuesta ya encontrada
                }
            }
            let nidx = (land * 4 + m as usize) * self.t_dim + nt;
            if ng < self.dist[nidx] {
                self.dist[nidx] = ng;
                if let Some(p) = self.parent.as_mut() {
                    p[nidx] = pred;
                }
                if let Some(p) = self.pmv.as_mut() {
                    p[nidx] = m;
                }
                self.heap.push(Reverse((ng + hv, nidx as u32)));
            }
        }
    }
}

// Devuelve Ok(None) si no hay ruta a ninguna meta. El costo es el minimo exacto.
// Con need_path reconstruye la ruta y la RE-VERIFICA con replay antes de
// devolverla: cualquier desacuerdo es un bug interno y sale como Err.
pub fn solve(map: &Map, max_fuel: u64, need_path: bool) -> Result<Option<Solution>, String> {
    let cells = map.w * map.h;
    let t_dim = (max_fuel.min(4 * cells as u64) + 1) as usize;
    let n_states = cells * 4 * t_dim;
    if n_states >= u32::MAX as usize {
        return Err("espacio de estados demasiado grande".to_string());
    }
    let mut ctx = Ctx {
        map,
        max_fuel,
        t_dim,
        dist: vec![u64::MAX; n_states],
        parent: if need_path {
            Some(vec![u32::MAX; n_states])
        } else {
            None
        },
        pmv: if need_path {
            Some(vec![255u8; n_states])
        } else {
            None
        },
        best: None,
        heap: BinaryHeap::new(),
        hc: dist_to_goal(map),
    };
    ctx.expand(u32::MAX, map.start, NO_DIR, 0, 0);
    while let Some(Reverse((f, idx))) = ctx.heap.pop() {
        if let Some(b) = ctx.best {
            if f >= b.0 {
                break; // todo lo pendiente es peor o igual que lo ya encontrado
            }
        }
        let g = ctx.dist[idx as usize];
        if g == u64::MAX {
            continue;
        }
        let t = idx as usize % t_dim;
        let q = idx as usize / t_dim;
        let dir = (q % 4) as u8;
        let pos = q / 4;
        if g + ctx.hc[pos] != f {
            continue; // entrada obsoleta de la cola
        }
        ctx.expand(idx, pos, dir, t, g);
    }
    let (cost, pred, mv) = match ctx.best {
        None => return Ok(None),
        Some(b) => b,
    };
    if !need_path {
        return Ok(Some(Solution {
            cost,
            moves: Vec::new(),
        }));
    }
    let mut path = vec![mv];
    let mut cur = pred;
    while cur != u32::MAX {
        let i = cur as usize;
        path.push(ctx.pmv.as_ref().unwrap()[i]);
        cur = ctx.parent.as_ref().unwrap()[i];
    }
    path.reverse();
    let sol = Solution { cost, moves: path };
    match replay(map, max_fuel, &sol.moves) {
        Ok(c) if c == cost => Ok(Some(sol)),
        Ok(c) => Err(format!(
            "verificacion interna: replay={} pero COST={}",
            c, cost
        )),
        Err(e) => Err(format!("verificacion interna: ruta invalida ({})", e)),
    }
}
