use glam::{Affine3A, Vec2, Vec3};
use rrender_model::Aabb;
use rrender_model::articulation::JointKind;

use super::{Assembly, Built, ExplodeHint};

const GRID: usize = 24;
const SPREAD: f32 = 1.6;
const CHUNK: usize = 256;
const PUSH: f32 = 0.6;

impl Assembly {
    pub fn explode(&self, built: &Built, links: &[Affine3A]) -> Vec<Vec3> {
        let n = built.members.len();
        let bodies: Vec<Body> = built
            .members
            .iter()
            .map(|bm| {
                Body::new(bm.pieces.iter().map(|&p| {
                    let piece = &built.part.pieces[p];
                    (&*piece.mesh, links.get(piece.link).copied().unwrap_or(Affine3A::IDENTITY) * piece.at)
                }))
            })
            .collect();
        let size = bodies.iter().fold(Aabb::EMPTY, |b, body| b.union(body.bounds));
        let size = if size.is_empty() { 0.0 } else { (size.max - size.min).length() };
        let mut index = vec![usize::MAX; self.members.len()];
        for (i, bm) in built.members.iter().enumerate() {
            index[bm.member] = i;
        }
        let mut ancestors: Vec<Vec<bool>> = Vec::with_capacity(n);
        let mut direct: Vec<Vec<usize>> = Vec::with_capacity(n);
        for bm in &built.members {
            let (mut mine, mut near) = (vec![false; n], Vec::new());
            let mut stack: Vec<(usize, bool)> = self.members[bm.member].after.iter().map(|&m| (m, true)).collect();
            let mut seen = vec![false; self.members.len()];
            while let Some((m, nearest)) = stack.pop() {
                if std::mem::replace(&mut seen[m], true) {
                    continue;
                }
                let present = index[m] != usize::MAX;
                if present {
                    mine[index[m]] = true;
                    if nearest {
                        near.push(index[m]);
                    }
                }
                stack.extend(self.members[m].after.iter().map(|&a| (a, nearest && !present)));
            }
            ancestors.push(mine);
            direct.push(near);
        }
        let solid = |i: usize| !bodies[i].tris.is_empty();
        let anchor: Vec<bool> = (0..n)
            .map(|i| {
                let d = diagonal(&bodies[i].bounds);
                !direct[i].is_empty()
                    && d >= 0.5 * size
                    && direct[i].iter().all(|&a| direct[a].is_empty() && diagonal(&bodies[a].bounds) < 0.25 * d)
            })
            .collect();
        let hint = |i: usize| self.explode_hints.iter().find(|(m, _)| *m == built.members[i].member).map(|&(_, h)| h);

        let slides: Vec<Option<Vec<Vec3>>> = (0..n)
            .map(|i| {
                let link = built.members[i].link;
                if (0..n).any(|a| ancestors[i][a] && built.members[a].link == link) {
                    return None;
                }
                let j = built.part.articulation.joints.iter().find(|j| j.child == link && matches!(j.kind, JointKind::Prismatic))?;
                let axis = links.get(j.parent).copied().unwrap_or(Affine3A::IDENTITY).transform_vector3(j.axis).normalize_or_zero();
                let (lo, hi) = (-j.limits.start, j.limits.end);
                Some(if hi > 1.5 * lo {
                    vec![axis]
                } else if lo > 1.5 * hi {
                    vec![-axis]
                } else {
                    vec![axis, -axis]
                })
            })
            .collect();
        let pad = 0.002 * size;
        let mut guide = vec![false; n];
        for s in (0..n).filter(|&s| slides[s].is_some()) {
            let mut frontier = vec![s];
            while let Some(f) = frontier.pop() {
                for &g in &direct[f] {
                    let (gb, fb, sb) = (bodies[g].bounds, bodies[f].bounds, bodies[s].bounds);
                    let contains = gb.min.cmple(sb.min).all() && gb.max.cmpge(sb.max).all();
                    if !guide[g] && built.members[g].link == 0 && touches(&gb, &fb, pad) && !contains {
                        guide[g] = true;
                        frontier.push(g);
                    }
                }
            }
        }
        let mut unit: Vec<usize> = (0..n).collect();
        let top: Vec<&std::ops::Range<usize>> =
            self.groups.iter().filter(|g| !self.groups.iter().any(|o| o != *g && o.start <= g.start && g.end <= o.end)).collect();
        if top.len() > 1 {
            for g in top {
                let members: Vec<usize> =
                    g.clone().map(|m| index[m]).filter(|&i| i != usize::MAX && !guide[i] && hint(i) != Some(ExplodeHint::Stay)).collect();
                if let Some(&first) = members.first() {
                    for &i in &members {
                        unit[i] = first;
                    }
                }
            }
        }
        let units: Vec<Vec<usize>> = {
            let mut units = vec![Vec::new(); n];
            for i in 0..n {
                units[unit[i]].push(i);
            }
            units
        };
        let unit_body: Vec<Option<Body>> =
            (0..n).map(|i| (units[i].len() > 1).then(|| Body::merged(units[i].iter().map(|&k| &bodies[k])))).collect();
        let body_of = |i: usize| unit_body[i].as_ref().unwrap_or(&bodies[i]);

        let mut moves: Vec<Move> = Vec::with_capacity(n);
        let mut out1 = vec![Vec3::ZERO; n];
        for i in 0..n {
            if unit[i] != i {
                moves.push(Move::with(unit[i]));
                out1[i] = out1[unit[i]];
                continue;
            }
            let mine = &units[i];
            let standing: Vec<usize> = (0..n).filter(|&a| anchor[a] && direct[a].contains(&i)).collect();
            let below: Vec<usize> = if standing.is_empty() {
                (0..n).filter(|&a| unit[a] != i && mine.iter().any(|&k| ancestors[k][a]) && solid(a)).collect()
            } else {
                standing.clone()
            };
            let body = body_of(i);
            if below.is_empty() || body.tris.is_empty() || anchor[i] {
                moves.push(Move::stay());
                continue;
            }
            let deps: Vec<usize> = if standing.is_empty() {
                mine.iter().flat_map(|&k| direct[k].iter().copied()).filter(|&a| unit[a] != i && solid(a)).collect()
            } else {
                standing
            };
            let largest = |a: &usize, b: &usize| diagonal(&bodies[*a].bounds).total_cmp(&diagonal(&bodies[*b].bounds));
            let earlier = |list: &[usize]| list.iter().copied().filter(|&a| a < i || anchor[a]).max_by(largest);
            let Some(on) = earlier(&deps).or_else(|| earlier(&below)) else {
                moves.push(Move::stay());
                continue;
            };
            if guide[i] || hint(i) == Some(ExplodeHint::Stay) {
                moves.push(Move::with(on));
                out1[i] = out1[on];
                continue;
            }
            let shifts: Vec<Vec3> = below.iter().map(|&a| out1[a] - out1[on]).collect();
            let away = {
                let deps = deps.iter().fold(Aabb::EMPTY, |b, &a| b.union(bodies[a].bounds));
                if deps.is_empty() { Vec3::ZERO } else { (body.bounds.center() - deps.center()).normalize_or_zero() }
            };
            let frame = links.get(built.members[i].link).copied().unwrap_or(Affine3A::IDENTITY) * built.members[i].at;
            let slide = mine.iter().find_map(|&k| slides[k].clone());
            let dirs: Vec<Vec3> = match (hint(i), slide) {
                (Some(ExplodeHint::Along(d)), _) => {
                    vec![links.first().copied().unwrap_or(Affine3A::IDENTITY).transform_vector3(d).normalize_or_zero()]
                }
                (_, Some(ways)) => ways,
                _ => {
                    let mut dirs: Vec<Vec3> = Vec::with_capacity(12);
                    for axis in
                        [Vec3::X, Vec3::Y, Vec3::Z, frame.matrix3.x_axis.into(), frame.matrix3.y_axis.into(), frame.matrix3.z_axis.into()]
                    {
                        let axis = axis.normalize_or_zero();
                        for d in [axis, -axis] {
                            if d != Vec3::ZERO && !dirs.iter().any(|e| e.dot(d) > 0.999) {
                                dirs.push(d);
                            }
                        }
                    }
                    dirs
                }
            };
            let looks: Vec<Look> = std::thread::scope(|s| {
                let (below, bodies, shifts) = (&below, &bodies, &shifts);
                let threads: Vec<_> = dirs.iter().map(|&d| s.spawn(move || Look::new(d, body, below, shifts, bodies))).collect();
                threads.into_iter().map(|t| t.join().expect("a look")).collect()
            });
            let score = |look: &Look| {
                look.backed - 2.0 * look.blocked + 0.15 * look.d.dot(away) + 0.1 * look.d.y - 0.5 * look.travel / size.max(1e-6)
            };
            let best = looks.into_iter().max_by(|a, b| score(a).total_cmp(&score(b))).expect("a direction");
            let own = diagonal(&body.bounds);
            let gap = (0.5 * own + 0.02 * size).min(0.06 * size + 0.3 * own.min(0.2 * size));
            let reach = below
                .iter()
                .zip(&best.reach)
                .zip(&shifts)
                .filter(|((_, r), _)| r.is_finite())
                .map(|((&a, &r), s)| (a, r - best.back - s.dot(best.d)))
                .collect();
            let m = Move { d: best.d, on: Some(on), reach, gap, extra: 0.0, held: false };
            out1[i] = out1[on] + m.d * (m.clear(&out1, out1[on]) + m.gap);
            moves.push(m);
        }

        let offsets = |moves: &[Move], scale: f32| {
            let mut out = vec![Vec3::ZERO; n];
            for (i, m) in moves.iter().enumerate() {
                let base = m.on.map_or(Vec3::ZERO, |p| out[p]);
                out[i] = if m.d == Vec3::ZERO || m.held { base } else { base + m.d * (m.clear(&out, base) + scale * m.gap + m.extra) };
            }
            out
        };
        let extent = |offsets: &[Vec3]| {
            let mut far: Vec<usize> = (0..n).collect();
            far.sort_by(|&a, &b| offsets[b].length_squared().total_cmp(&offsets[a].length_squared()));
            let b = far[n / 30..].iter().fold(Aabb::EMPTY, |b, &i| {
                let (body, o) = (&bodies[i], offsets[i]);
                if body.bounds.is_empty() { b } else { b.union(Aabb { min: body.bounds.min + o, max: body.bounds.max + o }) }
            });
            if b.is_empty() { 0.0 } else { (b.max - b.min).length() }
        };
        let (mut lo, mut hi) = (0.0f32, 1.0f32);
        if extent(&offsets(&moves, hi)) > SPREAD * size {
            for _ in 0..12 {
                let mid = 0.5 * (lo + hi);
                if extent(&offsets(&moves, mid)) > SPREAD * size {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            hi = lo;
        }
        let scale = hi;

        let mut out = offsets(&moves, scale);
        let boxes = |out: &[Vec3]| -> Vec<Aabb> {
            (0..n)
                .map(|i| {
                    let b = body_of(i).bounds;
                    let o = out[i];
                    if b.is_empty() { b } else { Aabb { min: b.min + o - Vec3::splat(pad), max: b.max + o + Vec3::splat(pad) } }
                })
                .collect()
        };
        let start = boxes(&vec![Vec3::ZERO; n]);
        let needs: Vec<Vec<bool>> = (0..n)
            .map(|i| {
                let mut mine = vec![false; if unit[i] == i { n } else { 0 }];
                for &k in units[i].iter().filter(|_| unit[i] == i) {
                    for a in (0..n).filter(|&a| ancestors[k][a]) {
                        mine[unit[a]] = true;
                    }
                }
                mine
            })
            .collect();
        let related = |i: usize, j: usize| needs[i][j] || needs[j][i];
        let mut depth = vec![0usize; n];
        for i in 0..n {
            if let Some(p) = moves[i].on {
                depth[i] = depth[p] + usize::from(moves[i].d != Vec3::ZERO);
            }
        }
        let mut order: Vec<usize> = (0..n).filter(|&i| unit[i] == i && !body_of(i).bounds.is_empty()).collect();
        order.sort_by_key(|&i| (depth[i], i));
        let mut settled: Vec<usize> = Vec::with_capacity(order.len());
        for &i in &order {
            let d = moves[i].d;
            let mut tries = 4 * settled.len();
            let mut k = 0;
            let mut now = boxes(&out);
            while d != Vec3::ZERO && k < settled.len() && tries > 0 {
                let j = settled[k];
                k += 1;
                if related(i, j) {
                    continue;
                }
                let along = |b: &Aabb| {
                    let c = b.center().dot(d);
                    let r = 0.5 * (b.max - b.min).abs().dot(d.abs());
                    (c - r, c + r)
                };
                let ahead = (start[j].center() - start[i].center()).dot(d) > 0.0;
                let mine = if ahead {
                    let from = moves[i].on.map_or(Vec3::ZERO, |p| out[p]) - out[i];
                    now[i].union(Aabb { min: now[i].min + from, max: now[i].max + from })
                } else {
                    now[i]
                };
                if overlap(&mine, &now[j]) <= overlap(&start[i], &start[j]) + 0.05 {
                    continue;
                }
                let dj = moves[j].d;
                let push_j = (along(&now[i]).1 - along(&now[j]).0 + 0.01 * size) / dj.dot(d).max(1e-3);
                let push_i = along(&now[j]).1 - along(&now[i]).0 + 0.01 * size;
                if ahead && !moves[j].held && dj.dot(d) > 0.7 && moves[j].extra + push_j <= PUSH * size {
                    moves[j].extra += push_j;
                } else if !ahead && moves[i].extra + push_i <= PUSH * size {
                    moves[i].extra += push_i;
                } else {
                    moves[i].held = true;
                    out = offsets(&moves, scale);
                    break;
                }
                out = offsets(&moves, scale);
                now = boxes(&out);
                (k, tries) = (0, tries - 1);
            }
            settled.push(i);
        }
        out
    }
}

struct Move {
    d: Vec3,
    on: Option<usize>,
    reach: Vec<(usize, f32)>,
    gap: f32,
    extra: f32,
    held: bool,
}

impl Move {
    fn stay() -> Self {
        Self { d: Vec3::ZERO, on: None, reach: Vec::new(), gap: 0.0, extra: 0.0, held: false }
    }

    fn with(on: usize) -> Self {
        Self { on: Some(on), ..Self::stay() }
    }

    fn clear(&self, out: &[Vec3], base: Vec3) -> f32 {
        self.reach.iter().map(|&(a, r)| r + (out[a] - base).dot(self.d)).fold(0.0, f32::max)
    }
}

fn diagonal(b: &Aabb) -> f32 {
    (b.max - b.min).length()
}

fn touches(a: &Aabb, b: &Aabb, pad: f32) -> bool {
    a.min.cmple(b.max + Vec3::splat(pad)).all() && b.min.cmple(a.max + Vec3::splat(pad)).all()
}

fn overlap(a: &Aabb, b: &Aabb) -> f32 {
    if a.is_empty() || b.is_empty() {
        return 0.0;
    }
    let both = (a.max.min(b.max) - a.min.max(b.min)).max(Vec3::ZERO);
    let volume = |b: &Aabb| (b.max - b.min).max(Vec3::ZERO).element_product();
    both.element_product() / volume(a).min(volume(b)).max(1e-12)
}

struct Body {
    tris: Vec<[Vec3; 3]>,
    chunks: Vec<Aabb>,
    bounds: Aabb,
}

impl Body {
    fn new<'a>(pieces: impl Iterator<Item = (&'a rrender_model::Mesh, Affine3A)>) -> Self {
        let mut tris = Vec::new();
        for (mesh, t) in pieces {
            let p: Vec<Vec3> = mesh.positions.iter().map(|&p| t.transform_point3(p)).collect();
            tris.extend(mesh.indices.as_chunks::<3>().0.iter().map(|i| i.map(|k| p[k as usize])));
        }
        Self::from_tris(tris)
    }

    fn merged<'a>(bodies: impl Iterator<Item = &'a Body>) -> Self {
        Self::from_tris(bodies.flat_map(|b| b.tris.iter().copied()).collect())
    }

    fn from_tris(tris: Vec<[Vec3; 3]>) -> Self {
        let chunks: Vec<Aabb> = tris.chunks(CHUNK).map(|c| Aabb::from_points(c.as_flattened())).collect();
        let bounds = chunks.iter().fold(Aabb::EMPTY, |b, &c| b.union(c));
        Self { tris, chunks, bounds }
    }
}

struct Look {
    d: Vec3,
    blocked: f32,
    backed: f32,
    back: f32,
    reach: Vec<f32>,
    travel: f32,
}

impl Look {
    fn new(d: Vec3, body: &Body, ancestors: &[usize], shifts: &[Vec3], bodies: &[Body]) -> Self {
        let grid = Grid::new(d, body);
        let cells = GRID * GRID;
        let (mut near, mut far) = (vec![f32::INFINITY; cells], vec![f32::NEG_INFINITY; cells]);
        for tri in &body.tris {
            grid.raster(tri, |c, z| {
                near[c] = near[c].min(z);
                far[c] = far[c].max(z);
            });
        }
        let covered: Vec<usize> = (0..cells).filter(|&c| near[c].is_finite()).collect();
        let back = covered.iter().map(|&c| near[c]).fold(f32::INFINITY, f32::min);
        let front = covered.iter().map(|&c| far[c]).fold(f32::NEG_INFINITY, f32::max);
        let extent = (front - back).max(0.0);
        let eps = (0.03 * extent).max(1e-4);
        let reach_behind = (body.bounds.max - body.bounds.min).length() / 6.0 + eps;
        let mut ahead = vec![false; cells];
        let mut behind = vec![f32::INFINITY; cells];
        let mut reach = vec![f32::NEG_INFINITY; ancestors.len()];
        let outline = (grid.lo, grid.lo + grid.cell * GRID as f32);
        for (k, (&a, &shift)) in ancestors.iter().zip(shifts).enumerate() {
            let other = &bodies[a];
            let moved = |b: &Aabb| Aabb { min: b.min + shift, max: b.max + shift };
            let (lo, hi, near_a, far_a) = grid.project(&moved(&other.bounds));
            if lo.cmple(outline.0).all() && hi.cmpge(outline.1).all() && near_a < front && far_a > back {
                reach[k] = far_a;
            }
            let reach = &mut reach[k];
            for (j, chunk) in other.chunks.iter().enumerate() {
                if !grid.overlaps(&moved(chunk)) {
                    continue;
                }
                for tri in &other.tris[j * CHUNK..((j + 1) * CHUNK).min(other.tris.len())] {
                    grid.raster(&tri.map(|p| p + shift), |c, z| {
                        if !near[c].is_finite() {
                            return;
                        }
                        if z > near[c] + eps {
                            ahead[c] = true;
                        }
                        if z > far[c] + eps {
                            return;
                        }
                        *reach = reach.max(z);
                        let gap = near[c] - z;
                        if gap > -eps {
                            behind[c] = behind[c].min(gap);
                        }
                    });
                }
            }
        }
        let share = |count: usize| count as f32 / covered.len().max(1) as f32;
        let blocked = share(covered.iter().filter(|&&c| ahead[c]).count());
        let backed = share(covered.iter().filter(|&&c| behind[c] < reach_behind).count());
        let travel = reach.iter().filter(|r| r.is_finite()).map(|r| r - back).fold(0.0, f32::max);
        Look { d, blocked, backed, back, reach, travel }
    }
}

struct Grid {
    d: Vec3,
    u: Vec3,
    v: Vec3,
    lo: Vec2,
    cell: Vec2,
}

impl Grid {
    fn new(d: Vec3, body: &Body) -> Self {
        let (u, v) = d.any_orthonormal_pair();
        let (mut lo, mut hi) = (Vec2::INFINITY, Vec2::NEG_INFINITY);
        for p in body.tris.as_flattened() {
            let q = Vec2::new(u.dot(*p), v.dot(*p));
            lo = lo.min(q);
            hi = hi.max(q);
        }
        let cell = ((hi - lo) / GRID as f32).max(Vec2::splat(1e-6));
        Self { d, u, v, lo, cell }
    }

    fn project(&self, b: &Aabb) -> (Vec2, Vec2, f32, f32) {
        let (mut lo, mut hi, mut near, mut far) = (Vec2::INFINITY, Vec2::NEG_INFINITY, f32::INFINITY, f32::NEG_INFINITY);
        for i in 0..8 {
            let p = Vec3::new(
                if i & 1 == 0 { b.min.x } else { b.max.x },
                if i & 2 == 0 { b.min.y } else { b.max.y },
                if i & 4 == 0 { b.min.z } else { b.max.z },
            );
            let q = Vec2::new(self.u.dot(p), self.v.dot(p));
            (lo, hi) = (lo.min(q), hi.max(q));
            (near, far) = (near.min(self.d.dot(p)), far.max(self.d.dot(p)));
        }
        (lo, hi, near, far)
    }

    fn overlaps(&self, b: &Aabb) -> bool {
        let (lo, hi, _, _) = self.project(b);
        let end = self.lo + self.cell * GRID as f32;
        hi.x >= self.lo.x && hi.y >= self.lo.y && lo.x <= end.x && lo.y <= end.y
    }

    fn raster(&self, tri: &[Vec3; 3], mut f: impl FnMut(usize, f32)) {
        let to_grid = |p: Vec3| ((Vec2::new(self.u.dot(p), self.v.dot(p)) - self.lo) / self.cell, self.d.dot(p));
        let [(a, za), (b, zb), (c, zc)] = tri.map(to_grid);
        let n = GRID as f32;
        let edge = 1e-3;
        for (p, z) in [(a, za), (b, zb), (c, zc)] {
            if p.x > edge && p.y > edge && p.x < n - edge && p.y < n - edge {
                f(p.y as usize * GRID + p.x as usize, z);
            }
        }
        let area = (b - a).perp_dot(c - a);
        if area.abs() < 1e-9 {
            return;
        }
        let (lo, hi) = (a.min(b).min(c), a.max(b).max(c));
        let (x0, x1) = ((lo.x - 0.5).ceil().max(0.0), (hi.x - 0.5).floor().min(n - 1.0));
        let (y0, y1) = ((lo.y - 0.5).ceil().max(0.0), (hi.y - 0.5).floor().min(n - 1.0));
        if x0 > x1 || y0 > y1 {
            return;
        }
        for y in y0 as usize..=y1 as usize {
            for x in x0 as usize..=x1 as usize {
                let q = Vec2::new(x as f32 + 0.5, y as f32 + 0.5);
                let (wa, wb) = ((c - b).perp_dot(q - b) / area, (a - c).perp_dot(q - c) / area);
                let wc = 1.0 - wa - wb;
                if wa >= -1e-5 && wb >= -1e-5 && wc >= -1e-5 {
                    f(y * GRID + x, wa * za + wb * zb + wc * zc);
                }
            }
        }
    }
}
