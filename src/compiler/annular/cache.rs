// Exact annular sketch and pad edits in OCCT V1. Each dimension triple is
// [inner radius, outer radius, height], in millimetres.
use anyhow::{Context, Result, bail, ensure};
use std::str::SplitWhitespace;

fn number(token: &str) -> Result<f64> {
    let value = token.parse::<f64>()?;
    ensure!(value.is_finite(), "nonfinite annular BREP field");
    Ok(value)
}

// All planned replacements are subslices of the original UTF-8 input. This
// preserves whitespace, lineage, and the spelling of unchanged numbers.
struct Reader<'a> {
    text: &'a str,
    words: SplitWhitespace<'a>,
    before: [f64; 3],
    after: [f64; 3],
    edits: Vec<(&'a str, f64)>,
    shifts: Vec<i32>,
}
impl<'a> Reader<'a> {
    fn new(bytes: &'a [u8], before: [f64; 3], after: [f64; 3]) -> Result<Self> {
        for dims in [before, after] {
            ensure!(
                dims.iter().all(|&d| d > 1e-7 && d < 1e9) && dims[1] - dims[0] > 1e-7,
                "invalid annulus dimensions"
            );
        }
        let text = std::str::from_utf8(bytes)?;
        let header = text
            .trim_start()
            .strip_prefix("DBRep_DrawableShape")
            .unwrap_or(text);
        let data = header
            .trim_start()
            .strip_prefix("CASCADE Topology V1, (c) Matra-Datavision")
            .context("expected ASCII OCCT V1")?;
        let mut r = Self {
            text,
            words: data.split_whitespace(),
            before,
            after,
            edits: Vec::new(),
            shifts: vec![0],
        };
        r.placements()?;
        Ok(r)
    }

    fn word(&mut self) -> Result<&'a str> {
        self.words.next().context("truncated annular BREP")
    }
    fn take<const N: usize>(&mut self) -> Result<[&'a str; N]> {
        let mut row = [""; N];
        for v in &mut row {
            *v = self.word()?;
        }
        Ok(row)
    }
    fn numbers<const N: usize>(&mut self) -> Result<[f64; N]> {
        let mut row = [0.; N];
        for v in &mut row {
            *v = number(self.word()?)?;
        }
        Ok(row)
    }
    fn count(&mut self, tag: &str) -> Result<usize> {
        ensure!(self.word()? == tag, "expected annular BREP section {tag}");
        let n = self.word()?.parse()?;
        ensure!(n <= 65536, "oversized annular BREP section");
        Ok(n)
    }
    fn location(&self, token: &str) -> Result<i32> {
        self.shifts
            .get(token.parse::<usize>()?)
            .copied()
            .context("missing annular BREP location")
    }
    fn has_height(&self) -> bool {
        self.shifts.contains(&1)
    }
    fn height(&mut self, token: &'a str, sign: f64) -> Result<()> {
        ensure!(
            (number(token)? - sign * self.before[2]).abs() < 1e-9,
            "annular BREP height mismatch"
        );
        if self.before[2] != self.after[2] {
            self.edits.push((token, sign * self.after[2]));
        }
        Ok(())
    }
    fn placements(&mut self) -> Result<()> {
        let mut translated = false;
        for _ in 0..self.count("Locations")? {
            let mut dz = 0;
            match self.word()? {
                "1" => {
                    for i in 0..3 {
                        for j in 0..3 {
                            ensure!(
                                number(self.word()?)? == f64::from(i == j),
                                "rotated annular cache"
                            );
                        }
                        let shift = self.word()?;
                        if number(shift)? != 0. {
                            ensure!(i == 2 && !translated, "unexpected annular translation");
                            self.height(shift, 1.)?;
                            translated = true;
                            dz = 1;
                        }
                    }
                }
                "2" => loop {
                    let id = self.word()?;
                    if id == "0" {
                        break;
                    }
                    let power = match self.word()? {
                        "1" => 1,
                        "-1" => -1,
                        _ => bail!("unsupported location power"),
                    };
                    dz += self.location(id)? * power;
                    ensure!((-1..=1).contains(&dz), "unexpected composite placement");
                },
                _ => bail!("unsupported annular placement"),
            }
            self.shifts.push(dz);
        }
        Ok(())
    }
    fn radius(&mut self, token: &'a str) -> Result<usize> {
        let radius = number(token)?;
        let i = self.before[..2]
            .iter()
            .position(|&value| (value - radius).abs() < 1e-9)
            .context("annular BREP radius mismatch")?;
        if self.before[i] != self.after[i] {
            self.edits.push((token, self.after[i]));
        }
        Ok(i)
    }
    fn ring(&mut self, dz: f64) -> Result<usize> {
        ensure!(
            self.numbers()? == [0., 0., 0., 0., 0., dz, 1., 0., 0., 0., 1., 0.],
            "offset or rotated annular profile"
        );
        let radius = self.word()?;
        self.radius(radius)
    }
    fn circle(&mut self) -> Result<usize> {
        self.ring(1.)
    }
    fn cylinder(&mut self) -> Result<usize> {
        self.ring(-1.)
    }
    fn full(&self, first: &str, last: &str) -> Result<()> {
        ensure!(
            number(first)? == 0. && (number(last)? - std::f64::consts::TAU).abs() < 1e-12,
            "expected complete annular circle"
        );
        Ok(())
    }
    fn finish(mut self) -> Result<Vec<u8>> {
        ensure!(self.words.next().is_none(), "trailing annular BREP records");
        if self.edits.is_empty() {
            return Ok(self.text.as_bytes().to_vec());
        }
        let mut out = String::with_capacity(self.text.len());
        let mut end = 0;
        self.edits.sort_by_key(|(span, _)| span.as_ptr());
        for (token, value) in self.edits {
            let start = token.as_ptr() as usize - self.text.as_ptr() as usize;
            out.push_str(
                self.text
                    .get(end..start)
                    .context("overlapping annular BREP edits")?,
            );
            out.push_str(&value.to_string());
            end = start + token.len();
        }
        out.push_str(&self.text[end..]);
        Ok(out.into_bytes())
    }
}
// A wall has a seam at x = radius, two circular boundaries, and one
// cylindrical surface. In older files the two caps have separate circles
// and trim curves. A newer writer reuses each circle at two locations.
#[derive(PartialEq, Eq, Clone, Copy)]
enum Trim {
    Seam(bool),
    Wall(i32),
    Cap(usize),
}

struct Geometry {
    trims: Vec<Trim>,
    curves: Vec<(usize, bool)>,
    surfaces: Vec<Option<usize>>,
    separate: bool,
}

fn index(token: &str, count: usize) -> Result<usize> {
    let id = token.parse::<usize>()?;
    ensure!((1..=count).contains(&id), "invalid annular reference");
    Ok(id - 1)
}

fn lookup<T: Copy>(items: &[T], id: &str) -> Result<T> {
    Ok(items[index(id, items.len())?])
}

impl Geometry {
    fn read(r: &mut Reader<'_>) -> Result<Self> {
        let n = r.count("Curve2ds")?;
        ensure!(matches!(n, 8 | 12), "unsupported annular trims");
        let separate = n == 12;
        let mut trims = Vec::new();
        for _ in 0..n {
            let trim = match r.word()? {
                "1" => {
                    let [u, v, du, dv] = r.take()?;
                    match (number(du)?, number(dv)?) {
                        (0., -1.) if number(v)? == 0. => {
                            let high = number(u)? != 0.;
                            if high {
                                r.full(v, u)?;
                            }
                            Trim::Seam(high)
                        }
                        (1., 0.) if number(u)? == 0. => Trim::Wall(if number(v)? == 0. {
                            0
                        } else {
                            r.height(v, -1.)?;
                            -1
                        }),
                        _ => bail!("invalid annular trim direction"),
                    }
                }
                "2" if separate => {
                    // Distinct cap planes use the positive X seam of the outer
                    // cylinder as origin. Both trims share that center.
                    let center = r.word()?;
                    ensure!(
                        r.radius(center)? == 1 && r.numbers()? == [0., -1., 0., 0., 1.],
                        "invalid cap trim frame"
                    );
                    let radius = r.word()?;
                    Trim::Cap(r.radius(radius)?)
                }
                _ => bail!("unsupported annular trim"),
            };
            trims.push(trim);
        }
        let mut curves = Vec::new();
        for _ in 0..r.count("Curves")? {
            curves.push(match r.word()? {
                "1" => {
                    let x = r.word()?;
                    ensure!(
                        r.numbers()? == [0., 0., 0., 0., 1.],
                        "invalid annular generator"
                    );
                    (r.radius(x)?, true)
                }
                "2" => (r.circle()?, false),
                _ => bail!("unsupported annular curve"),
            });
        }
        ensure!(
            curves.len() == if separate { 6 } else { 4 }
                && r.count("Polygon3D")? == 0
                && r.count("PolygonOnTriangulations")? == 0,
            "unexpected annular boundaries"
        );
        let mut surfaces = Vec::new();
        for _ in 0..r.count("Surfaces")? {
            surfaces.push(match r.word()? {
                "2" => Some(r.cylinder()?),
                "1" => {
                    let x = r.word()?;
                    let y = number(r.word()?)?;
                    let axis = if separate {
                        ensure!(r.radius(x)? == 1 && y == 0., "unexpected cap origin");
                        -1.
                    } else {
                        ensure!(
                            number(x)?.abs() < 1e-9 && y.abs() < 1e-9,
                            "offset annular cap"
                        );
                        1.
                    };
                    ensure!(
                        r.numbers()? == [0., 0., 0., axis, axis, 0., 0., 0., 1., 0.],
                        "unexpected cap orientation"
                    );
                    None
                }
                _ => bail!("invalid annular surface"),
            });
        }
        ensure!(
            surfaces.contains(&Some(0))
                && surfaces.contains(&Some(1))
                && r.count("Triangulations")? == 0,
            "missing annular cylinder"
        );
        Ok(Self {
            trims,
            curves,
            surfaces,
            separate,
        })
    }

    // The prism checker has validated curve references, intervals, heights
    // and the shape hierarchy. Join each trim to the same radial boundary.
    fn edge(&self, r: &mut Reader<'_>) -> Result<usize> {
        let [_, _, _, _, _, id, _, lo, hi] = r.take()?;
        let (role, seam) = lookup(&self.curves, id)?;
        if seam {
            let [tag, a, b, wall, _, _, _, stop] = r.take()?;
            ensure!(
                tag == "3"
                    && stop == "0"
                    && lookup(&self.surfaces, wall)? == Some(role)
                    && lookup(&self.trims, a)? == Trim::Seam(false)
                    && lookup(&self.trims, b.strip_suffix("CN").context("invalid seam")?)?
                        == Trim::Seam(true),
                "inconsistent annular seam"
            );
        } else {
            r.full(lo, hi)?;
            let mut seen = [false; 3];
            loop {
                let tag = r.word()?;
                if tag == "0" {
                    break;
                }
                ensure!(tag == "2", "unexpected annular representation");
                let [trim, surface, loc, _, _] = r.take()?;
                let level = r.location(loc)?;
                let slot = match (lookup(&self.surfaces, surface)?, lookup(&self.trims, trim)?) {
                    (Some(wall), Trim::Wall(dz)) if wall == role && dz == level => {
                        usize::from(dz == -1)
                    }
                    (None, Trim::Cap(circle)) if circle == role => 2,
                    _ => bail!("inconsistent annular edge support"),
                };
                ensure!(!seen[slot], "duplicate annular trim");
                seen[slot] = true;
            }
            ensure!(
                if self.separate {
                    seen[2] && seen[0] != seen[1]
                } else {
                    seen == [true, true, false]
                },
                "missing annular trim"
            );
        }
        Ok(role)
    }
}

const INNER: u8 = 1;
const OUTER: u8 = 2;
const BOTH: u8 = INNER | OUTER;

#[derive(Clone, Copy)]
struct Link {
    id: usize,
    reversed: bool,
    dz: i32,
}

// Every located edge must occur twice in the shell, once in each direction.
// A seam occurs twice on one wall. The other edges join a wall and a cap.
fn closed(links: &[Vec<Link>], roles: &[u8], separate: bool) -> Result<()> {
    let mut uses = std::collections::BTreeMap::<(usize, i32), [usize; 2]>::new();
    let [shell] = links[0].as_slice() else {
        bail!("expected one annular shell")
    };
    for face in &links[shell.id] {
        let reversed = shell.reversed ^ face.reversed;
        let wall = roles[face.id];
        let expected = match wall {
            INNER => false,
            OUTER => true,
            BOTH => (face.dz == 0) != separate,
            _ => bail!("invalid annular face"),
        };
        ensure!(expected == reversed, "inverted annular face");
        for wire in &links[face.id] {
            for edge in &links[wire.id] {
                let side = usize::from(reversed ^ wire.reversed ^ edge.reversed);
                let level = face.dz + wire.dz + edge.dz;
                uses.entry((edge.id, level)).or_default()[side] += 1;
            }
        }
    }
    ensure!(
        uses.len() == 6 && uses.values().all(|&v| v == [1, 1]),
        "open annular shell"
    );
    Ok(())
}

// Track which material boundary each child belongs to. An edge or a wire
// cannot cross from one radius to the other. Each cap must span both.
fn topology(r: &mut Reader<'_>, g: &Geometry) -> Result<()> {
    let n = r.count("TShapes")?;
    ensure!(
        n == if g.separate { 22 } else { 15 },
        "unexpected annular topology"
    );
    let mut roles = vec![0u8; n];
    let mut links = vec![Vec::new(); n];
    let mut attached = vec![false; n];
    for id in (0..n).rev() {
        let kind = r.word()?;
        let expected = match kind {
            "Ve" => {
                let [_, x, y, _, _, _] = r.take()?;
                ensure!(number(y)? == 0., "offset annular seam");
                1 << r.radius(x)?
            }
            "Ed" => 1 << g.edge(r)?,
            "Wi" => 0,
            "Fa" => {
                let [_, _, surface, _] = r.take()?;
                lookup(&g.surfaces, surface)?.map_or(BOTH, |role| 1 << role)
            }
            "Sh" | "So" => BOTH,
            _ => bail!("invalid annular shape"),
        };
        let _flags = r.word()?;
        let mut mask = 0;
        let children = &mut links[id];
        loop {
            let reference = r.word()?;
            if reference == "*" {
                break;
            }
            let key = reference
                .strip_prefix(['+', '-'])
                .context("invalid annular reference")?;
            let child = index(key, n)?;
            mask |= roles[child];
            attached[child] = true;
            let location = r.word()?;
            children.push(Link {
                id: child,
                reversed: reference.starts_with('-'),
                dz: r.location(location)?,
            });
        }
        if kind == "Ve" {
            roles[id] = expected;
            continue;
        }
        ensure!(
            if kind == "Wi" {
                matches!(mask, INNER | OUTER)
            } else {
                mask == expected
            },
            "mixed annular boundaries"
        );
        if kind == "Ed" {
            ensure!(
                matches!(
                    children.as_slice(),
                    [
                        Link {
                            reversed: false,
                            ..
                        },
                        Link { reversed: true, .. }
                    ]
                ),
                "invalid annular endpoints"
            );
        }
        if kind == "Fa" {
            ensure!(
                children.len() == if mask == BOTH { 2 } else { 1 },
                "invalid annular face boundaries"
            );
        }
        roles[id] = mask;
    }
    r.take::<2>()?;
    ensure!(
        attached[1..].iter().all(|&attached| attached),
        "detached annular record"
    );
    closed(&links, &roles, g.separate)
}
pub(super) fn solid(bytes: &[u8], before: [f64; 3], after: [f64; 3]) -> Result<Vec<u8>> {
    let lifted = super::super::profile::cache::rewrite(bytes, before[2], after[2], 2)?;
    let mut r = Reader::new(&lifted, [before[0], before[1], after[2]], after)?;
    let g = Geometry::read(&mut r)?;
    topology(&mut r, &g)?;
    r.finish()
}
// The sketch owns two one-edge wires, even when it also stores the pad's
// cylindrical supports. A projected edge then carries two trims, at v = 0
// and v = -length. Their locations cancel the cylinder's signed axial offset.
pub(super) fn sketch(bytes: &[u8], before: [f64; 3], after: [f64; 3]) -> Result<Vec<u8>> {
    let mut r = Reader::new(bytes, before, after)?;
    let projected = r.has_height();
    let mut trims = [None; 4];
    ensure!(
        r.count("Curve2ds")? == if projected { 4 } else { 0 },
        "unsupported annular sketch trims"
    );
    if projected {
        for trim in &mut trims {
            let [kind, u, v, du, dv] = r.take()?;
            ensure!(
                kind == "1" && number(u)? == 0. && number(du)? == 1. && number(dv)? == 0.,
                "expected horizontal sketch trim"
            );
            *trim = Some(if number(v)? == 0. {
                0
            } else {
                r.height(v, -1.)?;
                -1
            });
        }
    }

    ensure!(r.count("Curves")? == 2, "expected two sketch circles");
    let mut circles = [0; 2];
    for slot in &mut circles {
        ensure!(r.word()? == "2", "expected circular sketch edge");
        *slot = r.circle()?;
    }
    ensure!(
        circles[0] != circles[1]
            && r.count("Polygon3D")? == 0
            && r.count("PolygonOnTriangulations")? == 0
            && r.count("Surfaces")? == if projected { 2 } else { 0 },
        "inconsistent annular sketch geometry"
    );
    let mut surfaces = [0; 2];
    if projected {
        for slot in &mut surfaces {
            ensure!(r.word()? == "2", "expected cylindrical sketch support");
            *slot = r.cylinder()?;
        }
        ensure!(surfaces[0] != surfaces[1], "duplicate sketch cylinder");
    }

    ensure!(
        r.count("Triangulations")? == 0 && r.count("TShapes")? == 7,
        "expected two circular wires and their compound"
    );
    // OCCT numbers the seven TShapes in reverse file order. The three
    // records of each wire are a seam vertex, a closed edge, and the wire.
    let mut seen = [false; 2];
    for (start, end, edge) in [("+7", "-7", "+6"), ("+4", "-4", "+3")] {
        let [ve, tol, x, y, z] = r.take()?;
        ensure!(
            ve == "Ve"
                && number(tol)? == 1e-7
                && number(y)? == 0.
                && number(z)? == 0.
                && r.take()? == ["0", "0", "0101101", "*"],
            "unexpected circular seam vertex"
        );
        let slot = r.radius(x)?;
        ensure!(!seen[slot], "duplicate sketch wire");
        seen[slot] = true;
        let [ed, tol, same_param, same_range, degenerate, repr] = r.take()?;
        let [id, loc, lo, hi] = r.take()?;
        ensure!(
            [ed, same_param, same_range, degenerate, repr] == ["Ed", "1", "1", "0", "1"]
                && number(tol)? == 1e-7
                && r.location(loc)? == 0
                && lookup(&circles, id)? == slot,
            "inconsistent circular sketch edge"
        );
        r.full(lo, hi)?;
        if projected {
            let mut levels = [false; 2];
            for _ in 0..2 {
                let [kind, trim, surface, loc, first, last] = r.take()?;
                let trim = index(trim, trims.len())?;
                let height = trims[trim].take().context("reused sketch trim")?;
                ensure!(
                    kind == "2"
                        && lookup(&surfaces, surface)? == slot
                        && r.location(loc)? == height,
                    "inconsistent sketch trim support"
                );
                r.full(first, last)?;
                levels[usize::from(height == -1)] = true;
            }
            ensure!(levels == [true; 2], "missing top or bottom sketch trim");
        }
        ensure!(
            r.take()? == ["0", "0101100"],
            "unsupported sketch edge flags"
        );
        let [a, p, b, q, stop] = r.take()?;
        ensure!(
            [a, b, stop] == [start, end, "*"] && r.location(p)? == 0 && r.location(q)? == 0,
            "invalid circular edge endpoints"
        );
        let [wi, flags, child, loc, stop] = r.take()?;
        ensure!(
            [wi, flags, child, stop] == ["Wi", "0101100", edge, "*"] && r.location(loc)? == 0,
            "invalid circular wire"
        );
    }
    let [co, flags, a, p, b, q, stop, root, loc] = r.take()?;
    ensure!(
        [co, flags, stop, root] == ["Co", "1100000", "*", "+1"]
            && matches!((a, b), ("+5", "+2") | ("+2", "+5"))
            && r.location(p)? == 0
            && r.location(q)? == 0
            && r.location(loc)? == 0,
        "invalid sketch compound"
    );
    r.finish()
}
