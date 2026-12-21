//! Update a positive-Z prism in the ASCII OCCT V1 layout. Older caches store
//! distinct cap topology. Others use translated instances of the bottom cap.
//! Follow geometry and trim references so unrelated equal dimensions survive.
use anyhow::{Context, Result, bail, ensure};
use std::str::SplitWhitespace;

struct Reader<'a> {
    words: SplitWhitespace<'a>,
    height: f64,
    edits: Vec<(&'a str, f64)>,
    z: Vec<i32>,
}

fn number(s: &str) -> Result<f64> {
    let x: f64 = s.parse()?;
    ensure!(x.is_finite(), "nonfinite BREP parameter");
    Ok(x)
}

fn index(s: &str) -> Result<usize> {
    s.parse::<usize>()?
        .checked_sub(1)
        .context("invalid BREP reference")
}

fn get<'a, T>(table: &'a [T], s: &str) -> Result<&'a T> {
    table.get(index(s)?).context("missing BREP record")
}

impl<'a> Reader<'a> {
    fn word(&mut self) -> Result<&'a str> {
        self.words.next().context("truncated BREP")
    }
    fn take<const N: usize>(&mut self) -> Result<[&'a str; N]> {
        let mut row = [""; N];
        for value in &mut row {
            *value = self.word()?;
        }
        Ok(row)
    }
    fn count(&mut self, tag: &str) -> Result<usize> {
        ensure!(self.word()? == tag, "expected BREP section {tag}");
        let n = self.word()?.parse()?;
        ensure!(n <= 65536, "oversized BREP section");
        Ok(n)
    }
    // A placement is a signed relocation by an integer multiple of the height.
    fn location(&self, token: &str) -> Result<i32> {
        self.z
            .get(token.parse::<usize>()?)
            .copied()
            .context("missing BREP location")
    }
    fn patch(&mut self, token: &'a str, sign: f64) -> Result<()> {
        ensure!(
            (number(token)? - sign * self.height).abs() < 1e-9,
            "BREP height mismatch"
        );
        self.edits.push((token, sign));
        Ok(())
    }
    fn placements(&mut self) -> Result<()> {
        for _ in 0..self.count("Locations")? {
            let mut dz = 0;
            match self.word()? {
                "1" => {
                    for i in 0..3 {
                        for j in 0..3 {
                            ensure!(number(self.word()?)? == f64::from(i == j), "rotated prism");
                        }
                        let shift = self.word()?;
                        if number(shift)? != 0. {
                            ensure!(i == 2, "lateral prism shift");
                            self.patch(shift, 1.)?;
                            dz = 1;
                        }
                    }
                }
                "2" => loop {
                    let id = self.word()?;
                    if id == "0" {
                        break;
                    }
                    let power = self.word()?.parse::<i32>()?;
                    ensure!(matches!(power, -1 | 1), "unexpected location power");
                    dz += self.location(id)? * power;
                },
                _ => bail!("unsupported OCCT location"),
            }
            ensure!((-1..=1).contains(&dz), "unexpected prism placement");
            self.z.push(dz);
        }
        ensure!(self.edits.len() == 1, "expected one direct top translation");
        Ok(())
    }
    fn finish(mut self, text: &str, next: f64) -> Result<Vec<u8>> {
        ensure!(self.words.next().is_none(), "trailing BREP records");
        if self.height == next {
            return Ok(text.as_bytes().to_vec());
        }
        // Every token is a subslice of text. Splice only the numeric fields,
        // retaining all source whitespace, line endings, and topology IDs.
        self.edits.sort_by_key(|(token, _)| token.as_ptr());
        let mut out = String::with_capacity(text.len());
        let mut end = 0;
        for (token, sign) in self.edits {
            let start = token.as_ptr() as usize - text.as_ptr() as usize;
            out.push_str(text.get(end..start).context("overlapping BREP edits")?);
            out.push_str(&(sign * next).to_string());
            end = start + token.len();
        }
        out.push_str(&text[end..]);
        Ok(out.into_bytes())
    }
    fn numbers<const N: usize>(&mut self) -> Result<[f64; N]> {
        let mut row = [0.; N];
        for v in &mut row {
            *v = number(self.word()?)?;
        }
        Ok(row)
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Surface {
    Plane,
    Cylinder,
    Cap,
}

#[derive(Clone, Copy)]
enum Curve {
    Vertical([f64; 2]),
    Horizontal,
}

enum Trim<'a> {
    Line([&'a str; 4]),
    Circle,
}

struct Geometry<'a> {
    trims: Vec<Option<Trim<'a>>>,
    curves: Vec<Option<Curve>>,
    surfaces: Vec<Surface>,
    lifted: usize,
}

fn consume<T>(rows: &mut [Option<T>], key: &str) -> Result<T> {
    rows.get_mut(index(key)?)
        .and_then(Option::take)
        .context("missing or reused geometry")
}

impl<'a> Geometry<'a> {
    fn read(r: &mut Reader<'a>, segments: usize) -> Result<Self> {
        let mut trims = Vec::new();
        for _ in 0..r.count("Curve2ds")? {
            let trim = match r.word()? {
                "1" => {
                    let fields = r.take()?;
                    for x in fields {
                        number(x)?;
                    }
                    Trim::Line(fields)
                }
                "2" => {
                    r.numbers::<7>()?;
                    Trim::Circle
                }
                _ => bail!("unsupported BREP trim"),
            };
            trims.push(Some(trim));
        }
        let mut curves = Vec::new();
        for _ in 0..r.count("Curves")? {
            let [kind, x, y, z, dx, dy, dz] = r.numbers()?;
            ensure!(z == 0., "offset curve");
            let curve = match (kind, dx, dy, dz) {
                (1., 0., 0., 1.) => Curve::Vertical([x, y]),
                (1., _, _, 0.) if (dx.hypot(dy) - 1.).abs() < 1e-9 => Curve::Horizontal,
                (2., 0., 0., 1.) => {
                    let [_, _, uz, _, _, vz, radius] = r.numbers()?;
                    ensure!(uz == 0. && vz == 0. && radius > 0., "invalid circular edge");
                    Curve::Horizontal
                }
                _ => bail!("unsupported prism curve"),
            };
            curves.push(Some(curve));
        }
        ensure!(
            r.count("Polygon3D")? == 0 && r.count("PolygonOnTriangulations")? == 0,
            "polygonal cache"
        );
        let mut surfaces = Vec::new();
        for _ in 0..r.count("Surfaces")? {
            let [kind, _, _, z, _, _, nz, _, _, uz, _, _, vz] = r.numbers()?;
            ensure!(z == 0. && uz == 0., "offset or inclined surface");
            surfaces.push(match (kind, nz, vz) {
                (1., 0., -1.) => Surface::Plane,
                (1., -1. | 1., 0.) => Surface::Cap,
                (2., -1., 0.) => {
                    ensure!(number(r.word()?)? > 0., "invalid cylinder radius");
                    Surface::Cylinder
                }
                _ => bail!("unsupported prism surface"),
            });
        }
        ensure!(
            r.count("Triangulations")? == 0,
            "cannot update triangulated cache"
        );
        // Either the two caps are stored separately or they instance a single face.
        let caps = surfaces.iter().filter(|s| **s == Surface::Cap).count();
        let cylinders = surfaces.iter().filter(|s| **s == Surface::Cylinder).count();
        ensure!(
            matches!(caps, 1 | 2)
                && surfaces.len() == segments + caps
                && curves.len() == segments * (1 + caps),
            "unexpected prism topology"
        );
        // Some OCCT writers omit pcurves for planes.
        let lifted = if trims.len() == 6 * segments {
            segments
        } else {
            ensure!(trims.len() == 4 * cylinders, "unexpected trim layout");
            cylinders
        };
        Ok(Self {
            trims,
            curves,
            surfaces,
            lifted,
        })
    }

    fn edge(&mut self, r: &mut Reader<'a>) -> Result<Curve> {
        let [tol, a, b, c, curve, key, loc, first, last] = r.take()?;
        ensure!(
            number(tol)? > 0. && [a, b, c, curve, loc] == ["1", "1", "0", "1", "0"],
            "unsupported 3D edge"
        );
        ensure!(number(first)? < number(last)?, "invalid edge interval");
        let curve = consume(&mut self.curves, key)?;
        let vertical = matches!(curve, Curve::Vertical(_));
        if vertical {
            ensure!(number(first)? == 0., "offset vertical edge");
            r.patch(last, 1.)?;
        }
        loop {
            let ids = match r.word()? {
                "0" => break,
                "2" => [Some(r.word()?), None],
                "3" if vertical => [
                    Some(r.word()?),
                    Some(r.word()?.strip_suffix("CN").context("unrecognized seam")?),
                ],
                "4" if vertical => {
                    let [continuity, a, first, b, last] = r.take()?;
                    ensure!(
                        continuity == "G1"
                            && r.location(first)? == 0
                            && r.location(last)? == 0
                            && *get(&self.surfaces, a)? != Surface::Cap
                            && *get(&self.surfaces, b)? != Surface::Cap,
                        "unsupported edge continuity"
                    );
                    continue;
                }
                _ => bail!("unsupported curve representation"),
            };
            let [surf, loc, lo, hi] = r.take()?;
            let surface = *get(&self.surfaces, surf)?;
            let dz = r.location(loc)?;
            ensure!(
                number(lo)? == number(first)? && number(hi)? == number(last)?,
                "inconsistent trim interval"
            );
            if vertical {
                r.patch(hi, 1.)?;
            }
            for key in ids.into_iter().flatten() {
                let trim = consume(&mut self.trims, key)?;
                // Trim coordinates in the cap plane are unrelated to extrusion depth.
                if surface == Surface::Cap {
                    ensure!(!vertical && dz == 0, "unexpected cap trim");
                    continue;
                }
                let Trim::Line([_, v, du, dv]) = trim else {
                    bail!("nonlinear side trim")
                };
                match (vertical, dz, number(du)?, number(dv)?) {
                    (true, 0, 0., -1.) | (false, 0, 1., 0.) => {
                        ensure!(number(v)? == 0., "shifted side trim")
                    }
                    (false, -1, 1., 0.) => {
                        r.patch(v, -1.)?;
                        self.lifted = self.lifted.checked_sub(1).context("extra top trim")?;
                    }
                    _ => bail!("unsupported side trim"),
                }
            }
        }
        Ok(curve)
    }
}

// The children of each record precede it in the file. A horizontal edge is
// always stored in the base plane and a side face always spans both levels.
#[derive(Clone, Copy)]
enum Shape {
    Vertex([f64; 2], i32),
    Edge(Curve),
    Wire { side: bool },
    Face { side: bool },
    Shell,
    Solid,
}

fn children(r: &mut Reader<'_>, shapes: &[Option<Shape>]) -> Result<Vec<(Shape, i32)>> {
    let flags = r.word()?;
    ensure!(
        flags.len() == 7 && flags.bytes().all(|b| matches!(b, b'0' | b'1')),
        "invalid BREP flags"
    );
    let mut out = Vec::new();
    loop {
        let reference = r.word()?;
        if reference == "*" {
            break;
        }
        let key = reference
            .strip_prefix(['+', '-'])
            .context("invalid BREP orientation")?;
        let loc = r.word()?;
        out.push((
            get(shapes, key)?.context("invalid BREP hierarchy")?,
            r.location(loc)?,
        ));
    }
    Ok(out)
}

fn topology<'a>(r: &mut Reader<'a>, g: &mut Geometry<'a>, segments: usize) -> Result<()> {
    let count = r.count("TShapes")?;
    let mut shapes = vec![None; count];
    let mut vertices = [0; 2];
    let mut faces = vec![false; g.surfaces.len()];
    let mut verticals = 0;
    let mut solids = 0;
    for id in (0..count).rev() {
        let shape = match r.word()? {
            "Ve" => {
                let [tol, x, y, z, zero, rep] = r.take()?;
                ensure!(
                    number(tol)? > 0.
                        && zero == "0"
                        && rep == "0"
                        && children(r, &shapes)?.is_empty(),
                    "unsupported vertex data"
                );
                let level = if number(z)? == 0. {
                    0
                } else {
                    r.patch(z, 1.)?;
                    1
                };
                vertices[level] += 1;
                Shape::Vertex([number(x)?, number(y)?], level as i32)
            }
            "Ed" => {
                let curve = g.edge(r)?;
                let refs = children(r, &shapes)?;
                ensure!(refs.len() == 2, "expected two vertices");
                if matches!(curve, Curve::Vertical(_)) {
                    verticals += 1;
                }
                for (i, (item, dz)) in refs.into_iter().enumerate() {
                    let Shape::Vertex(point, base) = item else {
                        bail!("edge needs vertices")
                    };
                    let expected = match curve {
                        Curve::Vertical(xy) => {
                            ensure!(
                                (point[0] - xy[0]).hypot(point[1] - xy[1]) < 1e-6,
                                "shifted prism vertex"
                            );
                            i as i32
                        }
                        Curve::Horizontal => 0,
                    };
                    ensure!(base + dz == expected, "invalid edge height");
                }
                Shape::Edge(curve)
            }
            "Wi" => {
                let mut edges = [0; 3];
                for item in children(r, &shapes)? {
                    match item {
                        (Shape::Edge(Curve::Vertical(_)), 0) => edges[0] += 1,
                        (Shape::Edge(Curve::Horizontal), 0) => edges[1] += 1,
                        (Shape::Edge(Curve::Horizontal), 1) => edges[2] += 1,
                        _ => bail!("invalid wire edge"),
                    }
                }
                let side = edges == [2, 1, 1];
                ensure!(
                    side || edges[0] == 0 && edges[1] > 0 && edges[2] == 0,
                    "unsupported prism wire"
                );
                Shape::Wire { side }
            }
            "Fa" => {
                let [mesh, tol, surface, placement] = r.take()?;
                let side = *get(&g.surfaces, surface)? != Surface::Cap;
                let ix = index(surface)?;
                ensure!(
                    mesh == "0" && number(tol)? > 0. && r.location(placement)? == 0 && !faces[ix],
                    "invalid prism face"
                );
                faces[ix] = true;
                let refs = children(r, &shapes)?;
                ensure!(
                    !refs.is_empty()
                        && refs.iter().all(
                            |item| matches!(item,(Shape::Wire{side:is_side},0) if side==*is_side)
                        ),
                    "invalid face boundary"
                );
                Shape::Face { side }
            }
            "Sh" => {
                let mut bounds = [0; 3];
                for item in children(r, &shapes)? {
                    match item {
                        (Shape::Face { side: true }, 0) => bounds[0] += 1,
                        (Shape::Face { side: false }, 0) => bounds[1] += 1,
                        (Shape::Face { side: false }, 1) => bounds[2] += 1,
                        _ => bail!("invalid face location"),
                    }
                }
                ensure!(bounds == [segments, 1, 1], "invalid prism shell");
                Shape::Shell
            }
            "So" => {
                ensure!(
                    matches!(children(r, &shapes)?.as_slice(), [(Shape::Shell, 0)]),
                    "expected a single shell"
                );
                solids += 1;
                Shape::Solid
            }
            _ => bail!("invalid prism shape"),
        };
        shapes[id] = Some(shape);
    }
    let [root, location] = r.take()?;
    ensure!(
        root == "+1"
            && r.location(location)? == 0
            && matches!(shapes.first(), Some(Some(Shape::Solid))),
        "invalid root location"
    );
    ensure!(
        vertices == [segments, g.curves.len() - 2 * segments]
            && verticals == segments
            && g.lifted == 0
            && g.curves.iter().all(Option::is_none)
            && g.trims.iter().all(Option::is_none)
            && faces.iter().all(|&used| used)
            && solids == 1,
        "incomplete prism cache"
    );
    Ok(())
}

pub(crate) fn rewrite(bytes: &[u8], height: f64, next: f64, segments: usize) -> Result<Vec<u8>> {
    ensure!(
        (1..=4096).contains(&segments) && [height, next].iter().all(|&h| h > 1e-7 && h < 1e9),
        "unsupported prism dimensions"
    );
    let text = std::str::from_utf8(bytes)?;
    let header = text
        .trim_start()
        .strip_prefix("DBRep_DrawableShape")
        .unwrap_or(text);
    let body = header
        .trim_start()
        .strip_prefix("CASCADE Topology V1, (c) Matra-Datavision")
        .context("expected ASCII OCCT V1")?;
    let mut r = Reader {
        words: body.split_whitespace(),
        height,
        edits: vec![],
        z: vec![0],
    };
    r.placements()?;
    let mut g = Geometry::read(&mut r, segments)?;
    topology(&mut r, &mut g, segments)?;
    r.finish(text, next)
}
