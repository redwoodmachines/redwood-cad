//! Certify one exterior and disjoint interior voids for an XY pad. Each
//! circular segment lies in a strip around its emitted chord, bounded by its
//! sagitta. Prove separation for those strips before using polygon winding.
//! Ambiguous contacts and profiles beyond the work limits stay read-only.
use super::{Curve, JOIN, MIN, Point, Profile, distance};
use anyhow::{Result, ensure};
use std::f64::consts::TAU;

const MAX_CHORDS: usize = 32_768;
const MAX_PAIRS: usize = 2_000_000;
const JOIN_GUARD: f64 = 5. * JOIN;

struct Chord {
    start: Point,
    end: Point,
    direction: Point,
    length: f64,
    guard: f64,
    tangent_error: f64,
    next: usize,
}

fn dot([x, y]: Point, [u, v]: Point) -> f64 {
    x * u + y * v
}

impl Chord {
    fn left(&self) -> f64 {
        self.start[0].min(self.end[0]) - self.guard
    }

    fn right(&self) -> f64 {
        self.start[0].max(self.end[0]) + self.guard
    }

    /// A separating axis aligned with this chord or its normal suffices.
    fn separates(&self, other: &Self) -> bool {
        let [x, y] = self.start;
        let [dx, dy] = self.direction;
        let a = [other.start[0] - x, other.start[1] - y];
        let b = [other.end[0] - x, other.end[1] - y];
        let margin = self.guard + other.guard;
        let (u, v) = (dot(a, self.direction), dot(b, self.direction));
        let (s, t) = (dot(a, [-dy, dx]), dot(b, [-dy, dx]));
        u.max(v) < -margin
            || u.min(v) > self.length + margin
            || s.max(t) < -margin
            || s.min(t) > margin
    }
}

fn append_ring(ring: &[Curve], chords: &mut Vec<Chord>) -> Result<()> {
    let first = chords.len();
    for (i, curve) in ring.iter().enumerate() {
        let join = ring[(i + 1) % ring.len()].start();
        ensure!(distance(curve.end(), join) <= JOIN, "open sketch boundary");
        let (radius, angle) = match *curve {
            Curve::Line { .. } => (0., 0.),
            Curve::Arc {
                radius, sweep_rad, ..
            } => (radius, sweep_rad.abs()),
            Curve::Circle { radius, .. } => {
                ensure!(ring.len() == 1, "circle must be a separate boundary");
                (radius, TAU)
            }
        };
        let points = curve.points();
        ensure!(
            !points.is_empty() && chords.len() + points.len() <= MAX_CHORDS,
            "sketch subdivision limit"
        );
        let step = angle / points.len() as f64;
        ensure!(step <= TAU / 128., "insufficient arc subdivision");
        // 2r sin²(step/4) = r(1 - cos(step/2)). Include the endpoint
        // tolerance when the last chord snaps to the next curve's start.
        let guard = 2. * radius * libm::sin(step * 0.25).powi(2) + JOIN_GUARD;
        for (k, &start) in points.iter().enumerate() {
            let end = points.get(k + 1).copied().unwrap_or(join);
            let length = distance(start, end);
            ensure!(length >= MIN, "degenerate sketch chord");
            chords.push(Chord {
                start,
                end,
                direction: [(end[0] - start[0]) / length, (end[1] - start[1]) / length],
                length,
                guard,
                // A true tangent differs from the analytic chord direction
                // by at most half the step in radians. Moving one endpoint
                // by JOIN changes the unit chord by at most 2 JOIN / length.
                tangent_error: step * 0.5 + 2. * JOIN / length,
                next: chords.len() + 1,
            });
        }
    }
    ensure!(chords.len() - first >= 3, "incomplete contour");
    chords.last_mut().unwrap().next = first;
    // The unit bisector projects both adjacent chords forward by
    // sqrt((1 + dot) / 2). After allowing for tangent error, any contact
    // from a gap of JOIN must stay within JOIN_GUARD along the curves.
    // This permits sharp, well-resolved corners while rejecting reversals.
    for a in &chords[first..] {
        let b = &chords[a.next];
        let required = JOIN / JOIN_GUARD + a.tangent_error.max(b.tangent_error);
        ensure!(
            (1. + dot(a.direction, b.direction)) * 0.5 > required * required,
            "ambiguous corner or overlapping adjacent edges"
        );
    }
    Ok(())
}

fn separate(chords: &[Chord]) -> Result<()> {
    let mut order: Vec<_> = (0..chords.len()).collect();
    order.sort_unstable_by(|&i, &j| chords[i].left().total_cmp(&chords[j].left()));
    let mut pairs = 0;
    for (k, &i) in order.iter().enumerate() {
        let a = &chords[i];
        for &j in &order[k + 1..] {
            let b = &chords[j];
            if b.left() > a.right() {
                break;
            }
            pairs += 1;
            ensure!(pairs <= MAX_PAIRS, "sketch intersection work limit");
            if a.next != j && b.next != i {
                ensure!(
                    a.separates(b) || b.separates(a),
                    "intersecting, touching or insufficiently separated sketch boundaries"
                );
            }
        }
    }
    Ok(())
}

/// Half-open ray crossings count a shared vertex just once. Separation has
/// already ruled out points on the boundary and chord approximation errors.
fn contains(ring: &[Chord], [x, y]: Point) -> bool {
    let mut inside = false;
    for edge in ring {
        let [a, b] = edge.start;
        let [c, d] = edge.end;
        if (b > y) != (d > y) && (((c - a) * (y - b) > (d - b) * (x - a)) == (d > b)) {
            inside = !inside;
        }
    }
    inside
}

pub(crate) fn validate(profile: &Profile) -> Result<()> {
    let mut chords = vec![];
    let mut ranges = vec![];
    for ring in std::iter::once(&profile.outer).chain(&profile.holes) {
        let start = chords.len();
        append_ring(ring, &mut chords)?;
        ranges.push(start..chords.len());
    }
    separate(&chords)?;
    for (i, hole) in ranges.iter().enumerate().skip(1) {
        let point = chords[hole.start].start;
        ensure!(
            contains(&chords[ranges[0].clone()], point),
            "hole outside exterior"
        );
        for (j, other) in ranges.iter().enumerate().skip(1) {
            ensure!(
                i == j || !contains(&chords[other.clone()], point),
                "nested holes"
            );
        }
    }
    Ok(())
}

#[test]
#[ignore = "requires REDWOOD_DATA with THOR source files"]
fn thor_cover_corners_and_contacts() -> Result<()> {
    use anyhow::Context;
    let root =
        std::path::PathBuf::from(std::env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
            .join("robotics/thor");
    for (file, sketch, area, top_at_x0) in [
        (
            "freecad-src/Art2BodyACover2.fcstd",
            "Sketch",
            8718.390585855,
            220.,
        ),
        (
            "mods/freecad-src/Art2BodyBCover_Splitted_B.FCStd",
            "Sketch007",
            1690.083344844,
            95.,
        ),
    ] {
        let xml = crate::freecad::xml(&crate::load(&root.join(file))?)?;
        let tree = roxmltree::Document::parse(&xml)?;
        let object = super::only(tree.root(), "ObjectData")?
            .children()
            .find(|n| n.attribute("name") == Some(sketch))
            .context("missing sketch")?;
        let curves = super::only(object, "GeometryList")?
            .children()
            .filter(roxmltree::Node::is_element)
            .filter_map(|n| super::geometry(n).transpose())
            .collect::<Result<Vec<_>>>()?;
        let mut profile = Profile::assemble(curves)?;
        assert!((profile.check()?.area_mm2 - area).abs() < 1e-6);
        let mut spike = profile.clone();
        let edge = spike.outer[0];
        spike.outer.splice(0..1, [edge, edge.reversed(), edge]);
        let err = validate(&spike).unwrap_err();
        assert!(err.to_string().contains("ambiguous corner"));
        // Move a bore below the upper boundary at x=0 to
        // test clearance, exact tangency and a crossing at that point.
        for (gap, valid) in [(0.01, true), (0., false), (-0.001, false)] {
            let Curve::Circle { center, radius } = &mut profile.holes[0][0] else {
                panic!("expected a round bore")
            };
            *center = [0., top_at_x0 - *radius - gap];
            assert_eq!(validate(&profile).is_ok(), valid, "{file} gap {gap}");
        }
    }
    Ok(())
}
