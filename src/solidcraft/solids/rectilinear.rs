//! Ordered box booleans. Compress at every actual face coordinate, so each
//! open cell has constant membership. No sampled grid or mesh is involved.
use super::super::{Body, Design, DimExpr as D, Feature, dim};
use super::point;
use anyhow::{Context, Result, bail, ensure};
use std::fmt::Write;

#[derive(Clone, Copy)]
enum Op {
    Join,
    Cut,
    Intersect,
}

struct Step {
    op: Op,
    lo: [f64; 3],
    hi: [f64; 3],
    scad: String,
}

fn vector([x, y, z]: &[D; 3]) -> String {
    format!("[{}, {}, {}]", x.scad, y.scad, z.scad)
}

fn read(d: &Design, f: &Feature, first: bool, shift: Option<&[D; 3]>) -> Result<Step> {
    ensure!(f.kind == "box" && !f.suppressed, "expected an active box");
    let s = &f.source;
    let op = match (first, s["operation"].as_str()) {
        (true, Some("new_body")) | (false, Some("join")) => Op::Join,
        (false, Some("cut")) => Op::Cut,
        (false, Some("intersect")) => Op::Intersect,
        _ => bail!("unexpected box operation on feature {}", f.id),
    };
    let corner = point(&s["corner"], d)?;
    let size = [
        dim(&s["length"], d)?,
        dim(&s["width"], d)?,
        dim(&s["height"], d)?,
    ];
    let mut lo = [0.; 3];
    let mut hi = [0.; 3];
    for i in 0..3 {
        let delta = shift.map_or(0., |v| v[i].value);
        lo[i] = corner[i].value + delta;
        hi[i] = corner[i].value + size[i].value + delta;
        ensure!(
            size[i].value > 0. && lo[i].is_finite() && hi[i].is_finite() && hi[i] > lo[i],
            "invalid box extent on feature {}",
            f.id
        );
    }
    Ok(Step {
        op,
        lo,
        hi,
        scad: format!("translate({}) cube({});", vector(&corner), vector(&size)),
    })
}

struct Span {
    lo: f64,
    hi: f64,
    inside: u64,
}

fn spans(steps: &[Step], axis: usize) -> Vec<Span> {
    let mut faces: Vec<_> = steps
        .iter()
        .flat_map(|s| [s.lo[axis], s.hi[axis]])
        .collect();
    faces.sort_unstable_by(f64::total_cmp);
    faces.dedup();
    faces
        .windows(2)
        .map(|w| {
            let mut inside = 0;
            for (i, s) in steps.iter().enumerate() {
                if s.lo[axis] <= w[0] && w[1] <= s.hi[axis] {
                    inside |= 1_u64 << i;
                }
            }
            Span {
                lo: w[0],
                hi: w[1],
                inside,
            }
        })
        .collect()
}

fn measure(steps: &[Step]) -> Result<(f64, [[f64; 3]; 2])> {
    let (mut joins, mut intersections) = (0_u64, 0_u64);
    for (i, s) in steps.iter().enumerate() {
        match s.op {
            Op::Join => joins |= 1_u64 << i,
            Op::Intersect => intersections |= 1_u64 << i,
            Op::Cut => {}
        }
    }
    let [xs, ys, zs] = std::array::from_fn(|axis| spans(steps, axis));
    let mut bounds = [[f64::INFINITY; 3], [f64::NEG_INFINITY; 3]];
    let (mut volume, mut correction) = (0., 0.);
    for x in &xs {
        for y in &ys {
            for z in &zs {
                // A join sets occupied inside its box. A cut clears inside,
                // an intersection clears outside. The last assignment wins.
                let writes = (x.inside & y.inside & z.inside) ^ intersections;
                if writes == 0 || joins & (1_u64 << writes.ilog2()) == 0 {
                    continue;
                }
                for (i, axis) in [x, y, z].iter().enumerate() {
                    bounds[0][i] = bounds[0][i].min(axis.lo);
                    bounds[1][i] = bounds[1][i].max(axis.hi);
                }
                let part = (x.hi - x.lo) * (y.hi - y.lo) * (z.hi - z.lo) - correction;
                let sum = volume + part;
                correction = (sum - volume) - part;
                volume = sum;
            }
        }
    }
    ensure!(
        volume.is_finite() && volume > 0.,
        "empty or invalid box result"
    );
    Ok((volume, bounds))
}

fn project(
    design: &Design,
    stock: &Feature,
    tools: &[&Feature],
    copy: Option<(usize, &[D; 3])>,
) -> Result<Body> {
    // One bit per operation including the stock, at most 127³ cells.
    ensure!(
        tools.len() < u64::BITS as usize,
        "box history exceeds 64 steps"
    );
    let name = stock.source["body_names"][0]
        .as_str()
        .context("missing box body name")?;
    let mut steps = Vec::with_capacity(tools.len() + 1);
    for (i, f) in std::iter::once(stock)
        .chain(tools.iter().copied())
        .enumerate()
    {
        let shift = copy.filter(|(split, _)| i <= *split).map(|(_, v)| v);
        steps.push(read(design, f, i == 0, shift)?);
    }
    let (volume_mm3, bounds_mm) = measure(&steps)?;
    // Emit the original left-associated CSG, keeping all dimension formulas.
    // A pattern translates the complete prefix before any world-space cuts.
    let mut scad = String::new();
    for (i, s) in steps.iter().enumerate().rev() {
        if let Some((split, offset)) = copy
            && split == i
        {
            writeln!(scad, "translate({})", vector(offset))?;
        }
        if i > 0 {
            let function = match s.op {
                Op::Join => "union",
                Op::Cut => "difference",
                Op::Intersect => "intersection",
            };
            writeln!(scad, "{function}() {{")?;
        }
    }
    for (i, s) in steps.iter().enumerate() {
        writeln!(scad, "{}", s.scad)?;
        if i > 0 {
            scad.push_str("}\n");
        }
    }
    Ok(Body {
        name: name.to_owned(),
        scad,
        volume_mm3,
        bounds_mm,
    })
}

pub(super) fn lower(design: &Design, stock: &Feature, tools: &[&Feature]) -> Result<Body> {
    project(design, stock, tools, None)
}

/// The stock and the first `split` tools move together. Remaining tools are
/// evaluated against the copied body in the assembly's coordinate frame.
pub(super) fn lower_translated(
    design: &Design,
    stock: &Feature,
    tools: &[&Feature],
    split: usize,
    offset: &[D; 3],
) -> Result<Body> {
    ensure!(split <= tools.len(), "invalid box pattern split");
    project(design, stock, tools, Some((split, offset)))
}
