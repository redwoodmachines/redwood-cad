//! A bottom opening across the straight part of an X stadium, with two
//! quarter rounds on its upper edges. Earlier cuts may pass through the
//! flat middle. Subtract only the material still present after those cuts.
use super::{
    Body, Design, Feature, dim,
    integrator::{Stock, Tool},
};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::f64::consts::PI;

const EPS: f64 = 1e-8;

#[derive(Clone, Copy)]
struct Line {
    b: f64,
    m: f64,
}
impl Line {
    fn at(self, s: f64) -> f64 {
        self.b + self.m * s
    }
}

/// A finite YZ-axis bore with all of its X extent in the flat opening.
/// Use coordinates t along the unit axis (uy,uz), s along (uz,-uy).
/// At fixed s the bore is a rectangle of width 2*sqrt(r²-s²) in X.
/// The YZ window and end caps clip t to the maximum of lower lines and
/// minimum of upper lines. Those active lines only change at crossings.
fn bore(tool: Tool, y: [f64; 2], z: [f64; 2]) -> Result<f64> {
    let Tool::Cylinder {
        base,
        axis: [_, uy, uz],
        radius: r,
        height,
    } = tool
    else {
        bail!("expected a cylindrical bore")
    };
    // Tool::bounds has already checked dimensions and the YZ unit axis.
    let norm = (uy * uy + uz * uz).sqrt();
    let (uy, uz) = (uy / norm, uz / norm);
    let mut slabs = vec![[Line { b: 0., m: 0. }, Line { b: height, m: 0. }]];
    let (mut lo, mut hi) = (-r, r);
    for (origin, along, across, window) in [(base[1], uy, uz, y), (base[2], uz, -uy, z)] {
        if along == 0. {
            let [a, b] = window.map(|p| (p - origin) / across);
            lo = lo.max(a.min(b));
            hi = hi.min(a.max(b));
        } else {
            ensure!(along.abs() > EPS, "ill-conditioned bore angle");
            let mut pair = window.map(|p| Line {
                b: (p - origin) / along,
                m: -across / along,
            });
            if along < 0. {
                pair.swap(0, 1);
            }
            slabs.push(pair);
        }
    }
    if lo >= hi {
        return Ok(0.);
    }
    let mut splits = vec![lo, hi];
    let lines = slabs.as_flattened();
    for (i, a) in lines.iter().enumerate() {
        for b in &lines[..i] {
            if a.m != b.m {
                let s = (b.b - a.b) / (a.m - b.m);
                if s > lo && s < hi {
                    splits.push(s);
                }
            }
        }
    }
    splits.sort_by(f64::total_cmp);
    // Antiderivatives of the circular chord width and its first moment.
    let moments = |s: f64| {
        let x = ((r - s) * (r + s)).sqrt();
        [
            s * x + r * r * libm::asin((s / r).clamp(-1., 1.)),
            -2. / 3. * x * x * x,
        ]
    };
    let mut volume = 0.;
    for range in splits.windows(2) {
        let s = (range[0] + range[1]) / 2.;
        let [mut lower, mut upper] = slabs[0];
        for &[a, b] in &slabs[1..] {
            if a.at(s) > lower.at(s) {
                lower = a;
            }
            if b.at(s) < upper.at(s) {
                upper = b;
            }
        }
        if upper.at(s) > lower.at(s) {
            let p = moments(range[0]);
            let q = moments(range[1]);
            volume += (upper.b - lower.b) * (q[0] - p[0]) + (upper.m - lower.m) * (q[1] - p[1]);
        }
    }
    ensure!(volume.is_finite() && volume >= 0., "invalid bore overlap");
    Ok(volume)
}

fn top_edges(cut: &Feature, fillet: &Feature) -> Result<()> {
    ensure!(
        cut.kind == "box"
            && cut.source["operation"] == "cut"
            && cut.source["centred"] == true
            && fillet.kind == "fillet",
        "expected a centered channel and its top fillets"
    );
    let names = fillet.source["edge_names"]
        .as_array()
        .context("missing channel edges")?;
    ensure!(names.len() == 2, "expected two rounded channel edges");
    for side in ["+x", "-x"] {
        let a = format!("F{}:{side}", cut.id);
        let b = format!("F{}:+z", cut.id);
        ensure!(
            names.iter().filter_map(Value::as_str).any(|s| s
                .split_once('|')
                .is_some_and(|(p, q)| (p == a && q == b) || (p == b && q == a))),
            "fillet is not on the channel's top edges"
        );
    }
    Ok(())
}

/// Called after the single-body program, stadium tools and rolling fillet
/// have all been checked. The incoming prefix volume can be numerical. Only
/// the incremental channel volume has a closed-form integral here.
pub(super) fn apply(
    design: &Design,
    stock: &Stock,
    tools: &[(bool, Tool)],
    blend_min_z: f64,
    body: &mut Body,
) -> Result<()> {
    let [blend, cut, fillet] = design
        .features
        .get(4 + tools.len()..)
        .context("missing channel sequence")?
    else {
        bail!("expected a final blend and two channel operations")
    };
    ensure!(
        blend.kind == "fillet",
        "channel requires the checked tube blend"
    );
    top_edges(cut, fillet)?;
    let s = &cut.source;
    let [x, y, z] = s["corner"]
        .as_array()
        .context("missing channel center")?
        .as_slice()
    else {
        bail!("expected a 3D channel center")
    };
    let (x, y, z) = (dim(x, design)?, dim(y, design)?, dim(z, design)?);
    let w = dim(&s["length"], design)?;
    let d = dim(&s["width"], design)?;
    let h = dim(&s["height"], design)?;
    let q = dim(&fillet.source["radius"], design)?;
    let notch = Tool::Box {
        center: [x.value, y.value, z.value],
        size: [w.value, d.value, h.value],
    };
    let [lo, hi] = notch.bounds()?;
    let [cx, cy, bottom] = stock.center;
    let depth = hi[2] - bottom;
    let wall = [cy - stock.radius, cy + stock.radius];
    ensure!(
        lo[0] > cx - stock.span / 2. + EPS
            && hi[0] < cx + stock.span / 2. - EPS
            && lo[1] < wall[0] - EPS
            && hi[1] > wall[1] + EPS
            && lo[2] < bottom - EPS
            && hi[2] < bottom + stock.height - stock.round - EPS
            && hi[2] < blend_min_z - EPS,
        "channel must cross only the straight bottom of the bridge"
    );
    ensure!(
        q.value > EPS && 2. * q.value + EPS < w.value && q.value + EPS < depth,
        "invalid upper channel rounds"
    );

    let mut removed = 2. * stock.radius * (w.value * depth - (2. - PI / 2.) * q.value.powi(2));
    let mut bores = Vec::<[f64; 2]>::new();
    for &(join, tool) in tools {
        let [a, b] = tool.bounds()?;
        if (0..3).any(|i| b[i] < lo[i] - EPS || a[i] > hi[i] + EPS) {
            continue;
        }
        ensure!(
            !join
                && matches!(tool, Tool::Cylinder { .. })
                && a[0] > lo[0] + q.value + EPS
                && b[0] < hi[0] - q.value - EPS
                && bores.iter().all(|p| p[1] < a[0] - EPS || p[0] > b[0] + EPS),
            "unverified channel overlap with another operation or a rounded corner"
        );
        removed -= bore(tool, wall, [bottom, hi[2]])?;
        bores.push([a[0], b[0]]);
    }
    ensure!(
        removed > 0. && body.volume_mm3 > removed,
        "invalid channel removal"
    );
    // The strict X margins leave surviving bottom and side strips on both
    // sides of the notch. Joins are disjoint and the outer bounds survive.
    body.volume_mm3 -= removed;
    // Sketch in XZ and sweep toward -Y. Only the upper corners are rounded.
    body.scad = format!(
        "difference() {{
  union() {{
{before}
  }}
  let(nx=({x}), ny=({y}), nz=({z}), nw=({w}), nd=({d}), nh=({h}), nq=({q}), n=128)
    assert(nq>0 && nw>2*nq && nh>nq && nd>0)
    translate([nx,ny+nd/2,nz-nh/2]) rotate([90,0,0])
      linear_extrude(height=nd) polygon(points=concat(
        [[-nw/2,0],[nw/2,0]],
        [for(i=[0:n]) let(a=90*i/n) [nw/2-nq+nq*cos(a),nh-nq+nq*sin(a)]],
        [for(i=[0:n]) let(a=90+90*i/n) [-nw/2+nq+nq*cos(a),nh-nq+nq*sin(a)]]));
}}",
        before = body.scad,
        x = x.scad,
        y = y.scad,
        z = z.scad,
        w = w.scad,
        d = d.scad,
        h = h.scad,
        q = q.scad
    );
    Ok(())
}
