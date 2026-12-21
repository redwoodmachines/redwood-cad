//! A constant-radius rolling ball joins an inclined tube to the front wall
//! of a stadium. Its rail can continue onto the tangent top round.
mod volume;

use super::{Body, Design, DimExpr as D, Feature, dim, expr::feature_scalar, stadium::Stadium};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::{f64::consts::PI, fmt::Write};

const N: usize = 256;
const EPS: f64 = 1e-7;

fn vector(v: &Value, d: &Design, scalar: bool) -> Result<[D; 3]> {
    let [a, b, c] = v.as_array().context("missing vector")?.as_slice() else {
        bail!("expected a three-component vector")
    };
    let parse = if scalar { feature_scalar } else { dim };
    Ok([parse(a, d)?, parse(b, d)?, parse(c, d)?])
}
fn xyz([a, b, c]: &[D; 3]) -> String {
    format!("[{}, {}, {}]", a.scad, b.scad, c.scad)
}

struct Tube {
    base: [D; 3],
    axis: [D; 3],
    radius: D,
    length: D,
}
impl Tube {
    fn read(d: &Design, f: &Feature) -> Result<Self> {
        let v = &f.source;
        ensure!(f.kind == "cylinder" && !f.suppressed, "expected a cylinder");
        let tube = Self {
            base: vector(&v["base"], d, false)?,
            axis: vector(&v["axis"], d, true)?,
            radius: dim(&v["radius"], d)?,
            length: dim(&v["height"], d)?,
        };
        ensure!(
            tube.radius.value > EPS && tube.length.value > EPS,
            "invalid tube"
        );
        Ok(tube)
    }
}

struct Frame {
    origin: [f64; 3], // centreline intersection with the flat wall
    c: f64,
    s: f64,
    reach: f64,
    clear: f64,
}

impl Frame {
    // Every blend vertex is within f+inset (in radial projection) of
    // the offset rail. The chord between neighbouring samples reduces
    // its guaranteed radial clearance by the cosine of the half step.
    fn cuts(&self, d: &Design, cuts: &[&Feature]) -> Result<String> {
        let [x, y, z] = self.origin;
        let mut guards = String::new();
        for cut in cuts {
            let v = &cut.source;
            ensure!(
                v["operation"] == "cut" && !cut.suppressed,
                "unexpected tool before fillet"
            );
            match cut.kind.as_str() {
                "box" if v["centred"] == true => {
                    let center = vector(&v["corner"], d, false)?;
                    let length = dim(&v["length"], d)?;
                    ensure!(
                        length.value > 0.
                            && (center[0].value - x).abs() > self.reach + length.value / 2. + EPS,
                        "box can reach the blend"
                    );
                    writeln!(
                        guards,
                        "assert(abs(({})-x)>r+({})/2+eps)",
                        center[0].scad, length.scad
                    )?;
                }
                "cylinder" => {
                    let t = Tube::read(d, cut)?;
                    let base = t.base.each_ref().map(|v| v.value);
                    let end = std::array::from_fn(|i| base[i] + t.axis[i].value * t.length.value);
                    let radial = |[a, b, e]: [f64; 3]| {
                        libm::hypot(a - x, self.c * (e - z) - self.s * (b - y))
                    };
                    let margin = t.radius.value + EPS;
                    ensure!(
                        base[0].min(end[0]) > x + self.reach + margin
                            || base[0].max(end[0]) < x - self.reach - margin
                            || radial(base).max(radial(end)) + margin < self.clear,
                        "cylinder can reach the blend"
                    );
                    writeln!(
                        guards,
                        "let(a0={}, a1=a0+({})*{}, margin=({})+eps)
assert(min(a0[0],a1[0])>x+r+margin || max(a0[0],a1[0])<x-r-margin ||
    max([for (p=[a0,a1]) norm([p[0]-x,c*(p[2]-z)-s*(p[1]-y)])])+margin<clear)",
                        xyz(&t.base),
                        t.length.scad,
                        xyz(&t.axis),
                        t.radius.scad
                    )?;
                }
                _ => bail!("no clearance proof for this cutting tool"),
            }
        }
        Ok(guards)
    }
}

fn selected(d: &Design, tube: &Feature, blend: &Feature) -> Result<()> {
    let wall = d.features.get(2).context("missing bridge")?;
    ensure!(
        tube.source["operation"] == "join" && blend.kind == "fillet" && !blend.suppressed,
        "expected a joined cylinder and an active fillet"
    );
    let mut found = [false; 2];
    let edges = blend.source["edge_names"]
        .as_array()
        .context("missing fillet topology")?;
    ensure!(
        edges.len() == 2,
        "expected both halves of the elliptical intersection"
    );
    for edge in edges {
        let (left, right) = edge
            .as_str()
            .and_then(|s| s.split_once('|'))
            .context("invalid fillet edge")?;
        let plane = format!("F{}:-y", wall.id);
        let curve = if left == plane {
            right
        } else if right == plane {
            left
        } else {
            bail!("not the front wall")
        };
        let i = match curve.strip_prefix(&format!("F{}:side~", tube.id)) {
            Some("1") => 0,
            Some("2") => 1,
            _ => bail!("unrecognized tube edge"),
        };
        ensure!(!found[i], "duplicate blend edge");
        found[i] = true;
    }
    Ok(())
}

/// Earlier cuts must miss the entire swept fillet, including its small
/// interior overlap. Returns the lowermost contact for later cut checks.
pub(super) fn apply(
    d: &Design,
    stock: &Stadium,
    tube: &Feature,
    cuts: &[&Feature],
    blend: &Feature,
    body: &mut Body,
) -> Result<f64> {
    selected(d, tube, blend)?;
    let t = Tube::read(d, tube)?;
    let size = dim(&blend.source["radius"], d)?;
    let [dx, c, s] = t.axis.each_ref().map(|v| v.value);
    ensure!(
        dx == 0. && c > 0. && s < 0. && (c * c + s * s - 1.).abs() <= 1e-10,
        "expected a downward YZ tube"
    );
    let [cx, cy, cz] = stock.center.each_ref().map(|v| v.value);
    let [x, by, bz] = t.base.each_ref().map(|v| v.value);
    let y = cy - stock.radius.value;
    let crossing = (y - by) / c;
    let z = bz + crossing * s;
    let (rt, f, q) = (t.radius.value, size.value, stock.round.value);
    let r = rt + f;
    let inset = 0.04 * rt.min(f).min(q);
    let top = cz + stock.height.value / 2. - z;
    let shoulder = top - q;
    let low = (-s * f - r) / c;
    let switch = c * shoulder + s * f;
    ensure!(
        f > EPS
            && rt > EPS
            && shoulder * c > rt + EPS
            && switch > EPS
            && top - stock.height.value + EPS < low
            && low < -f - inset
            && (x - cx).abs() + r + EPS < stock.span.value / 2.,
        "blend crosses an unsupported wall boundary"
    );
    ensure!(
        crossing + (-f + s * r) / c > EPS
            && crossing + (inset - s * (rt - inset)) / c < t.length.value - EPS,
        "blend can reach a tube cap"
    );
    let max_sin = (r + s * q - c * shoulder) / (q + f);
    ensure!(max_sin < c - EPS, "blend reaches the crown");
    let phi = if r > switch {
        libm::asin(max_sin) - libm::atan2(s, c)
    } else {
        0.
    };
    ensure!(
        q - (q + f) * libm::cos(phi) < -EPS,
        "offset rail enters the wall"
    );
    let high = if r > switch {
        shoulder + (q + f) * libm::sin(phi)
    } else {
        (r - s * f) / c
    };
    ensure!(
        y - 2. * f >= body.bounds_mm[0][1]
            && y + f <= body.bounds_mm[1][1]
            && z + low >= body.bounds_mm[0][2]
            && z + high + f <= body.bounds_mm[1][2]
            && x - r >= body.bounds_mm[0][0]
            && x + r <= body.bounds_mm[1][0],
        "blend can change exterior bounds"
    );

    // Sufficient positive-Jacobian test. On the rounded rail U·V is
    // quadratic in sin(theta). Its minimum bounds the angular speed of
    // the interpolated normal throughout the section, including its ends.
    let u = ((c * shoulder - s * q) / (2. * r)).clamp((switch / r).min(1.), 1.);
    let m = (u * (r * u + s * q - c * shoulder) / (q + f)).min(0.);
    ensure!(
        r * c > f + EPS
            && (r <= switch
                || f * f * (1. / (r * r) + 1. / ((q + f) * (q + f)) - 2. * m / (r * (q + f)))
                    < 1. - m * m - EPS),
        "possible rolling-ball singularity"
    );
    let clear = r * libm::cos(PI / N as f64) - f - inset;
    let guards = Frame {
        origin: [x, y, z],
        c,
        s,
        reach: r,
        clear,
    }
    .cuts(d, cuts)?;
    let added = volume::added_volume(c, s, top, q, rt, f).context("unresolved blend integral")?;
    let mesh=format!(
        "let(o={}, span=({}), rad=({}), tall=({}), q=({}), b={}, axis={}, ht=({}), rt=({}), f=({}), eps={EPS}, n={N}, steps=24,
    x=b[0], y=o[1]-rad, c=axis[1], s=axis[2], crossing=(y-b[1])/c, z=b[2]+crossing*s,
    r=rt+f, inset=0.04*min(rt,f,q), clear=r*cos(180/n)-f-inset,
    top=o[2]+tall/2-z, shoulder=top-q, low=(-s*f-r)/c, change=c*shoulder+s*f,
    maxsin=(r+s*q-c*shoulder)/(q+f), angle=atan2(s,c),
    u=max(min(1,change/r),min(1,(c*shoulder-s*q)/(2*r))), m=min(0,u*(r*u+s*q-c*shoulder)/(q+f)))
assert(axis[0]==0 && c>0 && s<0 && abs(c*c+s*s-1)<=1e-10)
assert(f>eps && rt>eps && shoulder*c>rt+eps && change>eps && top-tall+eps<low && low < -f-inset)
assert(abs(x-o[0])+r+eps<span/2 && crossing+(-f+s*r)/c>eps && crossing+(inset-s*(rt-inset))/c<ht-eps)
assert(maxsin<c-eps && (r<=change || q-(q+f)*cos(asin(maxsin)-angle) < -eps))
assert(r*c>f+eps && (r<=change || f*f*(1/(r*r)+1/((q+f)*(q+f))-2*m/(r*(q+f)))<1-m*m-eps))
{guards}let(k=steps+4,
    rows=[for(i=[0:n-1]) let(theta=360*i/n, st=sin(theta), ct=cos(theta),
      phi=r*st>change?asin((r*st+s*q-c*shoulder)/(q+f))-angle:0,
      U=[ct,-s*st,c*st], V=[0,-cos(phi),sin(phi)], arc=acos(U*V),
      C=[r*ct,q-(q+f)*cos(phi),phi>0?shoulder+(q+f)*sin(phi):(r*st-s*f)/c],
      I=[(rt-inset)*ct,inset,((rt-inset)*st+s*inset)/c])
      concat([for(j=[0:steps]) let(beta=arc*j/steps)
        C-(f/sin(arc))*(sin(arc-beta)*U+sin(beta)*V)],
        [C-(f+inset)*V,I,C-(f+inset)*U])],
    pts=[for(row=rows) each row],
    tris=[for(i=[0:n-1],j=[0:k-1]) let(v=(i+1)%n,w=(j+1)%k,a=i*k+j,b=v*k+j,c=v*k+w,d=i*k+w)
      each [[a,b,c],[a,c,d]]])
  translate([x,y,z]) polyhedron(points=pts,faces=tris,convexity=6);",
        xyz(&stock.center),stock.span.scad,stock.radius.scad,stock.height.scad,stock.round.scad,
        xyz(&t.base),xyz(&t.axis),t.length.scad,t.radius.scad,size.scad
    );
    body.scad = format!("union() {{\n{}\n{mesh}\n}}", body.scad);
    body.volume_mm3 += added;
    Ok(z + low)
}
