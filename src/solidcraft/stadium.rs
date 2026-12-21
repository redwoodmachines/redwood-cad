//! A stadium extruded along +Z, with a single fillet propagated along its
//! tangent upper perimeter. The end cylinders and bridge must agree exactly
//! (within roundoff) at the current dimensions and after downstream edits.
use super::{
    Body, Design, DimExpr as D, Feature, dim,
    enclosures::{feature, new_body},
};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::{f64::consts::PI, fmt::Write};

const EPS: f64 = 1e-8;

pub(super) struct Stadium {
    pub name: String,
    /// Centre of the original rectangular bridge, before the upper fillet.
    pub center: [D; 3],
    pub span: D,
    pub radius: D,
    pub height: D,
    pub round: D,
    guards: String,
}

fn point(v: &Value, d: &Design) -> Result<[D; 3]> {
    let [x, y, z] = v.as_array().context("missing position")?.as_slice() else {
        bail!("expected a 3D point");
    };
    Ok([dim(x, d)?, dim(y, d)?, dim(z, d)?])
}

fn top_edge(d: &Design, first: &Feature, bridge: &Feature, fillet: &Feature) -> Result<()> {
    let f = &fillet.source;
    let mut keys = vec!["edge_names", "edge_refs", "edges", "radius", "body"];
    if d.format == "solidcraft/96" {
        ensure!(f["overflow"] == "roll_past", "unsupported fillet overflow");
        keys.push("overflow");
    }
    feature(fillet, &keys)?;
    let [name] = f["edge_names"]
        .as_array()
        .context("unnamed fillet edge")?
        .as_slice()
    else {
        bail!("expected one tangent top edge");
    };
    // The first cap owns the merged top face. Either long upper edge starts
    // the same tangent chain. Saved hit points may predate a height edit.
    ensure!(
        ["+y", "-y"].iter().any(|side| {
            let a = format!("F{}:top", first.id);
            let b = format!("F{}:{side}", bridge.id);
            name == &format!("{a}|{b}") || name == &format!("{b}|{a}")
        }),
        "fillet does not name a bridge top edge"
    );
    let [pick] = f["edge_refs"]
        .as_array()
        .context("missing edge reference")?
        .as_slice()
    else {
        bail!("ambiguous edge reference");
    };
    let [dir, y, z]: [f64; 3] = serde_json::from_value(pick["dir"].clone())?;
    let _: [[f64; 3]; 1] = serde_json::from_value(f["edges"].clone())?;
    let _: [f64; 3] = serde_json::from_value(pick["min"].clone())?;
    let _: [f64; 3] = serde_json::from_value(pick["max"].clone())?;
    ensure!(
        pick.as_object().is_some_and(|o| o.len() == 3) && dir.abs() == 1. && y == 0. && z == 0.,
        "unsupported bridge edge reference"
    );
    Ok(())
}

pub(super) fn profile(d: &Design) -> Result<Option<Stadium>> {
    let [a, b, bridge, fillet, ..] = d.features.as_slice() else {
        return Ok(None);
    };
    if a.kind != "cylinder"
        || b.kind != "cylinder"
        || bridge.kind != "box"
        || fillet.kind != "fillet"
        || a.source["operation"] != "new_body"
        || b.source["operation"] != "join"
        || bridge.source["operation"] != "join"
        || bridge.source["centred"] != true
    {
        return Ok(None);
    }
    feature(
        a,
        &[
            "axis",
            "base",
            "height",
            "operation",
            "radius",
            "body_names",
        ],
    )?;
    feature(
        b,
        &[
            "axis",
            "base",
            "height",
            "operation",
            "radius",
            "participants",
        ],
    )?;
    feature(
        bridge,
        &[
            "centred",
            "corner",
            "length",
            "width",
            "height",
            "operation",
            "participants",
        ],
    )?;
    top_edge(d, a, bridge, fillet)?;
    let name = new_body(a)?;
    ensure!(!name.trim().is_empty(), "missing stadium body name");
    ensure!(
        fillet.source.get("body").is_none_or(|v| v == &name)
            && [b, bridge].iter().all(|f| f
                .source
                .get("participants")
                .is_none_or(|v| v.as_array().is_some_and(|a| a.len() == 1 && a[0] == name))),
        "stadium operations on different bodies"
    );
    let stock = &bridge.source;
    let center = point(&stock["corner"], d)?;
    let span = dim(&stock["length"], d)?;
    let height = dim(&stock["height"], d)?;
    let radius = dim(&a.source["radius"], d)?;
    let round = dim(&fillet.source["radius"], d)?;
    ensure!(
        span.value > EPS
            && round.value > EPS
            && radius.value > round.value + EPS
            && height.value > round.value + EPS,
        "invalid stadium dimensions or fillet radius"
    );

    // Keep the dimensional equalities in the OpenSCAD view. A change that
    // breaks tangency must never silently turn a different profile into this one.
    let mut guards = String::new();
    let mut check = |v: D, expected: f64, expr: &str| -> Result<()> {
        ensure!(
            (v.value - expected).abs() <= EPS,
            "non-tangent or misaligned bridge"
        );
        writeln!(guards, "assert(abs(({}) - ({expr})) <= eps)", v.scad)?;
        Ok(())
    };
    check(dim(&stock["width"], d)?, 2. * radius.value, "2*r")?;
    check(dim(&b.source["radius"], d)?, radius.value, "r")?;
    let mut right = false;
    for (i, cap) in [a, b].iter().enumerate() {
        let axis: [f64; 3] = serde_json::from_value(cap.source["axis"].clone())?;
        ensure!(axis == [0., 0., 1.], "expected +Z cap axis");
        let [x, y, z] = point(&cap.source["base"], d)?;
        if i == 0 {
            right = x.value > center[0].value;
        }
        if right {
            check(x, center[0].value + span.value / 2., "cx+s/2")?;
        } else {
            check(x, center[0].value - span.value / 2., "cx-s/2")?;
        }
        right = !right;
        check(y, center[1].value, "cy")?;
        check(z, center[2].value - height.value / 2., "cz-h/2")?;
        check(dim(&cap.source["height"], d)?, height.value, "h")?;
    }
    Ok(Some(Stadium {
        name,
        center,
        span,
        radius,
        height,
        round,
        guards,
    }))
}

impl Stadium {
    pub(super) fn body(&self) -> Body {
        let [cx, cy, cz] = &self.center;
        let (s, r, h, q) = (
            self.span.value,
            self.radius.value,
            self.height.value,
            self.round.value,
        );
        let a = r - q;
        // Integrate A(t)=2*s*t+pi*t² over the constant section, then over
        // t=a+sqrt(q²-u²) along the top quarter circle for u in [0,q].
        let volume_mm3 = (2. * s * r + PI * r * r) * (h - q)
            + 2. * s * q * (a + PI * q / 4.)
            + PI * q * (a * a + PI * a * q / 2. + 2. * q * q / 3.);
        let half = [s / 2. + r, r, h / 2.];
        let bounds_mm =
            [-1., 1.].map(|sign| std::array::from_fn(|i| self.center[i].value + sign * half[i]));
        // Coindexed CCW rings. The two cap faces are planar. Triangles on the
        // fillet avoid CGAL's exact coplanarity checks on rounded coordinates.
        let scad = format!(
            "let(cx=({x}), cy=({y}), cz=({z}), s=({span}), r=({radius}), h=({height}), q=({round}), eps={EPS})
assert(s>eps && q>eps && r>q+eps && h>q+eps)
{guards}let(n=128, m=32, k=2*(n+1),
    rings=concat([[r,0]], [for(i=[0:m]) let(a=90*i/m) [r-q+q*cos(a),h-q+q*sin(a)]]),
    pts=[for(layer=rings,side=[0:1],i=[0:n])
        let(theta=180*(side+i/n)-90)
        [cx+(side==0?s/2:-s/2)+layer[0]*cos(theta),cy+layer[0]*sin(theta),cz-h/2+layer[1]]],
    sides=[for(j=[0:m],i=[0:k-1]) let(a=j*k+i,b=j*k+(i+1)%k) each [[a,a+k,b+k],[a,b+k,b]]],
    bottom=[for(i=[0:k-1]) i], top=[for(i=[k-1:-1:0]) (m+1)*k+i])
  polyhedron(points=pts, faces=concat([bottom],sides,[top]), convexity=2);",
            x=cx.scad,y=cy.scad,z=cz.scad,span=self.span.scad,radius=self.radius.scad,
            height=self.height.scad,round=self.round.scad,guards=self.guards
        );
        Body {
            name: self.name.clone(),
            scad,
            volume_mm3,
            bounds_mm,
        }
    }
}
