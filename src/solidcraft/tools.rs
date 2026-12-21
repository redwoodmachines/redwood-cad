//! Preserve ordered primitive operations around a checked rounded extrusion.
//! Each tool supplies both a dimensioned OpenSCAD expression and numerical
//! operands for the independent cross-section volume estimate.
use super::{
    Design, DimExpr as D, Feature, Geometry, blend, channel, dim,
    expr::feature_scalar,
    integrator::{self, Stock, Tool},
    stadium,
};
use anyhow::{Context, Result, bail};
use serde_json::Value;

fn vector(v: &Value, mut read: impl FnMut(&Value) -> Result<D>) -> Result<[D; 3]> {
    let [x, y, z] = v.as_array().context("missing XYZ vector")?.as_slice() else {
        bail!("expected three coordinates")
    };
    Ok([read(x)?, read(y)?, read(z)?])
}

fn script([x, y, z]: &[D; 3]) -> String {
    format!("[{}, {}, {}]", x.scad, y.scad, z.scad)
}

fn tool(design: &Design, f: &Feature) -> Result<Option<(Tool, String)>> {
    let s = &f.source;
    if f.kind == "fillet" {
        return Ok(None);
    }
    let height = dim(&s["height"], design)?;
    let pair = match f.kind.as_str() {
        "box" => {
            let position = vector(&s["corner"], |v| dim(v, design))?;
            let lengths = [
                dim(&s["length"], design)?,
                dim(&s["width"], design)?,
                height,
            ];
            let size = lengths.each_ref().map(|d| d.value);
            let centered = s["centred"] == true;
            let center = std::array::from_fn(|i| {
                position[i].value + if centered { 0. } else { size[i] / 2. }
            });
            let scad = format!(
                "let(size={}) assert(min(size)>0) translate({}) cube(size, center={centered});",
                script(&lengths),
                script(&position)
            );
            (Tool::Box { center, size }, scad)
        }
        "cylinder" => {
            let p = vector(&s["base"], |v| dim(v, design))?;
            let unit = vector(&s["axis"], |v| feature_scalar(v, design))?;
            let axis = unit.each_ref().map(|d| d.value);
            if axis[0] != 0. {
                return Ok(None);
            }
            let radius = dim(&s["radius"], design)?;
            // Map local Z to the declared unit vector and keep local X
            // fixed to match surface seams along analytic blends.
            let scad = format!(
                "let(v={}, r={}, h={})
assert(r>0 && h>0 && v[0]==0 && abs(norm(v)-1)<1e-10)
let(y=v[1]/norm(v), z=v[2]/norm(v))
translate({}) multmatrix([[1,0,0,0],[0,z,y,0],[0,-y,z,0],[0,0,0,1]])
  cylinder(r=r,h=h,$fn=256);",
                script(&unit),
                radius.scad,
                height.scad,
                script(&p)
            );
            (
                Tool::Cylinder {
                    base: p.map(|d| d.value),
                    axis,
                    radius: radius.value,
                    height: height.value,
                },
                scad,
            )
        }
        _ => return Ok(None),
    };
    Ok(Some(pair))
}

pub(super) fn lower(design: &Design) -> Result<Geometry> {
    let Some(profile) = stadium::profile(design)? else {
        return Ok(Geometry {
            consumed: 0,
            bodies: vec![],
        });
    };
    let mut bottom = profile.center.each_ref().map(|d| d.value);
    bottom[2] -= profile.height.value / 2.;
    let stock = Stock {
        center: bottom,
        span: profile.span.value,
        radius: profile.radius.value,
        height: profile.height.value,
        round: profile.round.value,
    };
    let mut body = profile.body();
    let mut tools = vec![];
    for f in design.features.iter().skip(4).take(16) {
        let Some((shape, scad)) = tool(design, f)? else {
            break;
        };
        let join = f.source["operation"] == "join";
        tools.push((join, shape));
        let boolean = if join { "union" } else { "difference" };
        body.scad = format!("{boolean}() {{\n{}\n{scad}\n}}", body.scad);
    }
    if !tools.is_empty() {
        (body.volume_mm3, body.bounds_mm) = integrator::measure(stock, &tools)?;
        body.scad.insert_str(
            0,
            "// Reported volume is a numerical estimate of the projected geometry.\n",
        );
    }
    // Stop at the first unsupported operation. The caller marks this
    // projection partial and requires a loss opt-in. Both extensions check
    // their entire domain before mutating the current shape.
    let mut consumed = 4 + tools.len();
    if let Some(round) = design.features.get(consumed)
        && round.kind == "fillet"
        && let [tube, cuts @ ..] = &design.features[4..consumed]
    {
        let cuts = cuts.iter().collect::<Vec<_>>();
        match blend::apply(design, &profile, tube, &cuts, round, &mut body) {
            Ok(low) => {
                consumed += 1;
                if consumed < design.features.len() {
                    if channel::apply(design, &stock, &tools, low, &mut body).is_ok() {
                        consumed += 2;
                    } else {
                        body.scad.push_str("\n// Further features fall outside the supported through-notch profile.");
                    }
                }
            }
            Err(_) => body
                .scad
                .push_str("\n// Fillet falls outside the supported tube and wall blend profile."),
        }
    }
    Ok(Geometry {
        consumed,
        bodies: vec![body],
    })
}
