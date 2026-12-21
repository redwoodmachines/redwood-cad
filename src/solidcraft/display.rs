//! Layered display assemblies. A chamfered rounded panel and a flush insert
//! sit above an extruded line/arc plate and a set of concentric standoffs.
use super::{Body, Design, Geometry, dim};
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Value, json};
use std::{collections::BTreeSet, f64::consts::PI};

mod profile;
type Point = [f64; 2];

fn same(a: f64, b: f64) -> bool {
    (a - b).abs() < 1e-7
}
fn pos(points: &Value, index: &Value) -> Result<Point> {
    let id = index.as_u64().context("missing point index")?;
    let xy = &points[usize::try_from(id)?]["pos"];
    let p: Point = serde_json::from_value(xy.clone())?;
    ensure!(
        p.into_iter().all(|v| v.is_finite() && v.abs() <= 1e9),
        "invalid coordinate"
    );
    Ok(p)
}
fn keys(node: &Value, allowed: &[&str]) -> Result<()> {
    let map = node.as_object().context("expected object")?;
    for k in map.keys() {
        ensure!(
            allowed.contains(&k.as_str()),
            "unsupported operation field {k}"
        );
    }
    Ok(())
}
fn operation(d: &Design, node: &Value, allowed: &[&str]) -> Result<()> {
    if d.format != "solidcraft/96" {
        return keys(node, allowed);
    }
    ensure!(
        node["kernel_piece_order"] == true && node["least_face_piece_order"] == true,
        "unexpected display face ordering"
    );
    let mut fields = allowed.to_vec();
    fields.extend(["kernel_piece_order", "least_face_piece_order"]);
    if node["type"] == "chamfer" {
        ensure!(
            node["measure"] == "as_before",
            "unsupported chamfer measure"
        );
        fields.push("measure");
    }
    keys(node, &fields)
}
fn name(v: &Value) -> Result<String> {
    let names = v["body_names"].as_array().context("missing body name")?;
    ensure!(names.len() == 1, "expected a single new body");
    Ok(names[0].as_str().context("missing body name")?.into())
}

fn height(d: &Design, i: usize, direction: &str) -> Result<(f64, String)> {
    let sketch = &d.features[i - 1];
    let x = &d.features[i].source;
    let e = &x["extent"];
    operation(
        d,
        &sketch.source,
        &[
            "id",
            "name",
            "type",
            "suppressed",
            "plane",
            "sketch",
            "param_names",
        ],
    )?;
    operation(
        d,
        x,
        &[
            "id",
            "name",
            "type",
            "suppressed",
            "body_names",
            "extent",
            "operation",
            "param_names",
            "profiles",
            "sketch",
        ],
    )?;
    keys(e, &["convention", "direction", "distance"])?;
    // These profiles use literal XY points. Do not freeze a point driven by
    // another expression or a projected sketch link at its cached position.
    let profile = &sketch.source["sketch"];
    keys(profile, &["points", "curves", "constraints", "counters"])?;
    for p in profile["points"]
        .as_array()
        .context("missing sketch points")?
    {
        keys(p, &["fixed", "id", "pos"])?;
    }
    ensure!(
        sketch.source["plane"] == json!({"type":"origin","name":"XY"})
            && x["sketch"] == sketch.id
            && x["operation"] == "new_body"
            && e["direction"] == direction
            && e["convention"] == "total_distance",
        "unsupported display sketch plane or extrusion"
    );
    let length = dim(&e["distance"], d)?;
    ensure!(length.value > 0., "positive extrusion required");
    Ok((length.value, length.scad))
}

struct Panel {
    lo: Point,
    hi: Point,
    radius: f64,
    radius_expr: String,
}

/// Recognize the tangent rectangle by its directed lines, quarter arcs and
/// driving constraint. Both shape and connectivity matter.
fn rounded_panel(d: &Design) -> Result<Panel> {
    let sketch = &d.features[0].source["sketch"];
    let curves = sketch["curves"].as_array().context("panel curves")?;
    let constraints = sketch["constraints"]
        .as_array()
        .context("panel constraints")?;
    let points = &sketch["points"];
    ensure!(
        curves.len() == 8 && constraints.len() == 16,
        "expected a rounded panel"
    );
    let mut seen = BTreeSet::new();
    let mut radius = None;
    for c in constraints {
        keys(c, &["type", "id", "l", "a", "b", "c", "param", "value"])?;
        let key = match c["type"].as_str() {
            Some("horizontal" | "vertical") => {
                let l = c["l"].as_u64().context("sketch axis")?;
                ensure!(
                    l < 4 && (c["type"] == "horizontal") == (l % 2 == 0),
                    "unexpected axis"
                );
                l
            }
            Some("tangent") => {
                let a = c["a"].as_u64().context("tangent line")?;
                let b = c["b"].as_u64().context("tangent arc")?;
                ensure!(
                    a < 4 && (4..8).contains(&b) && (a == b - 4 || (a + 1) % 4 == b - 4),
                    "unexpected tangent"
                );
                4 + 2 * a + u64::from(a != b - 4)
            }
            Some("equal") => {
                let b = c["b"].as_u64().context("equal arc")?;
                ensure!(
                    c["a"] == 4 && (5..8).contains(&b),
                    "unexpected equal constraint"
                );
                12 + b - 5
            }
            Some("radius") => {
                let r = dim(&c["param"], d)?;
                ensure!(
                    c["c"] == 4
                        && r.value > 0.
                        && same(c["value"].as_f64().context("radius")?, r.value),
                    "unsupported radius"
                );
                radius = Some(r);
                15
            }
            _ => bail!("unsupported driving constraint"),
        };
        ensure!(seen.insert(key), "duplicate constraint");
    }
    let r = radius.context("missing radius")?;
    let a = pos(points, &curves[0]["a"])?;
    let b = pos(points, &curves[2]["a"])?;
    let lo = [a[0] - r.value, a[1]];
    let hi = [b[0] + r.value, b[1]];
    ensure!(
        hi[0] - lo[0] > 2. * r.value && hi[1] - lo[1] > 2. * r.value,
        "invalid fillet radius"
    );
    let signs = [[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]];
    let directions = [[0., -1.], [1., 0.], [0., 1.], [-1., 0.]];
    let mut ids = BTreeSet::new();
    for c in curves {
        keys(
            c,
            &["id", "type", "a", "b", "c", "construction", "reversed"],
        )?;
        ensure!(
            ids.insert(c["id"].as_str().context("missing curve id")?)
                && c["construction"] == false
                && !c.get("reversed").is_some_and(|v| v != false),
            "unsupported panel curve flags"
        );
    }
    for i in 0..4 {
        let arc = &curves[i + 4];
        ensure!(
            curves[i]["type"] == "line"
                && arc["type"] == "arc"
                && arc["a"] == curves[(i + 3) % 4]["b"]
                && arc["b"] == curves[i]["a"],
            "broken corner"
        );
        let center = pos(points, &arc["c"])?;
        let start = pos(points, &arc["a"])?;
        let end = pos(points, &arc["b"])?;
        for j in 0..2 {
            let corner = if signs[i][j] > 0. { hi[j] } else { lo[j] };
            ensure!(
                same(center[j], corner - signs[i][j] * r.value)
                    && same(start[j], center[j] + directions[(i + 3) % 4][j] * r.value)
                    && same(end[j], center[j] + directions[i][j] * r.value),
                "non-tangent panel profile"
            );
        }
    }
    Ok(Panel {
        lo,
        hi,
        radius: r.value,
        radius_expr: r.scad,
    })
}

fn panel_bodies(d: &Design) -> Result<Vec<Body>> {
    let src = |i: usize| &d.features[i].source;
    let Panel {
        lo: [x0, y0],
        hi: [x1, y1],
        radius: r,
        radius_expr: rr,
    } = rounded_panel(d)?;
    let (thickness, t) = height(d, 1, "positive")?;
    ensure!(
        src(1)["profiles"] == json!({"type":"all"}),
        "partial panel profile"
    );
    let panel = name(src(1))?;
    let chamfer = |i: usize, side: &str| -> Result<(f64, String)> {
        let c = src(i);
        operation(
            d,
            c,
            &[
                "id",
                "name",
                "type",
                "suppressed",
                "param_names",
                "distance",
                "body",
                "edge_names",
                "edge_refs",
                "edges",
            ],
        )?;
        let id = d.features[1].id;
        let line = src(0)["sketch"]["curves"][0]["id"]
            .as_str()
            .context("missing line id")?;
        ensure!(
            c["body"] == panel
                && c["edge_names"] == json!([format!("F{id}:side:{line}|F{id}:{side}")]),
            "unsupported chamfer edge"
        );
        let depth = dim(&c["distance"], d)?;
        ensure!(depth.value > 0. && depth.value < r, "invalid chamfer");
        Ok((depth.value, depth.scad))
    };
    let (back, cb) = chamfer(2, "start")?;
    let (front, cf) = chamfer(3, "top")?;
    ensure!(back + front < thickness, "overlapping chamfers");
    let (cut, insert) = (src(4), src(5));
    for v in [cut, insert] {
        operation(
            d,
            v,
            &[
                "id",
                "name",
                "type",
                "suppressed",
                "param_names",
                "corner",
                "height",
                "length",
                "width",
                "operation",
                "participants",
                "body_names",
            ],
        )?;
    }
    ensure!(
        cut["operation"] == "cut"
            && cut["participants"] == json!([panel])
            && insert["operation"] == "new_body"
            && ["corner", "height", "length", "width"]
                .iter()
                .all(|k| cut[*k] == insert[*k]),
        "unpaired insert"
    );
    let corner = insert["corner"].as_array().context("insert position")?;
    ensure!(corner.len() == 3, "missing insert position");
    let (x, y, z) = (
        dim(&corner[0], d)?,
        dim(&corner[1], d)?,
        dim(&corner[2], d)?,
    );
    let (w, h, depth) = (
        dim(&insert["length"], d)?,
        dim(&insert["width"], d)?,
        dim(&insert["height"], d)?,
    );
    ensure!(
        w.value > 0.
            && h.value > 0.
            && depth.value > 0.
            && z.value > 0.
            && x.value >= x0 + r
            && x.value + w.value <= x1 - r
            && y.value >= y0 + r
            && y.value + h.value <= y1 - r
            && same(z.value + depth.value, thickness),
        "insert does not lie flush inside the panel"
    );
    // Four layers with coindexed quarter arcs form the two bevels. The inner
    // lip connects directly to the floor of the insert, avoiding coplanar
    // boolean cuts. Triangles keep rounded bevels planar in exact-predicate
    // Boolean operations. OpenSCAD uses clockwise winding from the outside.
    let scad = format!(
        "let(r={rr}, b={cb}, f={cf}, t={t}, n=65, k=n*4,
    x={x}, y={y}, w={w}, h={h},
    levels=[[r-b,0],[r,b],[r,t-f],[r-f,t]],
    outline=[for (l=levels, q=[0:3], j=[0:n-1])
        let(a=90*(q+j/(n-1)), u=(q==0||q==3)?({x1})-r:({x0})+r, v=q<2?({y1})-r:({y0})+r)
        [u+l[0]*cos(a),v+l[0]*sin(a),l[1]]],
    opening=[for (level=[t,{z}], c=[[x+w,y+h],[x,y+h],[x,y],[x+w,y]]) [c[0],c[1],level]],
    sides=[for (l=[0:2], i=[0:k-1]) let(a=l*k+i,b=l*k+(i+1)%k) each [[a,a+k,b+k],[a,b+k,b]]],
    corners=[for (q=[0:3], j=[0:n-2]) let(i=3*k+q*n+j) [i+1,i,4*k+q]],
    rim=[for (q=[0:3]) let(m=(q+1)%4) [3*k+m*n,3*k+(q+1)*n-1,4*k+q,4*k+m]],
    well=[for (q=[0:3]) let(a=4*k+q,b=4*k+(q+1)%4) [a,a+4,b+4,b]])
  polyhedron(points=concat(outline,opening),
    faces=concat([[for(i=[0:k-1]) i]],sides,corners,rim,well,[[for(i=[7:-1:4]) 4*k+i]]),convexity=4);",
        x=x.scad,y=y.scad,z=z.scad,w=w.scad,h=h.scad
    );
    let insert_volume = w.value * h.value * depth.value;
    let (width, height) = (x1 - x0, y1 - y0);
    let area = width * height - (4. - PI) * r * r;
    let perimeter = 2. * (width + height) - 2. * (4. - PI) * r;
    // A cross section inset by d loses P*d - pi*d². Integrate over each bevel.
    let loss = |depth: f64| perimeter * depth.powi(2) / 2. - PI * depth.powi(3) / 3.;
    let volume = area * thickness - loss(back) - loss(front) - insert_volume;
    ensure!(volume > 0. && volume.is_finite(), "invalid panel volume");
    Ok(vec![
        Body {
            name: panel,
            scad,
            volume_mm3: volume,
            bounds_mm: [[x0, y0, 0.], [x1, y1, thickness]],
        },
        Body {
            name: name(insert)?,
            scad: format!(
                "translate([{}, {}, {}]) cube([{}, {}, 1*({})]);",
                x.scad, y.scad, z.scad, w.scad, h.scad, depth.scad
            ),
            volume_mm3: insert_volume,
            bounds_mm: [
                [x.value, y.value, z.value],
                [x.value + w.value, y.value + h.value, thickness],
            ],
        },
    ])
}

fn standoffs(d: &Design) -> Result<Vec<Body>> {
    let (depth, t) = height(d, 9, "negative")?;
    let sketch = &d.features[8].source["sketch"];
    let x = &d.features[9].source;
    let profiles = &x["profiles"];
    keys(profiles, &["loops", "type"])?;
    ensure!(
        profiles["type"] == "curves",
        "expected selected ring profiles"
    );
    let loops = profiles["loops"].as_array().context("ring profiles")?;
    let names = x["body_names"]
        .as_array()
        .context("missing standoff names")?;
    let curves = sketch["curves"].as_array().context("standoff circles")?;
    let constraints = sketch["constraints"]
        .as_array()
        .context("standoff constraints")?;
    ensure!(
        (1..=256).contains(&loops.len())
            && loops.len() == names.len()
            && loops.len() * 2 == curves.len()
            && loops.len() == constraints.len(),
        "expected one pair of circles per post"
    );
    let mut ids = BTreeSet::new();
    for c in curves {
        keys(c, &["id", "construction", "c", "r", "type"])?;
        ensure!(
            c["type"] == "circle"
                && c["construction"] == false
                && c["c"].is_u64()
                && ids.insert(c["id"].as_str().context("circle id")?),
            "invalid circle"
        );
    }
    let mut result = Vec::new();
    let mut prior: Vec<(Point, f64)> = Vec::new();
    for (group, body) in loops.iter().zip(names) {
        let [reference] = group.as_array().context("profile loop")?.as_slice() else {
            bail!("expected one outer curve")
        };
        let outer = curves
            .iter()
            .find(|c| c["id"] == *reference)
            .context("unknown outer circle")?;
        let center = &outer["c"];
        let constraint = constraints
            .iter()
            .find(|c| c["p"] == *center || c["q"] == *center)
            .context("unbound center")?;
        keys(constraint, &["id", "type", "p", "q"])?;
        ensure!(
            constraint["type"] == "coincident",
            "expected concentric circles"
        );
        let inner_center = if constraint["p"] == *center {
            &constraint["q"]
        } else {
            &constraint["p"]
        };
        let inner = curves
            .iter()
            .find(|c| c["c"] == *inner_center)
            .context("missing bore")?;
        let [x, y] = pos(&sketch["points"], center)?;
        let [ix, iy] = pos(&sketch["points"], inner_center)?;
        let r = outer["r"].as_f64().context("outer radius")?;
        let bore = inner["r"].as_f64().context("inner radius")?;
        ensure!(
            r < 1e9
                && r > bore
                && bore > 0.
                && same(x, ix)
                && same(y, iy)
                && prior
                    .iter()
                    .all(|&([u, v], other)| libm::hypot(x - u, y - v) > r + other),
            "invalid or overlapping standoffs"
        );
        prior.push(([x, y], r));
        result.push(Body{
            name:body.as_str().context("standoff name")?.into(),
            scad:format!("translate([{x}, {y}, -({t})]) linear_extrude(height={t}) difference() {{ circle(r={r}, $fn=320); circle(r={bore}, $fn=320); }}"),
            volume_mm3: PI*(r*r-bore*bore)*depth,
            bounds_mm:[[x-r,y-r,-depth],[x+r,y+r,0.]],
        });
    }
    Ok(result)
}

pub(super) fn eligible(design: &Design) -> bool {
    let pattern = [
        "sketch", "extrude", "chamfer", "chamfer", "box", "box", "sketch", "extrude", "sketch",
        "extrude",
    ];
    design
        .features
        .iter()
        .map(|op| op.kind.as_str())
        .eq(pattern)
        && design.features.iter().all(|op| !op.suppressed)
}

pub(super) fn lower(design: &Design) -> Result<Option<Geometry>> {
    let f = &design.features;
    if !eligible(design) {
        return Ok(None);
    }
    let mut bodies = panel_bodies(design)?;
    let (depth, t) = height(design, 7, "negative")?;
    ensure!(
        f[7].source["profiles"] == json!({"type":"all"}),
        "partial plate profile"
    );
    let plate = profile::closed(&f[6].source["sketch"])?;
    let [[x0, y0], [x1, y1]] = plate.bounds;
    bodies.push(Body {
        name: name(&f[7].source)?,
        scad: format!(
            "translate([0,0,-({t})]) linear_extrude(height={t}) {}",
            plate.polygon
        ),
        volume_mm3: plate.area * depth,
        bounds_mm: [[x0, y0, -depth], [x1, y1, 0.]],
    });
    bodies.extend(standoffs(design)?);
    let mut names = BTreeSet::new();
    ensure!(
        bodies
            .iter()
            .all(|b| !b.name.trim().is_empty() && names.insert(&b.name)),
        "ambiguous display body names"
    );
    Ok(Some(Geometry {
        consumed: f.len(),
        bodies,
    }))
}
