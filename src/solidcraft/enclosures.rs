//! A checked SolidCraft prefix. A stock prism and any nested top pockets
//! remain editable through their original dimension expressions.
//! A vertical four-edge fillet is a rounded rectangle in the XY section.
use super::{Body, Design, DimExpr as D, Feature, Geometry, dim, expr::Dimensions};
use crate::scad_source::{BoundCsg, Dim, Node};
use anyhow::{Context, Result, ensure};
use serde_json::{Value, json};
use std::{collections::BTreeSet, f64::consts::PI};

fn add(a: &D, b: &D) -> D {
    D {
        value: a.value + b.value,
        scad: format!("(({}) + ({}))", a.scad, b.scad),
    }
}
fn neg(a: &D) -> D {
    D {
        value: -a.value,
        scad: format!("(-({}))", a.scad),
    }
}
fn center(a: &D) -> D {
    D {
        value: -a.value / 2.,
        scad: format!("(-({}) / 2)", a.scad),
    }
}

/// Ignore labels and counters only. Unknown properties can change a direction,
/// reference, coordinate system, construction state or selected profile.
fn fields(v: &Value, known: &[&str]) -> Result<()> {
    for key in v.as_object().context("expected feature record")?.keys() {
        ensure!(
            known.contains(&key.as_str()),
            "unsupported SolidCraft field {key}"
        );
    }
    Ok(())
}

pub(super) fn feature(f: &Feature, known: &[&str]) -> Result<()> {
    let mut allowed = vec![
        "type",
        "id",
        "name",
        "suppressed",
        "param_names",
        "kernel_piece_order",
        "least_face_piece_order",
    ];
    allowed.extend_from_slice(known);
    fields(&f.source, &allowed)?;
    ensure!(
        !f.suppressed
            && f.source["suppressed"] == false
            && f.source["id"] == f.id
            && f.source["type"] == f.kind,
        "unavailable enclosure operation"
    );
    Ok(())
}

pub(super) fn new_body(f: &Feature) -> Result<String> {
    let names = f.source["body_names"]
        .as_array()
        .context("missing stock name")?;
    ensure!(
        names.len() == 1 && f.source["operation"] == "new_body",
        "expected one new body"
    );
    Ok(names[0].as_str().context("invalid stock name")?.to_owned())
}

/// Use native face names as evidence that the selected edges really are the
/// four vertical corners of the immediately preceding feature.
pub(super) fn corners(
    design: &Design,
    op: &Feature,
    fillet: &Feature,
    body: &str,
    sides: [&str; 4],
) -> Result<D> {
    let f = &fillet.source;
    let mut fields = vec!["body", "edge_names", "edge_refs", "edges", "radius"];
    if design.format == "solidcraft/96" {
        ensure!(f["overflow"] == "roll_past", "unsupported fillet overflow");
        fields.push("overflow");
    }
    feature(fillet, &fields)?;
    ensure!(
        f.get("body").is_none_or(|s| s == body),
        "fillet on another body"
    );
    let names = f["edge_names"]
        .as_array()
        .context("unidentified fillet edges")?;
    let dirs = f["edge_refs"]
        .as_array()
        .context("missing fillet references")?;
    ensure!(
        names.len() == 4
            && dirs.len() == 4
            && f["edges"].as_array().is_some_and(|edges| edges.len() == 4),
        "expected a four-corner fillet"
    );
    for r in dirs {
        let v = r["dir"].as_array().context("missing fillet direction")?;
        ensure!(
            v.len() == 3
                && v[0].as_f64() == Some(0.)
                && v[1].as_f64() == Some(0.)
                && v[2].as_f64().is_some_and(|z| z.abs() == 1.),
            "nonvertical fillet edge"
        );
    }
    let mut expected = BTreeSet::new();
    for i in 0..4 {
        let face = |j| format!("F{}:{}", op.id, sides[j]);
        let mut pair = [face(i), face((i + 1) % 4)];
        pair.sort();
        expected.insert(pair.join("|"));
    }
    for edge in names {
        let text = edge.as_str().context("invalid edge name")?;
        ensure!(
            expected.remove(text),
            "unrecognized or duplicate corner edge {text}"
        );
    }
    let r = dim(&f["radius"], design)?;
    ensure!(r.value > 0., "nonpositive corner radius");
    Ok(r)
}

struct Prism {
    x: D,
    y: D,
    z: D,
    width: D,
    height: D,
    depth: D,
    radius: Option<D>,
}

// Extend each tool into an already empty region, so the rendered booleans
// never depend on how a target kernel handles a coplanar closing face.
const OVERRUN_MM: f64 = 0.001;

struct Checked {
    stock: Prism,
    pockets: Vec<Prism>,
    name: String,
    consumed: usize,
    volume_mm3: f64,
    bounds_mm: [[f64; 3]; 2],
}

impl Prism {
    fn r(&self) -> f64 {
        self.radius.as_ref().map_or(0., |r| r.value)
    }

    fn area(&self) -> Result<f64> {
        let r = self.r();
        let (w, h) = (self.width.value, self.height.value);
        ensure!(
            w.min(h) > 2. * r && self.depth.value > 0.,
            "degenerate enclosure section"
        );
        let a = w * h - (4. - PI) * r * r;
        ensure!(a.is_finite() && a > 0., "invalid enclosure area");
        Ok(a)
    }

    /// A rounded rectangle is an inset box plus a disk. Every corner of the
    /// inner inset must be within the difference of the two radii of the
    /// outer inset. This also covers the square second pocket.
    fn contains(&self, inner: &Self) -> bool {
        let delta = self.r() - inner.r();
        let gap = |a: f64, aw: f64, b: f64, bw: f64| (b - a).min(a + aw - b - bw);
        let x_gap = gap(
            self.x.value,
            self.width.value,
            inner.x.value,
            inner.width.value,
        );
        let y_gap = gap(
            self.y.value,
            self.height.value,
            inner.y.value,
            inner.height.value,
        );
        x_gap > 0.
            && y_gap > 0.
            && delta >= 0.
            && (delta == 0.
                || libm::hypot((delta - x_gap).max(0.), (delta - y_gap).max(0.)) < delta)
    }

    fn scad(&self, cut: bool) -> String {
        let extra = if cut {
            format!(" + {OVERRUN_MM}")
        } else {
            String::new()
        };
        let (radius, profile) = if let Some(r) = &self.radius {
            (
                r.scad.as_str(),
                "translate([pr, pr]) offset(r=pr, $fn=256) square([pw-2*pr, ph-2*pr]);",
            )
        } else {
            ("0", "square([pw, ph]);")
        };
        format!(
            concat!(
                "  let(pw=({}), ph=({}), pd=({}), pr=({}))\n",
                "    assert(pw>2*pr && ph>2*pr && pd>0 && pr>=0)\n",
                "    translate([{}, {}, {}]) linear_extrude(height=pd{}) {}\n"
            ),
            self.width.scad,
            self.height.scad,
            self.depth.scad,
            radius,
            self.x.scad,
            self.y.scad,
            self.z.scad,
            extra,
            profile
        )
    }

    // A rounded prism is the extrusion of a rectangle expanded by a disk.
    // Both box strips and the four exact cylinders reference the same original
    // dimensions. All offsets, including the pocket overrun, stay symbolic.
    fn csg(&self, cut: bool, dims: &mut Dimensions<'_>) -> Result<Node> {
        let x = dims.dimension(&self.x)?;
        let y = dims.dimension(&self.y)?;
        let z = dims.dimension(&self.z)?;
        let w = dims.dimension(&self.width)?;
        let h = dims.dimension(&self.height)?;
        let depth = if cut {
            dims.dimension(&add(
                &self.depth,
                &D {
                    value: OVERRUN_MM,
                    scad: OVERRUN_MM.to_string(),
                },
            ))?
        } else {
            dims.dimension(&self.depth)?
        };
        let at = |x: &Dim, y: &Dim, child| Node::Translate {
            offset: [x.clone(), y.clone(), z.clone()],
            child: Box::new(child),
        };
        let block = |a, b| Node::Cube {
            size: [a, b, depth.clone()],
            center: false,
        };
        let Some(r) = &self.radius else {
            return Ok(at(&x, &y, block(w, h)));
        };
        let radius = dims.dimension(r)?;
        let x1 = dims.dimension(&add(&self.x, r))?;
        let y1 = dims.dimension(&add(&self.y, r))?;
        let x2 = dims.dimension(&add(&self.x, &add(&self.width, &neg(r))))?;
        let y2 = dims.dimension(&add(&self.y, &add(&self.height, &neg(r))))?;
        let inset = neg(&add(r, r));
        let mut solids = vec![
            at(
                &x1,
                &y,
                block(dims.dimension(&add(&self.width, &inset))?, h),
            ),
            at(
                &x,
                &y1,
                block(w, dims.dimension(&add(&self.height, &inset))?),
            ),
        ];
        for x in [&x1, &x2] {
            for y in [&y1, &y2] {
                solids.push(at(
                    x,
                    y,
                    Node::AnalyticCylinder {
                        radius: radius.clone(),
                        height: depth.clone(),
                        center: false,
                    },
                ));
            }
        }
        Ok(Node::Union(solids))
    }

    fn finish(self, name: String, consumed: usize, cuts: Vec<Self>) -> Result<Checked> {
        let top = self.z.value + self.depth.value;
        let mut volume = self.area()? * self.depth.value;
        let mut ceiling = top;
        let mut outside = &self;
        for tool in &cuts {
            let area = tool.area()?;
            ensure!(
                outside.contains(tool),
                "enclosure pocket crosses an outer section"
            );
            ensure!(
                tool.z.value > self.z.value
                    && tool.z.value < ceiling
                    && tool.z.value + tool.depth.value >= ceiling - 1e-8,
                "enclosure pocket breaks through or misses its opening"
            );
            volume -= area * (ceiling - tool.z.value);
            ceiling = tool.z.value;
            outside = tool;
        }
        ensure!(volume.is_finite() && volume > 0., "invalid stock volume");
        let bounds_mm = [
            [self.x.value, self.y.value, self.z.value],
            [
                self.x.value + self.width.value,
                self.y.value + self.height.value,
                top,
            ],
        ];
        Ok(Checked {
            stock: self,
            pockets: cuts,
            consumed,
            name,
            volume_mm3: volume,
            bounds_mm,
        })
    }
}

fn box_prism(d: &Design, f: &Feature, fillet: &Feature, body: &str, cut: bool) -> Result<Prism> {
    feature(
        f,
        &[
            "corner",
            "length",
            "width",
            "height",
            "operation",
            if cut { "participants" } else { "body_names" },
        ],
    )?;
    let x = &f.source;
    if cut {
        ensure!(
            x["operation"] == "cut" && x["participants"] == json!([body]),
            "expected a single-body pocket"
        );
    }
    let xyz = x["corner"].as_array().context("expected a box corner")?;
    ensure!(xyz.len() == 3, "invalid box corner");
    Ok(Prism {
        x: dim(&xyz[0], d)?,
        y: dim(&xyz[1], d)?,
        z: dim(&xyz[2], d)?,
        width: dim(&x["length"], d)?,
        height: dim(&x["width"], d)?,
        depth: dim(&x["height"], d)?,
        radius: Some(corners(d, f, fillet, body, ["+x", "+y", "-x", "-y"])?),
    })
}

/// Validate the rectangular wire, its origin and its driving constraints.
/// The solver's cached positions determine branch signs only. Dimensions
/// come from the named rules, including after subsequent user edits.
struct Sketch<'a> {
    values: &'a [Value],
    design: &'a Design,
    curves: &'a [Value],
}

impl<'a> Sketch<'a> {
    fn read(d: &'a Design, f: &'a Feature, rounded: bool, centered: bool) -> Result<Self> {
        feature(f, &["plane", "sketch"])?;
        let s = &f.source["sketch"];
        fields(s, &["constraints", "curves", "points", "counters"])?;
        let values = s["constraints"].as_array().context("missing constraints")?;
        let points = s["points"].as_array().context("missing sketch points")?;
        let curves = s["curves"].as_array().context("missing sketch curves")?;
        let expected = if rounded {
            (20, 13, 8)
        } else if centered {
            (8, 6, 6)
        } else {
            (8, 5, 4)
        };
        ensure!(
            (values.len(), points.len(), curves.len()) == expected,
            "unsupported sketch topology"
        );
        for (i, p) in points.iter().enumerate() {
            fields(p, &["pos", "fixed", "id"])?;
            ensure!(p["fixed"] == (i == 0), "unsupported fixed sketch point");
        }
        let xy = |i: usize, j: usize| {
            points[i]["pos"][j]
                .as_f64()
                .context("invalid sketch position")
        };
        ensure!(xy(0, 0)? == 0. && xy(0, 1)? == 0., "unsupported origin");
        for (i, c) in curves.iter().enumerate() {
            fields(c, &["a", "b", "c", "id", "type", "construction"])?;
            let (a, b) = if rounded {
                [
                    (1, 4),
                    (5, 7),
                    (8, 10),
                    (11, 2),
                    (2, 1),
                    (4, 5),
                    (7, 8),
                    (10, 11),
                ][i]
            } else {
                [(1, 2), (2, 3), (3, 4), (4, 1), (1, 3), (2, 4)][i]
            };
            let arc = rounded && i >= 4;
            ensure!(
                c["construction"] == (!rounded && i >= 4)
                    && c["a"] == a
                    && c["b"] == b
                    && if arc {
                        c["type"] == "arc" && c["c"] == 3 * (i - 3)
                    } else {
                        c["type"] == "line" && c.get("c").is_none()
                    },
                "unexpected rectangle wire"
            );
            if i < 4 {
                let x = xy(a, 0)?;
                let y = xy(a, 1)?;
                ensure!(
                    match i {
                        0 => y < 0. && xy(b, 0)? > x,
                        1 => x > 0. && xy(b, 1)? > y,
                        2 => y > 0. && xy(b, 0)? < x,
                        _ => x < 0. && xy(b, 1)? < y,
                    },
                    "unsupported rectangle orientation"
                );
            }
        }
        let sketch = Self {
            values,
            design: d,
            curves,
        };
        for i in 0..4 {
            sketch.require(
                json!({"type":if i%2==0 {"horizontal"}else{"vertical"},"l":i}),
                false,
            )?;
        }
        Ok(sketch)
    }

    fn require(&self, key: Value, driven: bool) -> Result<&Value> {
        let fields = key
            .as_object()
            .context("invalid constraint specification")?;
        let record = self
            .values
            .iter()
            .find(|v| fields.iter().all(|(k, x)| v[k] == *x))
            .context("missing rectangle constraint")?;
        ensure!(
            record
                .as_object()
                .context("invalid constraint")?
                .keys()
                .all(|k| fields.contains_key(k)
                    || k == "id"
                    || driven && matches!(k.as_str(), "param" | "value")),
            "unsupported constraint modifier"
        );
        Ok(record)
    }

    fn driver(&self, key: Value) -> Result<D> {
        let c = self.require(key, true)?;
        let alias = c["param"].as_str().context("missing dimension name")?;
        ensure!(
            self.design
                .parameters
                .get(alias)
                .is_some_and(|p| p.unit == "mm"),
            "expected a length binding"
        );
        let v = dim(&c["param"], self.design)?;
        ensure!(v.value > 0., "nonpositive sketch dimension");
        Ok(v)
    }

    fn rounded(&self) -> Result<[D; 5]> {
        for i in 0..4 {
            for line in [i, (i + 3) % 4] {
                self.require(json!({"type":"tangent","a":line,"b":i+4}), false)?;
            }
            if i > 0 {
                self.require(json!({"type":"equal","a":4,"b":i+4}), false)?;
            }
        }
        let r = self.driver(json!({"type":"radius","c":4}))?;
        let distance = |l| self.driver(json!({"type":"point_line_distance","p":0,"l":l}));
        let (left, right, bot, top) = (distance(3)?, distance(1)?, distance(0)?, distance(2)?);
        Ok([
            neg(&left),
            neg(&bot),
            add(&left, &right),
            add(&bot, &top),
            r,
        ])
    }

    fn rect(&self, centered: bool) -> Result<[D; 4]> {
        let w = self.driver(json!({"type":"length","l":0}))?;
        let h = self.driver(json!({"type":"length","l":1}))?;
        let (x, y) = if centered {
            self.require(json!({"type":"midpoint","l":4,"p":5}), false)?;
            self.require(json!({"type":"coincident","p":0,"q":5}), false)?;
            (center(&w), center(&h))
        } else {
            let dist = |axis: &str| self.driver(json!({"type":axis,"p":0,"q":1}));
            (neg(&dist("distance_x")?), neg(&dist("distance_y")?))
        };
        Ok([x, y, w, h])
    }
}

fn extrusion(
    d: &Design,
    sketch: &Feature,
    op: &Feature,
    fillet: Option<&Feature>,
    body: &str,
    cut: bool,
) -> Result<Prism> {
    let rounded = !cut && fillet.is_none();
    let sk = Sketch::read(d, sketch, rounded, fillet.is_some())?;
    let plane = &sketch.source["plane"];
    fields(plane, &["base", "distance", "type"])?;
    ensure!(
        plane["type"] == "offset" && plane["base"] == json!({"name":"XY","type":"origin"}),
        "expected XY offset"
    );
    let mut z = dim(&plane["distance"], d)?;
    feature(
        op,
        if cut {
            &["extent", "operation", "profiles", "sketch"]
        } else {
            &["extent", "operation", "profiles", "sketch", "body_names"]
        },
    )?;
    let src = &op.source;
    let e = &src["extent"];
    fields(e, &["convention", "distance", "direction"])?;
    ensure!(
        src["sketch"] == sketch.id
            && src["profiles"] == json!({"type":"all"})
            && e["convention"] == "total_distance",
        "unsupported extrusion settings"
    );
    let depth = dim(&e["distance"], d)?;
    if cut {
        ensure!(
            src["operation"] == "cut" && e["direction"] == "negative",
            "expected negative cut"
        );
        z = add(&z, &neg(&depth));
    } else {
        ensure!(
            src["operation"] == "new_body" && e["direction"] == "positive",
            "expected positive stock"
        );
    }
    let (x, y, width, height, radius) = if rounded {
        let [x, y, w, h, r] = sk.rounded()?;
        (x, y, w, h, Some(r))
    } else {
        let [x, y, w, h] = sk.rect(fillet.is_some())?;
        let radius = if let Some(f) = fillet {
            let side = |i: usize| -> Result<String> {
                let id = sk.curves[i]["id"].as_str().context("missing side name")?;
                ensure!(
                    id.bytes().all(|b| b.is_ascii_alphanumeric()),
                    "invalid side name"
                );
                Ok(format!("side:{id}"))
            };
            Some(corners(
                d,
                op,
                f,
                body,
                [&side(0)?, &side(1)?, &side(2)?, &side(3)?],
            )?)
        } else {
            None
        };
        (x, y, w, h, radius)
    };
    Ok(Prism {
        x,
        y,
        z,
        width,
        height,
        depth,
        radius,
    })
}

fn checked(design: &Design) -> Result<Option<Checked>> {
    let fs = &design.features;
    let kinds: Vec<_> = fs.iter().take(8).map(|f| f.kind.as_str()).collect();
    let geometry = match kinds.as_slice() {
        ["box", "fillet", "box", "fillet", ..] => {
            let name = new_body(&fs[0])?;
            let outer = box_prism(design, &fs[0], &fs[1], &name, false)?;
            let pocket = box_prism(design, &fs[2], &fs[3], &name, true)?;
            outer.finish(name, 4, vec![pocket])?
        }
        [
            "sketch",
            "extrude",
            "fillet",
            "sketch",
            "extrude",
            "fillet",
            "sketch",
            "extrude",
        ] => {
            let name = new_body(&fs[1])?;
            let run = |i: usize, round: bool| {
                extrusion(
                    design,
                    &fs[i],
                    &fs[i + 1],
                    round.then(|| &fs[i + 2]),
                    &name,
                    i != 0,
                )
            };
            let stock = run(0, true)?;
            let pocket = run(3, true)?;
            let cavity = run(6, false)?;
            stock.finish(name, 8, vec![pocket, cavity])?
        }
        ["sketch", "extrude", ..]
            if fs[0].source["plane"]["type"] == "offset"
                && fs[0].source["sketch"]["constraints"]
                    .as_array()
                    .is_some_and(|c| c.len() == 20) =>
        {
            let name = new_body(&fs[1])?;
            extrusion(design, &fs[0], &fs[1], None, &name, false)?.finish(name, 2, vec![])?
        }
        _ => return Ok(None),
    };
    Ok(Some(geometry))
}

pub(super) fn lower(design: &Design) -> Result<Option<Geometry>> {
    Ok(checked(design)?.map(|p| {
        let mut scad = p.stock.scad(false);
        if !p.pockets.is_empty() {
            for cut in &p.pockets {
                scad.push_str(&cut.scad(true));
            }
            scad = format!("difference() {{\n{scad}}}\n");
        }
        Geometry {
            consumed: p.consumed,
            bodies: vec![Body {
                name: p.name,
                scad,
                volume_mm3: p.volume_mm3,
                bounds_mm: p.bounds_mm,
            }],
        }
    }))
}

pub(super) fn csg(design: &Design, assignments: Vec<(String, String)>) -> Result<Option<BoundCsg>> {
    let Some(p) = checked(design)? else {
        return Ok(None);
    };
    ensure!(
        p.consumed == design.projected_features
            && design.omitted_features.iter().copied().eq(design
                .features
                .iter()
                .skip(p.consumed)
                .map(|f| f.id)),
        "stale enclosure prefix coverage"
    );
    let mut dims = Dimensions::new(design, assignments);
    let stock = p.stock.csg(false, &mut dims)?;
    let root = if p.pockets.is_empty() {
        stock
    } else {
        Node::Difference {
            base: Box::new(stock),
            tools: p
                .pockets
                .iter()
                .map(|cut| cut.csg(true, &mut dims))
                .collect::<Result<_>>()?,
        }
    };
    Ok(Some(dims.finish(root)))
}
