//! Project a round boss and optional concentric bore with symmetric
//! 45° bevels. A ring of unchamfered through holes may cross both caps.
//! Evidence is checked at the sketch, at the saved pre-chamfer state, and
//! at the current body's named faces. There is no SLDPRT writer here.
#[path = "boundary.rs"]
mod boundary;
#[path = "layers.rs"]
pub(super) mod layers;
#[path = "linear.rs"]
pub(super) mod linear;
#[path = "rings.rs"]
mod rings;
#[path = "section.rs"]
mod section;

use anyhow::{Context, Result, bail, ensure};
use cadmpeg_ir::{CadIr, report::Severity, validate_neutral};
use serde::Serialize;
use serde_json::{Value, json, to_value};
use std::{
    collections::BTreeSet,
    f64::consts::{FRAC_PI_4, TAU},
};

// The free sketch radius and half the driven diameter can differ by a
// few billionths of a millimetre in a saved sketch.
const MM: f64 = 1e-8;
const ANGLE: f64 = 1e-10;

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Hole {
    /// Coordinates in the original sketch frame.
    pub center_mm: [f64; 2],
    pub diameter_mm: f64,
    pub circle: String,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Bore {
    pub diameter_mm: f64,
    pub circle: String,
    pub edges: [String; 2],
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Guide {
    pub diameter_mm: f64,
    pub diameter_id: String,
    pub circle: String,
    /// A frozen sketch integer matching the hole count. Its role in
    /// solver regeneration is unknown.
    pub count_id: String,
}

#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Profile {
    pub start_mm: [f64; 3],
    pub axis: [f64; 3],
    pub x_axis: [f64; 3],
    pub diameter_mm: f64,
    pub length_mm: f64,
    pub bevel_mm: f64,
    pub angle_rad: f64,
    pub length_id: String,
    pub bevel_id: String,
    pub angle_id: String,
    pub diameter_id: Option<String>,
    pub diameter_is_driven: bool,
    pub configuration: String,
    pub sketch: String,
    pub circle: String,
    pub extrude: String,
    pub chamfer: String,
    /// Pre-chamfer edge identities, in start/end order.
    pub edges: [String; 2],
    #[serde(skip_serializing_if = "Option::is_none")]
    pub bore: Option<Bore>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub through_holes: Vec<Hole>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub guide: Option<Guide>,
    /// Opaque, frozen relations on the retained native sketch.
    pub opaque_relations: Vec<String>,
}

impl Profile {
    fn validate(&self) -> Result<()> {
        ensure!(
            self.diameter_is_driven == self.diameter_id.is_some()
                && (self.diameter_is_driven != self.guide.is_some())
                && self.guide.is_some() != self.through_holes.is_empty()
                && (self.angle_rad - FRAC_PI_4).abs() < ANGLE,
            "expected a fixed reference diameter and 45 degree bevel"
        );
        self.check_clearance(2. * MM, 1.)
    }

    /// Check the smallest remaining end cap against each cutter's full
    /// circumradius. For exact circles the inradius ratio is one.
    pub(crate) fn check_clearance(&self, margin: f64, inradius_ratio: f64) -> Result<()> {
        let r = self.diameter_mm * 0.5;
        let b = self.bevel_mm;
        ensure!(
            self.length_mm.is_finite()
                && r.is_finite()
                && b.is_finite()
                && b > margin
                && self.length_mm - 2. * b > margin
                && self.length_mm - b < self.length_mm
                && r - b < r,
            "a chamfer consumes an end cap or the cylindrical wall"
        );
        let inner = if let Some(q) = &self.bore {
            let radius = q.diameter_mm * 0.5;
            ensure!(radius * inradius_ratio > margin, "invalid bore");
            radius + b
        } else {
            0.
        };
        let cap = (r - b) * inradius_ratio;
        ensure!(cap > inner + margin, "beveled walls overlap");
        for (i, h) in self.through_holes.iter().enumerate() {
            let [x, y] = h.center_mm;
            let d = x.hypot(y);
            let hr = h.diameter_mm * 0.5;
            ensure!(
                hr * inradius_ratio > margin && d - hr > inner + margin && d + hr < cap - margin,
                "hole interferes with bevel"
            );
            for q in &self.through_holes[..i] {
                let dx = x - q.center_mm[0];
                let dy = y - q.center_mm[1];
                ensure!(
                    dx.hypot(dy) > hr + q.diameter_mm * 0.5 + margin,
                    "intersecting holes"
                );
            }
        }
        Ok(())
    }

    fn y_axis(&self) -> [f64; 3] {
        cross(self.axis, self.x_axis)
    }

    fn center(&self, uv: [f64; 2]) -> [f64; 3] {
        let y = self.y_axis();
        std::array::from_fn(|i| self.start_mm[i] + self.x_axis[i] * uv[0] + y[i] * uv[1])
    }

    pub fn with_edits(&self, length_mm: f64, bevel_mm: f64) -> Result<Self> {
        let edited = Self {
            length_mm,
            bevel_mm,
            ..self.clone()
        };
        edited.validate()?;
        Ok(edited)
    }
}

fn text(v: &Value) -> Result<&str> {
    v.as_str()
        .filter(|s| !s.is_empty())
        .context("missing identity")
}

fn value(v: &Value) -> Result<f64> {
    v.as_f64()
        .filter(|n| n.is_finite())
        .context("missing finite scalar")
}

fn rows(a: &Value) -> Result<&[Value]> {
    a.as_array().map(Vec::as_slice).context("missing records")
}

fn one(a: &Value) -> Result<&Value> {
    let [x] = rows(a)? else {
        bail!("one record required")
    };
    Ok(x)
}

fn find<'a>(a: &'a Value, id: &str) -> Result<&'a Value> {
    let mut hits = rows(a)?.iter().filter(|v| v["id"] == id);
    let x = hits.next().with_context(|| format!("unresolved {id}"))?;
    ensure!(hits.next().is_none(), "ambiguous {id}");
    Ok(x)
}

fn xyz(v: &Value) -> Result<[f64; 3]> {
    Ok([value(&v["x"])?, value(&v["y"])?, value(&v["z"])?])
}

fn close(x: [f64; 3], y: [f64; 3], eps: f64) -> bool {
    x.into_iter().zip(y).all(|(a, b)| (a - b).abs() <= eps)
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

enum History {
    Prism,
    Chamfered,
    Opposed,
}

/// Require an ordinary unconfigured part and a complete linear timeline.
fn timeline<'a>(
    d: &'a Value,
    product: &Value,
    body: &Value,
    sequence: History,
) -> Result<Vec<&'a Value>> {
    let count = match sequence {
        History::Prism => 6,
        History::Chamfered => 7,
        History::Opposed => 8,
    };
    let c = one(&d["configurations"])?;
    let s = one(&d["scopes"])?;
    let o = one(&d["containers"])?;
    let state = one(&s["current"])?;
    let order = &o["value"];
    ensure!(
        product["kind"] == "part"
            && product["units"]["length"] == "mm"
            && product["storage"]["kind"] == "file"
            && one(&product["bodies"])? == body
            && product["occurrences"] == json!([])
            && product["instance_bodies"] == json!([]),
        "expected a millimetre single-body part"
    );
    ensure!(
        c["scope"] == product["id"]
            && c["position"] == 0
            && text(&c["native_ref"])?
                == text(&c["id"])?.replacen("sldprt:model:", "sldprt:history:", 1)
            && c["overrides"]
                == json!({"definitions":{},"parameters":{},"features":{},"occurrences":{}})
            && c["active_arrangements"] == json!([])
            && s["active_configuration"] == c["id"]
            && s["definition"] == c["scope"]
            && s["active_arrangements"] == json!([])
            && one(&s["roots"])? == &order["id"]
            && s["unproduced"] == json!([])
            && s["occurrences"] == json!({})
            && state["status"] == "current"
            && one(&state["bodies"])? == body
            && state["poses"] == json!([]),
        "inactive or overridden configuration"
    );
    let terminal = order["rollback"] == json!({"kind":"end"})
        && state["at"] == json!({"kind":"after","value":order["members"][count-1]});
    // Also accept a witnessed final-container evaluation for extrusion
    // families whose decoder has no individual rollback marker.
    let whole = !matches!(sequence, History::Chamfered)
        && order.get("rollback").is_none()
        && state["at"] == json!({"kind":"after","value":{"kind":"container","value":order["id"]}});
    ensure!(
        o["kind"] == "ordered"
            && order["kind"] == "timeline"
            && (terminal || whole)
            && order["folders"] == json!([]),
        "expected an ordered active history"
    );
    let mut ids = BTreeSet::new();
    let mut history = Vec::new();
    for m in rows(&order["members"])? {
        let id = text(&m["value"])?;
        let f = find(&d["features"], id)?;
        ensure!(
            m["kind"] == "feature"
                && ids.insert(id)
                && f["suppressed"] == json!({"kind":"literal","value":false})
                && ["component", "placement", "driven_by"]
                    .iter()
                    .all(|&k| f.get(k).is_none())
                && f["definition"] == json!({"operation": f["definition"]["operation"]})
                && id.starts_with("sldprt:model:feature#")
                && text(&f["native_ref"])? == id.replacen("sldprt:model:", "sldprt:history:", 1),
            "unsupported feature at {id}"
        );
        let kind = &f["definition"]["operation"]["kind"];
        ensure!(
            f.get("unstated").is_none() || (kind == "chamfer" && f["unstated"] == "members"),
            "unknown feature operands"
        );
        history.push(f);
    }
    ensure!(
        ids.len() == rows(&d["features"])?.len() && history.len() == count,
        "incomplete or stale history"
    );
    Ok(history)
}

fn support(target: Value) -> Value {
    json!({"reference":{"kind":"picks","value":{"at":{"kind":"input"},
        "picks":{"kind":"named","value":[{"target":target}]}}},
        "role":{"relation":{"kind":"coincident"},"subject":"whole"}})
}

/// Bind the sketch to one of the declared principal planes. Resolve the
/// normal from the saved placement, never from an English feature label.
fn check_frame(datums: &[&Value], sketch: &Value) -> Result<([f64; 3], [f64; 3])> {
    let plane = &sketch["plane"];
    let support_row = one(&plane["inputs"])?;
    let base = text(
        &support_row["reference"]["value"]["picks"]["value"][0]["target"]["value"]["feature"],
    )?;
    ensure!(
        plane["kind"] == "placed"
            && plane["resolved_in"] == json!({})
            && plane["after"] == json!([])
            && support_row == &support(json!({"kind":"datum","value":{"feature":base}})),
        "unsupported sketch support"
    );
    let mut axes = BTreeSet::new();
    let mut normal = None;
    for datum in datums {
        let op = &datum["definition"]["operation"];
        let element = &op["value"]["element"];
        let datum_value = if element["kind"] == "points" {
            one(&element["value"])?
        } else {
            &element["value"]
        };
        let i = one(&datum_value["inputs"])?;
        let tag = text(&i["reference"]["value"]["picks"]["value"][0]["target"]["value"]["entity"])?;
        let index = match tag {
            "xy_plane" => 2,
            "yz_plane" => 0,
            "xz_plane" => 1,
            "origin" => 3,
            _ => bail!("unsupported datum"),
        };
        ensure!(
            axes.insert(index)
                && op["kind"] == "datum"
                && element["kind"] == if index == 3 { "points" } else { "plane" }
                && datum_value
                    == &json!({"after":[],"resolved_in":{},"inputs":[support(json!({"kind":"principal","value":{"entity":tag}}))]})
                && op["value"]["native_options"] == json!({})
                && op["value"]["source_settings"] == json!({}),
            "invalid or repeated datum"
        );
        if datum["id"] == base {
            normal = Some(index);
        }
    }
    let frame = &plane["resolved"];
    let x = xyz(&frame["x_axis"])?;
    let y = xyz(&frame["y_axis"])?;
    let z = xyz(&frame["z_axis"])?;
    let cartesian = |u: [f64; 3]| {
        u.iter().filter(|t| t.abs() == 1.).count() == 1
            && u.iter().filter(|&&t| t == 0.).count() == 2
    };
    let cross = [
        x[1] * y[2] - x[2] * y[1],
        x[2] * y[0] - x[0] * y[2],
        x[0] * y[1] - x[1] * y[0],
    ];
    ensure!(
        xyz(&frame["origin"])? == [0.; 3]
            && cartesian(x)
            && cartesian(y)
            && cartesian(z)
            && cross == z
            && normal.is_some_and(|n| n < 3 && z[n].abs() == 1.),
        "unsupported sketch frame"
    );
    Ok((x, z))
}

/// Only literal feature-owned distances can move. In particular a typed
/// diameter relation can be a measurement, even if it has a native D1 name.
fn dimension(
    d: &Value,
    id: &str,
    owner: &str,
    position: u64,
    driven: bool,
    angle: bool,
) -> Result<f64> {
    literal_dimension(d, id, owner, position, driven, angle, true)
}

fn literal_dimension(
    d: &Value,
    id: &str,
    owner: &str,
    position: u64,
    driven: bool,
    angle: bool,
    require_scalar: bool,
) -> Result<f64> {
    let q = find(&d["parameters"], id)?;
    let unit = if angle { "[deg]" } else { "[mm]" };
    let n = value(&q["value"]["value"])?;
    let owner_key = owner
        .strip_prefix("sldprt:model:feature#")
        .context("missing feature id")?;
    ensure!(
        id == format!("sldprt:model:parameter#{owner_key}:{position}")
            && q["scope"] == d["scopes"][0]["definition"]
            && q["owner"] == json!({"kind":"feature","value":owner})
            && q["kind"]
                == json!({"kind":"quantity","value":{"length":u8::from(!angle),
            "angle":u8::from(angle),"mass":0,"time":0}})
            && q["value"]["kind"] == "number"
            && q["position"] == position
            && !text(&q["name"])?.contains('@')
            && ((!require_scalar && q.get("native_ref").is_none())
                || text(&q["native_ref"])?.starts_with("sldprt:feature-input:scalar#"))
            && q["native_options"] == json!({})
            && q["source_settings"] == json!({}),
        "wrong dimensional owner, unit or native binding at {id}"
    );
    let def = &q["definition"];
    if driven {
        ensure!(
            *def == json!({"kind":"driven"}),
            "expected a frozen driven diameter"
        );
    } else {
        let expr = &def["value"]["value"];
        let raw = text(&expr["text"])?
            .strip_suffix(unit)
            .context("unexpected literal unit")?;
        let stored = raw.parse::<f64>()?;
        let expected = if angle { stored.to_radians() } else { stored };
        ensure!(
            def["kind"] == "expression"
                && def["value"]["kind"] == "neutral"
                && expr["refs"] == json!([])
                && expr["measures"] == json!([])
                && (n - expected).abs() <= 1e-12,
            "unresolved or stale dimension at {id}"
        );
    }
    Ok(n)
}

fn seed(d: &Value, g: &Value, history: &[&Value]) -> Result<Profile> {
    let sketch = one(&d["sketches"])?;
    let key = text(&sketch["id"])?;
    let owner = text(&sketch["owner"])?;
    ensure!(
        history[4]["id"] == owner
            && history[4]["definition"]["operation"] == json!({"kind":"sketch","value":key})
            && sketch["solve"] == json!({"status":"current"})
            && sketch["loops"] == json!([])
            && sketch["native_options"] == json!({})
            && sketch["source_settings"] == json!({}),
        "stale sketch"
    );
    let (x_axis, axis) = check_frame(&history[..4], sketch)?;
    let section = section::recover(d, g, sketch, x_axis, axis)?;
    let extrude = text(&history[5]["id"])?;
    let chamfer = text(&history[6]["id"])?;
    let pad = &history[5]["definition"]["operation"];
    let length_id = text(&pad["value"]["span"]["end"]["value"]["value"])?;
    ensure!(
        *pad == json!({"kind":"extrude","value":{
            "direction":{"kind":"profile_normal"},"origin":{"kind":"profile_plane"},
            "output":{"body":{"kind":"solid"},"boolean":{"kind":"new_body"}},
            "profile":{"at":{"kind":"input"},"picks":{"kind":"named","value":[{"target":{"kind":"sketch","value":key}}]}},
            "span":{"kind":"between","start":{"kind":"at_origin"},"end":{"kind":"amount","value":{"kind":"parameter","value":length_id}}},
            "native_options":{},"source_settings":{}
        }}),
        "only a blind, normal, full-sketch extrusion is supported"
    );
    let cut = &history[6]["definition"]["operation"];
    let val = &cut["value"];
    let size = &one(&val["sets"])?["size"];
    let bevel_id = text(&size["value"]["distance"]["value"])?;
    let angle_id = text(&size["value"]["angle"]["value"])?;
    ensure!(
        cut["kind"] == "chamfer"
            && val["controls"] == json!({"corners":[],"limits":[],"transitions":[]})
            && val["native_options"] == json!({})
            && val["source_settings"] == json!({})
            && *size
                == json!({"kind":"distance_angle","value":{"angle":{"kind":"parameter","value":angle_id},
            "distance":{"kind":"parameter","value":bevel_id}}}),
        "unsupported chamfer dimensions"
    );
    let params = rows(&d["parameters"])?;
    ensure!(
        params.len() == 4 + usize::from(section.guide.is_some())
            && params
                .iter()
                .map(|a| a["native_ref"].as_str())
                .collect::<BTreeSet<_>>()
                .len()
                == params.len()
            && params
                .iter()
                .map(|a| (a["owner"]["value"].as_str(), a["name"].as_str()))
                .collect::<BTreeSet<_>>()
                .len()
                == params.len(),
        "ambiguous native dimension identities"
    );
    let p = Profile {
        start_mm: [0.; 3],
        axis,
        x_axis,
        diameter_mm: section.outer.diameter_mm,
        length_mm: dimension(d, length_id, extrude, 0, false, false)?,
        bevel_mm: dimension(d, bevel_id, chamfer, 0, false, false)?,
        angle_rad: dimension(d, angle_id, chamfer, 1, false, true)?,
        diameter_is_driven: section.diameter_id.is_some(),
        diameter_id: section.diameter_id,
        length_id: length_id.into(),
        bevel_id: bevel_id.into(),
        angle_id: angle_id.into(),
        configuration: text(&d["configurations"][0]["name"])?.into(),
        sketch: key.into(),
        circle: section.outer.circle,
        extrude: extrude.into(),
        chamfer: chamfer.into(),
        edges: Default::default(),
        opaque_relations: section.opaque,
        through_holes: section.holes,
        guide: section.guide,
        bore: section.bore,
    };
    p.validate()?;
    Ok(p)
}

fn minus(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// A named pick alone can outlive the edge that it used to identify.
/// Compare both the generator and the saved curve in the extrusion state.
fn checked_pick(d: &Value, p: &Profile, g: &Value, pick: &Value) -> Result<(usize, bool, String)> {
    let target = &pick["target"];
    let bounded = &target["value"]["value"];
    let faces = rows(&bounded["faces"])?;
    ensure!(
        target["kind"] == "entity"
            && target["value"]["kind"] == "bounded"
            && faces.len() == 2
            && faces.contains(one(&bounded["ends"])?),
        "invalid bounded edge"
    );
    let mut tags = Vec::new();
    let mut owning_faces = BTreeSet::new();
    let mut index = None;
    let mut side = None;
    for face in faces {
        let info = &face["value"];
        ensure!(
            face["kind"] == "generated" && info["feature"] == p.extrude && info["kind"] == "face",
            "edge lacks a generated extrusion face"
        );
        match text(&info["role"]["kind"])? {
            "side" => {
                ensure!(
                    side.is_none() && info["generator"]["kind"] == "sketch_entity",
                    "duplicate generating circle"
                );
                side = Some(text(&info["generator"]["value"])?);
            }
            role @ ("start" | "end") => {
                ensure!(
                    info["index"].is_u64() && info.get("generator").is_none(),
                    "unsupported cap"
                );
                index = Some(usize::from(role == "end"));
            }
            _ => bail!("unknown edge role"),
        }
        let entry = rows(&d["names"])?
            .iter()
            .find(|e| {
                let name = &e[1]["name"];
                *name == *face
                    || (name["kind"] == "merged"
                        && name["value"]["from"]
                            .as_array()
                            .is_some_and(|m| m.contains(face)))
            })
            .context("missing generator")?;
        ensure!(
            entry[0]["kind"] == "face" && owning_faces.insert(text(&entry[0]["value"])?),
            "ambiguous face identity"
        );
        let native = &entry[1]["native"];
        ensure!(
            native["codec"] == "sldprt" && native["value"]["kind"] == "integers",
            "unnamed edge generator"
        );
        let token = rows(&native["value"]["value"])?;
        ensure!(!token.is_empty(), "missing edge generator id");
        tags.push(if entry[1]["name"]["kind"] == "merged" {
            token
                .chunks_exact(6)
                .find(|h| h[5] == info["index"])
                .context("missing native cap region")?
        } else {
            token
        });
    }
    let i = index.context("missing end selector")?;
    ensure!(
        pick["native"]["codec"] == "sldprt" && pick["native"]["value"]["kind"] == "integers",
        "missing native edge tags"
    );
    // The record gives a first face and three copies of the companion.
    let tag = rows(&pick["native"]["value"]["value"])?;
    ensure!(
        [(0, 1), (1, 0)].iter().any(|&(a, b)| tag.iter().eq(tags[a]
            .iter()
            .chain(tags[b].iter().cycle().take(3 * tags[b].len())))),
        "native edge tags differ from generated faces"
    );
    let side = side.context("missing side face")?;
    let r = if side == p.circle {
        p.diameter_mm * 0.5
    } else {
        p.bore
            .as_ref()
            .filter(|b| b.circle == side)
            .context("chamfer targets unsupported hole")?
            .diameter_mm
            * 0.5
    };
    let reference = one(&pick["resolved"])?;
    let id = text(&reference["value"])?;
    let edge = find(&g["edges"], id)?;
    let curve = find(&g["curves"], text(&edge["carrier"]["curve"])?)?;
    let circle = &curve["geometry"]["value"];
    let witness = &pick["witness"];
    let length = if i == 1 { p.length_mm } else { 0. };
    let center = std::array::from_fn(|k| p.start_mm[k] + p.axis[k] * length);
    let range = rows(&edge["carrier"]["param_range"])?;
    ensure!(
        reference["kind"] == "edge"
            && edge["ends"]["start"] == edge["ends"]["end"]
            && range.len() == 2
            && value(&range[0])?.abs() < ANGLE
            && (value(&range[1])? - TAU).abs() < ANGLE
            && curve["geometry"]["kind"] == "solved"
            && circle["kind"] == "circle"
            && circle == one(&witness["curves"])?
            && close(xyz(&circle["center"])?, center, MM)
            && close(xyz(&circle["axis"])?, p.axis, ANGLE)
            && (value(&circle["radius"])? - r).abs() < MM,
        "pre-bevel circle differs from the selected edge"
    );
    let vertex = find(&g["vertices"], text(&edge["ends"]["start"])?)?;
    let endpoint = xyz(&find(&g["points"], text(&vertex["point"])?)?["position"])?;
    let reference = xyz(&circle["ref_direction"])?;
    let expected = std::array::from_fn(|k| center[k] + reference[k] * r);
    let endpoints = rows(&witness["endpoints"])?;
    let radius = minus(xyz(&witness["point"])?, center);
    let tangent = xyz(&witness["direction"])?;
    ensure!(
        close(endpoint, expected, MM)
            && endpoints.len() == 2
            && close(xyz(&endpoints[0])?, endpoint, MM)
            && close(xyz(&endpoints[1])?, endpoint, MM)
            && (dot(radius, radius).sqrt() - r).abs() < MM
            && dot(radius, p.axis).abs() < MM
            && (dot(tangent, tangent) - 1.).abs() < ANGLE
            && dot(tangent, p.axis).abs() < ANGLE
            && dot(tangent, radius).abs() < MM,
        "inconsistent edge witness"
    );
    for coedge in rows(&g["coedges"])?.iter().filter(|ce| ce["edge"] == id) {
        let face = &find(&g["loops"], text(&coedge["owner_loop"])?)?["face"];
        ensure!(
            owning_faces.remove(text(face)?),
            "edge references unrelated face"
        );
    }
    ensure!(owning_faces.is_empty(), "unresolved chamfer adjacency");
    Ok((i, side != p.circle, id.into()))
}

fn bind_edges(d: &Value, p: &mut Profile, selection: &Value) -> Result<()> {
    let ev = one(&d["evaluations"])?;
    let delta = &ev["content"]["delta"];
    let records = &delta["records"];
    let after = |id: &str| json!({"kind":"after","value":{"kind":"feature","value":id}});
    let scope = one(&d["scopes"])?;
    ensure!(
        ev["of"] == json!({"kind":"state","value":after(&p.extrude)})
            && text(&ev["id"])?.starts_with("sldprt:model:evaluation#")
            && ev["scope"] == scope["definition"]
            && ev["configuration"] == scope["active_configuration"]
            && ev["status"] == "current"
            && ev["content"]["base"] == json!({"kind":"current","value":after(&p.chamfer)})
            && delta["poses"] == json!([])
            && rows(&records["faces"])?.len()
                == 3 + usize::from(p.bore.is_some()) + p.through_holes.len(),
        "no matching, current pre-chamfer state"
    );
    let picks = rows(&selection["picks"]["value"])?;
    ensure!(
        selection["at"] == json!({"kind":"input"})
            && selection["picks"]["kind"] == "named"
            && picks.len() == if p.bore.is_some() { 4 } else { 2 }
            && selection.as_object().is_some_and(|x| x.len() == 3)
            && text(one(&selection["native"])?)?
                .starts_with("sldprt:feature-input:edge-selection-vectors:"),
        "expected a pair of named edges on each central wall"
    );
    for pick in picks {
        let (i, inner, id) = checked_pick(d, p, records, pick)?;
        let edges = if inner {
            &mut p.bore.as_mut().context("missing bore")?.edges
        } else {
            &mut p.edges
        };
        ensure!(edges[i].is_empty(), "duplicate chamfer cap");
        edges[i] = id;
    }
    ensure!(p.edges[0] != p.edges[1], "duplicate chamfer edge");
    Ok(())
}

fn decode(d: &Value, g: &Value, product: &Value) -> Result<Profile> {
    let history = timeline(d, product, &one(&g["bodies"])?["id"], History::Chamfered)?;
    let mut p = seed(d, g, &history)?;
    let set = one(&history[6]["definition"]["operation"]["value"]["sets"])?;
    ensure!(
        set.as_object().is_some_and(|x| x.len() == 2),
        "unsupported chamfer controls"
    );
    bind_edges(d, &mut p, &set["edges"])?;
    boundary::check(g, &d["names"], &p, false)?;
    boundary::check_stock(g, &d["names"], &d["evaluations"][0]["content"]["delta"], &p)?;
    Ok(p)
}

/// Recover just the two independent length operands. The sketch is frozen.
/// The saved chamfer's reference face and flip can be unread. At 45° each
/// setback is identical, which both independent end cones must confirm.
pub fn lift(ir: &CadIr) -> Result<Profile> {
    let d = &ir.design;
    ensure!(
        !ir.fragment
            && ir.model.product_definitions.len() == 1
            && ir.model.occurrences.is_empty()
            && ir.geometry.bodies.len() == 1
            && (5..=72).contains(&ir.geometry.faces.len())
            && d.features.len() == 7
            && (4..=5).contains(&d.parameters.len())
            && d.sketches.len() == 1
            && (2..=140).contains(&d.sketch_entities.len())
            && d.sketch_constraints.len() <= 4096
            && d.configurations.len() == 1
            && d.evaluations.len() == 1
            && d.arrangements.is_empty()
            && d.programs.is_empty()
            && d.publications.is_empty()
            && d.spreadsheets.is_empty()
            && d.sheet_metal_rules.is_empty()
            && d.spatial_sketches.is_empty()
            && d.spatial_sketch_constraints.is_empty()
            && d.spatial_sketch_entities.is_empty(),
        "expected a round boss with paired end bevels"
    );
    let source = to_value(&ir.source)?;
    let primary = &source["identity"]["dialects"]["primary"];
    ensure!(
        text(&primary["dialect"])?.starts_with("sldprt:")
            && primary["admission"]["kind"] == "admitted",
        "expected a supported SOLIDWORKS part"
    );
    for f in validate_neutral(ir)?.findings {
        ensure!(
            f.severity < Severity::Error,
            "invalid saved shape: {}",
            f.message
        );
    }
    decode(
        &to_value(d)?,
        &to_value(&ir.geometry)?,
        &to_value(&ir.model.product_definitions[0])?,
    )
}

#[cfg(test)]
fn released_part(name: &str) -> Result<CadIr> {
    use cadmpeg_codec_sldprt::SldprtCodec;
    use cadmpeg_core::decode::DecodePolicy;
    use cadmpeg_ir::{Codec, DecodeOptions};
    use std::{env, fs, io::Cursor, path::PathBuf};

    let root = PathBuf::from(env::var_os("MCAD_EVIDENCE").context("set MCAD_EVIDENCE")?);
    let bytes = fs::read(
        root.join("blind/sources/wheel-ead42a3/cad/Parts")
            .join(name),
    )?;
    let file = SldprtCodec
        .decode(
            &mut Cursor::new(bytes),
            &DecodeOptions {
                policy: DecodePolicy::service(),
                ..Default::default()
            },
        )
        .map_err(|e| anyhow::anyhow!("{e}"))?;
    Ok(file.into_parts().0)
}

#[test]
#[ignore = "requires MCAD_EVIDENCE with the published omni wheel"]
fn verify_projected_lengths_and_edge_ownership() -> Result<()> {
    let ir = released_part("Roller_Sleeve.SLDPRT")?;
    let p = lift(&ir)?;
    assert_eq!((p.length_mm, p.bevel_mm), (39.6, 0.2));
    assert!(p.diameter_is_driven && (p.diameter_mm - 3.).abs() < MM);
    assert_ne!(p.edges[0], p.edges[1]);
    let updated = p.with_edits(40., 0.3)?;
    assert_eq!(p, updated.with_edits(39.6, 0.2)?);
    assert!(p.with_edits(0.6, 0.3).is_err());
    assert!(p.with_edits(40., 1.5).is_err());
    reject_changes(
        &ir,
        &p,
        [
            ("/d/parameters/0/owner/value", json!(p.chamfer)),
            ("/d/parameters/0/value/value", json!(40.)),
            ("/d/parameters/3/definition", json!({"kind":"expression"})),
            (
                "/d/features/3/definition/operation/value/sets/0/edges/picks/value/0/resolved/0/value",
                json!(p.edges[1]),
            ),
            ("/d/evaluations/0/status", json!("stale")),
            (
                "/d/evaluations/0/content/delta/records/surfaces/1/geometry/value/radius",
                json!(1.4),
            ),
            ("/g/surfaces/0/geometry/value/half_angle", json!(0.7)),
        ],
    )
}

#[test]
#[ignore = "requires MCAD_EVIDENCE with the published omni wheel"]
fn verify_bore_hole_generators_and_frozen_pitch() -> Result<()> {
    let ir = released_part("Mounting_Flange.SLDPRT")?;
    let p = lift(&ir)?;
    let bore = p.bore.as_ref().context("missing bore")?;
    let guide = p.guide.as_ref().context("missing pitch")?;
    assert!(!p.diameter_is_driven && p.diameter_id.is_none());
    assert_eq!(
        (p.diameter_mm, bore.diameter_mm, guide.diameter_mm),
        (46., 21.6, 36.)
    );
    assert_eq!(p.through_holes.len(), 3);
    assert_eq!(
        p.edges
            .iter()
            .chain(&bore.edges)
            .collect::<BTreeSet<_>>()
            .len(),
        4
    );
    let edited = p.with_edits(19., 0.55)?;
    assert_eq!(edited.with_edits(18., 0.45)?, p);
    assert!(p.with_edits(18., 2.3).is_err());
    reject_changes(
        &ir,
        &p,
        [
            ("/d/parameters/3/value/value", json!(4)),
            ("/d/parameters/4/value/value", json!(35.)),
            (
                "/d/sketch_constraints/3/native_options/sldprt:operand.0.index/value/value",
                json!(5),
            ),
            (
                "/d/features/4/definition/operation/value/sets/0/edges/picks/value/0/resolved/0/value",
                json!(p.edges[1]),
            ),
            ("/g/surfaces/5/geometry/value/origin/x", json!(15.)),
            (
                "/d/evaluations/0/content/delta/records/surfaces/3/geometry/value/radius",
                json!(10.),
            ),
        ],
    )
}

#[cfg(test)]
fn reject_changes<const N: usize>(
    ir: &CadIr,
    p: &Profile,
    cases: [(&str, Value); N],
) -> Result<()> {
    let mut candidate = json!({"d":ir.design,"g":ir.geometry});
    let product = to_value(&ir.model.product_definitions[0])?;
    let check = |c: &Value| decode(&c["d"], &c["g"], &product);
    assert_eq!(&check(&candidate)?, p);
    for (path, replacement) in cases {
        let original = std::mem::replace(
            candidate.pointer_mut(path).context("missing witness")?,
            replacement,
        );
        assert!(check(&candidate).is_err(), "accepted {path}");
        *candidate.pointer_mut(path).unwrap() = original;
    }
    Ok(())
}
