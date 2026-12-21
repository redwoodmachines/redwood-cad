//! Type-check single-body primitive histories. The sequence is the native
//! feature array, never the numerical order of feature IDs. A named edge
//! records the provenance of its supporting faces. Resolving the actual
//! edge after a change and proving the Boolean results require a kernel.
use super::{
    Design, Feature, dim,
    enclosures::{feature, new_body},
    expr::{feature_scalar, identifier, valid_value},
};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

/// Reject unrecognized authoring controls in this profile. A timeline
/// rollback, a locked parameter, or alternate body selection would invalidate
/// the inferred links. External archive members stay with the native source.
pub(super) fn check_document(bytes: &[u8]) -> Result<()> {
    let doc: Value = serde_json::from_slice(bytes)?;
    let allowed = [
        "format",
        "name",
        "units",
        "params",
        "features",
        "next_id",
        "next_component_color_index",
        "first_box_picks",
    ];
    for key in doc.as_object().context("expected design object")?.keys() {
        ensure!(
            allowed.contains(&key.as_str()),
            "unsupported primitive history field {key}"
        );
    }
    ensure!(
        doc["format"] == "solidcraft/96" || doc.get("first_box_picks").is_none(),
        "unexpected native picks"
    );
    let next = doc["next_id"].as_u64().context("missing next feature ID")?;
    ensure!(
        doc["next_component_color_index"].is_u64()
            && doc["features"]
                .as_array()
                .context("missing timeline")?
                .iter()
                .all(|f| f["id"].as_u64().is_some_and(|id| id < next)),
        "invalid primitive history counter"
    );
    for p in doc["params"].as_array().context("missing parameters")? {
        for key in p.as_object().context("expected parameter record")?.keys() {
            ensure!(
                matches!(key.as_str(), "name" | "unit" | "expr" | "model" | "comment"),
                "unsupported primitive parameter property {key}"
            );
        }
    }
    Ok(())
}

pub(super) fn eligible(design: &Design) -> bool {
    let ops = &design.features;
    matches!(design.format.as_str(), "solidcraft/66" | "solidcraft/96")
        && ops.first().is_some_and(|f| {
            matches!(f.kind.as_str(), "box" | "cylinder") && f.source["operation"] == "new_body"
        })
        && ops
            .iter()
            .all(|f| matches!(f.kind.as_str(), "box" | "cylinder" | "fillet"))
        && ops.iter().any(|f| match f.kind.as_str() {
            "cylinder" => f.source.get("axis").is_some(),
            "fillet" => f.source.get("edge_names").is_some(),
            _ => false,
        })
}

// Dimensions, directions and cached point picks occupy different domains.
// In particular, a column of three lengths cannot serve as a unit axis.
fn vector(v: &Value, mut read: impl FnMut(&Value) -> Result<f64>) -> Result<[f64; 3]> {
    let [x, y, z] = v.as_array().context("expected a vector")?.as_slice() else {
        bail!("expected three components")
    };
    Ok([read(x)?, read(y)?, read(z)?])
}

fn unit(v: [f64; 3]) -> bool {
    (v.iter().map(|x| x * x).sum::<f64>() - 1.).abs() <= 1e-9
}

fn positive(v: &Value, design: &Design) -> Result<()> {
    ensure!(
        dim(v, design)?.value > 0.,
        "expected a positive feature length"
    );
    Ok(())
}

fn primitive(design: &Design, f: &Feature, body: &str, first: bool) -> Result<()> {
    let s = &f.source;
    let mut fields = vec!["operation", "height"];
    if first {
        fields.push("body_names");
    } else {
        fields.push("participants");
        ensure!(
            matches!(s["operation"].as_str(), Some("join" | "cut"))
                && s.get("participants")
                    .is_none_or(|v| v.as_array().is_some_and(|a| a.len() == 1 && a[0] == body)),
            "expected a join or cut on the active body"
        );
    }
    positive(&s["height"], design)?;
    let position = match f.kind.as_str() {
        "box" => {
            fields.extend(["corner", "length", "width", "centred"]);
            ensure!(
                s.get("centred").is_none_or(Value::is_boolean),
                "invalid box centering"
            );
            positive(&s["length"], design)?;
            positive(&s["width"], design)?;
            &s["corner"]
        }
        "cylinder" => {
            fields.extend(["base", "radius", "axis"]);
            positive(&s["radius"], design)?;
            let axis = vector(&s["axis"], |v| Ok(feature_scalar(v, design)?.value))?;
            ensure!(unit(axis), "cylinder axis must be a unit vector");
            &s["base"]
        }
        _ => bail!("unsupported primitive"),
    };
    feature(f, &fields)?;
    vector(position, |v| Ok(dim(v, design)?.value))?;
    Ok(())
}

// Fragment suffixes distinguish separate pieces of a face after a cut.
// Their existence is a kernel question, but their producer and face type
// can be checked here, independently of any cached edge coordinates.
#[derive(Clone, Copy, PartialEq)]
enum Face {
    Plane(usize),
    Cap,
    Side,
}

fn index(text: &str) -> Result<u64> {
    let id = text.parse::<u64>()?;
    ensure!(
        id > 0 && text == id.to_string(),
        "noncanonical topology index"
    );
    Ok(id)
}

fn face(text: &str, earlier: &BTreeMap<u64, &str>) -> Result<(u64, Face)> {
    let (id, name) = text
        .strip_prefix('F')
        .and_then(|s| s.split_once(':'))
        .context("expected a named face")?;
    let id = index(id)?;
    let kind = *earlier
        .get(&id)
        .context("missing or forward face producer")?;
    let face = if let Some((name, piece)) = name.split_once('~') {
        index(piece)?;
        name
    } else {
        name
    };
    let surface = match (kind, face) {
        ("box", "+x" | "-x") => Face::Plane(0),
        ("box", "+y" | "-y") => Face::Plane(1),
        ("box", "+z" | "-z") => Face::Plane(2),
        ("cylinder", "top" | "bottom") => Face::Cap,
        ("cylinder", "side") => Face::Side,
        _ => bail!("face not supported by its producer"),
    };
    Ok((id, surface))
}

fn pick(v: &Value) -> Result<[f64; 3]> {
    vector(v, |x| {
        x.as_f64()
            .filter(|v| valid_value(*v))
            .context("invalid pick coordinate")
    })
}

fn fillet(
    design: &Design,
    f: &Feature,
    body: &str,
    earlier: &BTreeMap<u64, &str>,
    links: &mut BTreeSet<u64>,
) -> Result<()> {
    let s = &f.source;
    let mut fields = vec!["body", "radius", "edges", "edge_names", "edge_refs"];
    if design.format == "solidcraft/96" {
        fields.push("overflow");
        ensure!(s["overflow"] == "roll_past", "unsupported fillet overflow");
    }
    feature(f, &fields)?;
    ensure!(
        s.get("body").is_none_or(|b| b == body),
        "unknown fillet target"
    );
    positive(&s["radius"], design)?;

    let names = s["edge_names"].as_array().context("missing edge names")?;
    let refs = s["edge_refs"]
        .as_array()
        .context("missing edge references")?;
    let picks = s["edges"].as_array().context("missing edge picks")?;
    ensure!(
        !names.is_empty() && names.len() == refs.len() && refs.len() == picks.len(),
        "fillet selection count mismatch"
    );
    let mut edges = BTreeSet::new();
    for ((name, reference), point) in names.iter().zip(refs).zip(picks) {
        let (a, b) = name
            .as_str()
            .and_then(|s| s.split_once('|'))
            .context("expected a two-face edge")?;
        let left = face(a, earlier)?;
        let right = face(b, earlier)?;
        ensure!(
            left != right && edges.insert((a.min(b), a.max(b))),
            "invalid or repeated edge"
        );
        links.extend([left.0, right.0]);

        // These are authoring-time fallbacks, not a recomputed shape. A
        // circular/curved intersection can have a zero direction sentinel.
        ensure!(
            reference.as_object().is_some_and(|m| m.len() == 3),
            "invalid edge reference"
        );
        let lo = pick(&reference["min"])?;
        let hi = pick(&reference["max"])?;
        let dir = pick(&reference["dir"])?;
        pick(point)?;
        ensure!((0..3).all(|i| lo[i] <= hi[i]), "inverted pick bounds");
        let faces = [left.1, right.1];
        ensure!(
            unit(dir) || dir == [0.; 3] && faces.contains(&Face::Side),
            "invalid edge direction"
        );
        for side in faces {
            if let Face::Plane(axis) = side {
                ensure!(dir[axis].abs() <= 1e-9, "edge leaves its box face");
            }
        }
    }
    Ok(())
}

/// Validate the whole program before attaching any history links. A join
/// may create disconnected pieces which are connected by a later bridge.
pub(super) fn check(design: &mut Design) -> Result<()> {
    ensure!(
        eligible(design) && design.hidden_bodies.is_empty(),
        "unsupported primitive history"
    );
    let body = new_body(&design.features[0])?;
    ensure!(
        !body.trim().is_empty() && body.len() <= 512,
        "invalid stock body name"
    );
    let mut earlier = BTreeMap::new();
    let mut declarations = BTreeSet::new();
    let mut previous = None;
    let mut history = Vec::with_capacity(design.features.len());
    for f in &design.features {
        let s = &f.source;
        ensure!(
            f.id > 0
                && !earlier.contains_key(&f.id)
                && s["name"] == f.name.as_str()
                && s.get("kernel_piece_order").is_none()
                && if design.format == "solidcraft/96" {
                    s["least_face_piece_order"] == true
                } else {
                    s.get("least_face_piece_order").is_none()
                },
            "invalid feature identity or kernel options on F{}",
            f.id
        );
        let count = match f.kind.as_str() {
            "box" => 3,
            "cylinder" => 2,
            "fillet" => 1,
            _ => bail!("unsupported operation"),
        };
        let names = s["param_names"]
            .as_array()
            .context("missing parameter declarations")?;
        ensure!(
            names.len() == count,
            "incorrect declaration count on F{}",
            f.id
        );
        for value in names {
            let name = value.as_str().context("invalid parameter declaration")?;
            ensure!(
                identifier(name)
                    && !design.parameters.contains_key(name)
                    && declarations.insert(name),
                "ambiguous dimension declaration on F{}",
                f.id
            );
        }
        let mut links = BTreeSet::new();
        links.extend(previous);
        if f.kind == "fillet" {
            fillet(design, f, &body, &earlier, &mut links)
        } else {
            primitive(design, f, &body, previous.is_none())
        }
        .with_context(|| format!("invalid {} F{}", f.kind, f.id))?;
        earlier.insert(f.id, f.kind.as_str());
        previous = Some(f.id);
        history.push(links.into_iter().collect());
    }
    for (f, links) in design.features.iter_mut().zip(history) {
        f.depends_on = links;
    }
    Ok(())
}
