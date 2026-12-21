//! cadmpeg 0.7.10's design wire records are private to this projection.
//! We preserve untouched numeric caches separately from any target edits.
use super::*;
use crate::{FILE_LIMIT, digest};
use anyhow::{anyhow, bail};
use cadmpeg_core::decode::DecodePolicy;
use cadmpeg_ir::{Codec, DecodeOptions};
use serde_json::Value;
use std::io::Cursor;

fn string(v: &Value) -> Option<String> {
    v.as_str().map(String::from)
}

fn unit(p: &Value) -> Option<String> {
    match p["kind"]["kind"].as_str()? {
        "integer" => Some("integer".into()),
        "quantity" => {
            let q = &p["kind"]["value"];
            if q["mass"] != 0 || q["time"] != 0 {
                return None;
            }
            match (q["length"].as_i64()?, q["angle"].as_i64()?) {
                (1, 0) => Some("mm".into()),
                (0, 1) => Some("rad".into()),
                (0, 0) => Some("scalar".into()),
                _ => None,
            }
        }
        _ => None,
    }
}

fn parameter(p: &Value) -> Result<Parameter> {
    let v = &p["value"]["value"];
    Ok(Parameter {
        id: p["id"].as_str().context("parameter id")?.into(),
        name: string(&p["name"]),
        owner_id: string(&p["owner"]["value"]),
        role: string(&p["source_settings"]["f3d:role"]["value"]["value"]),
        expression: string(&p["definition"]["value"]["value"]["text"]),
        value: v.as_f64(),
        unit: unit(p),
        text: string(v),
        native_ref: string(&p["native_ref"]),
    })
}

fn pcb_hole(
    native: &Value,
    params: &BTreeMap<String, Parameter>,
    centers: &BTreeMap<String, [f64; 2]>,
) -> Option<PcbHole> {
    let center_mm = *centers.get(native["native_ref"].as_str()?)?;
    let id = native["id"].as_str()?;
    let fields = &native["definition"]["operation"]["value"]["native_options"];
    let length = |role: &str| {
        let mut candidates = params
            .iter()
            .filter(|(_, p)| p.owner_id.as_deref() == Some(id) && p.role.as_deref() == Some(role));
        let (key, p) = candidates.next()?;
        let slot = &fields[format!("f3d:{}", p.name.as_deref()?)];
        let mm = p.value?;
        if candidates.next().is_some()
            || p.unit.as_deref() != Some("mm")
            || mm <= 0.
            || slot["kind"] != "length"
            || slot["value"]["kind"] != "parameter"
            || slot["value"]["value"] != p.id
        {
            return None;
        }
        Some((key.clone(), mm))
    };
    let (diameter_key, diameter_mm) = length("HoleDiameter")?;
    let (depth_key, depth_mm) = length("HoleDepth")?;
    Some(PcbHole {
        feature_id: id.into(),
        feature_name: native["name"].as_str()?.into(),
        center_mm,
        diameter_mm,
        depth_mm,
        diameter_key,
        depth_key,
    })
}

pub(super) fn frame(sketch: &Value) -> Result<Frame> {
    let p = &sketch["plane"];
    ensure!(
        p["kind"] == "placed" && sketch["solve"]["status"] == "current",
        "requires a current solved sketch"
    );
    ensure!(
        p["resolved_in"].as_object().is_some_and(|a| a.is_empty()),
        "external plane context"
    );
    let axis = |key: &str| -> Result<_> {
        let a = &p["resolved"][key];
        Ok([
            a["x"].as_f64().context("x")?,
            a["y"].as_f64().context("y")?,
            a["z"].as_f64().context("z")?,
        ])
    };
    let frame = Frame {
        origin_mm: axis("origin")?,
        x_axis: axis("x_axis")?,
        y_axis: axis("y_axis")?,
        normal: axis("z_axis")?,
    };
    frame.check()?;
    Ok(frame)
}

pub(super) struct Sweep {
    pub(super) source_intent: Intent,
    pub(super) key: String,
    pub(super) depth_mm: f64,
    pub(super) reversed: bool,
    pub(super) driver: String,
}

pub(super) fn normal_sweep(
    native: &Value,
    params: &BTreeMap<String, Parameter>,
    links: &BTreeMap<String, String>,
) -> Result<Sweep> {
    let e = &native["definition"]["operation"]["value"];
    ensure!(
        native["suppressed"]["kind"] == "literal" && native["suppressed"]["value"] == false,
        "inactive or unresolved extrusion"
    );
    ensure!(
        e["profile"]["at"]["kind"] == "input"
            && e["output"]["body"]["kind"] == "solid"
            && e["direction"]["kind"] == "profile_normal"
            && e["direction"]["reversed"]["kind"] == "literal"
            && e["origin"]["kind"] == "profile_plane"
            && e["span"]["kind"] == "between"
            && e["span"]["start"]["kind"] == "at_origin"
            && e["span"]["end"]["kind"] == "amount",
        "requires a single solid normal sweep from the sketch"
    );
    ensure!(
        ["draft", "fit", "outside", "sheet_cut", "loops"]
            .iter()
            .all(|k| e[k].is_null())
            && ["native_options", "source_settings"]
                .iter()
                .all(|k| e[k].as_object().is_some_and(|m| m.is_empty())),
        "additional extrusion settings are unsupported"
    );
    let boolean = &e["output"]["boolean"];
    let source_intent = match (boolean["kind"].as_str(), boolean["op"]["kind"].as_str()) {
        (Some("new_body"), _) => Intent::NewBody,
        (Some("apply"), Some("join")) => Intent::JoinTool,
        (Some("apply"), Some("cut")) => Intent::CutTool,
        _ => bail!("unsupported Boolean operation"),
    };

    let amount = &e["span"]["end"]["value"];
    let key = links
        .get(
            amount["value"]
                .as_str()
                .context("expected parameterized length")?,
        )
        .context("unresolved extrusion depth")?;
    let p = &params[key];
    ensure!(
        p.owner_id.as_deref() == native["id"].as_str() && p.unit.as_deref() == Some("mm"),
        "extrusion depth belongs to another feature or quantity"
    );
    let signed = p.value.context("unavailable depth")?;
    // Only an actual literal is editable. A computed expression with its old
    // cached numeric result is insufficient for the next edit.
    let literal = p
        .expression
        .as_deref()
        .and_then(|s| s.strip_suffix("[mm]"))
        .and_then(|s| s.parse::<f64>().ok())
        .context("requires a millimetre literal")?;
    ensure!(
        (literal - signed).abs() <= 1e-9_f64.max(signed.abs() * 1e-12),
        "depth literal and cache disagree"
    );
    let depth_mm = match amount["kind"].as_str() {
        Some("parameter") => signed,
        Some("negated") => -signed,
        _ => bail!("unsupported parameter binding"),
    };
    let reversed = e["direction"]["reversed"]["value"]
        .as_bool()
        .context("unresolved direction")?;
    Ok(Sweep {
        source_intent,
        key: key.clone(),
        depth_mm,
        reversed,
        driver: depth_key(key, signed),
    })
}

fn extrusion(
    design: &Value,
    native: &Value,
    params: &BTreeMap<String, Parameter>,
    links: &BTreeMap<String, String>,
) -> Result<Extrusion> {
    let Sweep {
        source_intent,
        key,
        depth_mm,
        reversed,
        driver,
    } = normal_sweep(native, params, links)?;
    let (sketch_id, regions) = profile::regions(design, native)?;
    let sketch = design["sketches"]
        .as_array()
        .context("no sketches")?
        .iter()
        .find(|s| s["id"] == sketch_id)
        .context("missing sketch")?;
    let solid = Extrusion {
        source_intent,
        sketch_id,
        parameter_key: key,
        frame: frame(sketch)?,
        regions,
        depth_mm,
        reversed,
        driver,
    };
    solid.volume_mm3()?;
    Ok(solid)
}

pub fn lift(bytes: &[u8]) -> Result<History> {
    ensure!(bytes.len() as u64 <= FILE_LIMIT, "input too large");
    let decoded = cadmpeg_codec_f3d::F3dCodec
        .decode(
            &mut Cursor::new(bytes),
            &DecodeOptions {
                policy: DecodePolicy::service(),
                ..Default::default()
            },
        )
        .map_err(|e| anyhow!("{e}"))?;
    let mut decoder_diagnostics = BTreeMap::new();
    for loss in &decoded.report().losses {
        *decoder_diagnostics
            .entry(format!("{:?}.{}", loss.severity, loss.code))
            .or_default() += 1;
    }
    let root = &decoded.ir().design;
    let design = &serde_json::to_value(root)?;
    let observations = design["parameters"]
        .as_array()
        .context("expected Fusion parameters")?
        .iter()
        .map(parameter)
        .collect::<Result<Vec<_>>>()?;
    let mut names = BTreeMap::new();
    for p in &observations {
        if let Some(name) = &p.name {
            *names.entry(name.clone()).or_insert(0usize) += 1;
        }
    }
    let mut parameters = BTreeMap::new();
    let mut links = BTreeMap::new();
    let mut owners: BTreeMap<String, Vec<String>> = BTreeMap::new();
    for p in observations {
        let key = p
            .name
            .clone()
            .filter(|s| safe_key(s) && s.len() <= 80 && names[s] == 1 && !s.starts_with("depth_"))
            .unwrap_or_else(|| format!("p_{}", &digest(p.id.as_bytes())[..24]));
        if let Some(owner) = &p.owner_id {
            owners.entry(owner.clone()).or_default().push(key.clone());
        }
        ensure!(
            links.insert(p.id.clone(), key.clone()).is_none()
                && parameters.insert(key, p).is_none(),
            "nonunique parameter binding"
        );
    }
    let mut timelines = vec![];
    let mut positions = BTreeMap::new();
    for c in design["containers"]
        .as_array()
        .context("expected Fusion containers")?
    {
        let item = &c["value"];
        if item["kind"] != "timeline" {
            continue;
        }
        let mut members = vec![];
        for member in item["members"].as_array().context("expected timeline")? {
            if member["kind"] == "feature" {
                let id = member["value"]
                    .as_str()
                    .context("missing feature id")?
                    .to_owned();
                positions
                    .entry(id.clone())
                    .or_insert((timelines.len(), members.len()));
                members.push(id);
            }
        }
        timelines.push(members);
    }
    let centers = pcb_holes::centers(decoded.ir(), bytes)?;
    let mut pcb_holes = vec![];
    let mut features = vec![];
    for f in design["features"]
        .as_array()
        .context("expected Fusion operations")?
    {
        let id = f["id"].as_str().context("feature id")?.to_owned();
        let op = &f["definition"]["operation"];
        let kind = op["kind"].as_str().unwrap_or("unknown");
        let operation = if kind == "native" {
            op["value"]["kind"].as_str().unwrap_or(kind)
        } else {
            kind
        };
        if operation == "f3d:PCBHole" {
            if let Some(hole) = pcb_hole(f, &parameters, &centers) {
                pcb_holes.push(hole);
            } else {
                *decoder_diagnostics
                    .entry("fusion.pcb-hole-unresolved".into())
                    .or_default() += 1;
            }
        }
        let (extrusion, unavailable) = if kind == "extrude" {
            match extrusion(design, f, &parameters, &links) {
                Ok(solid) => (Some(solid), None),
                Err(e) => (None, Some(format!("{e:#}"))),
            }
        } else {
            (None, Some("source observation only".into()))
        };
        features.push(Feature {
            name: string(&f["name"]),
            native_ref: string(&f["native_ref"]),
            operation: operation.into(),
            suppressed: f["suppressed"]["value"].as_bool(),
            parameter_keys: owners.remove(&id).unwrap_or_default(),
            id,
            extrusion,
            unavailable,
        });
    }
    features.sort_by_key(|f| {
        positions
            .get(&f.id)
            .copied()
            .unwrap_or((usize::MAX, usize::MAX))
    });
    let mut history = History {
        schema: SCHEMA.into(),
        source_sha256: digest(bytes),
        projection_scope: OUTCOME.into(),
        profile_tolerance_mm: 1e-5,
        timelines,
        prefix_evidence: prefix::capture(design),
        sequence_evidence: None,
        rounded_evidence: None,
        angle_evidence: None,
        shoulder_evidence: None,
        features,
        parameters,
        sketches: root.sketches.len(),
        sketch_entities: root.sketch_entities.len(),
        sketch_constraints: root.sketch_constraints.len(),
        pcb_holes,
        decoder_diagnostics,
    };
    history.rounded_evidence = rounded::capture(decoded.ir(), design, &history, &links).ok();
    if history.rounded_evidence.is_some() {
        history.shoulder_evidence =
            rounded::capture_shoulder(decoded.ir(), design, &history, &links).ok();
    } else {
        history.angle_evidence =
            rounded::capture_angle(decoded.ir(), design, &history, &links).ok();
    }
    if history.prefix_evidence.is_some() {
        // Unsupported references must never disable the shorter prefix.
        history.sequence_evidence = sequence::capture(decoded.ir(), design, &history).ok();
    }
    Ok(history)
}
