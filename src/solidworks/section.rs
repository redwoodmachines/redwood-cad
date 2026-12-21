//! Match frozen sketch circles to saved side faces using their generators.
//! A reference pitch circle may cross the bolt holes. Keep it only when
//! all actual wall generators, all hole centres and the pitch agree.
use super::*;
use std::collections::BTreeMap;

pub(super) struct Section {
    pub outer: Hole,
    pub diameter_id: Option<String>,
    pub holes: Vec<Hole>,
    pub bore: Option<Bore>,
    pub guide: Option<Guide>,
    pub opaque: Vec<String>,
}

fn uv(v: &Value) -> Result<[f64; 2]> {
    Ok([value(&v["u"])?, value(&v["v"])?])
}
fn distance(a: [f64; 2], b: [f64; 2]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2)).sqrt()
}

struct Sketch<'a> {
    d: &'a Value,
    points: BTreeMap<&'a str, [f64; 2]>,
    circles: BTreeMap<&'a str, ([f64; 2], f64)>,
    slots: BTreeMap<&'a str, u64>,
    lane: &'a str,
}

impl<'a> Sketch<'a> {
    fn read(d: &'a Value, sketch: &'a Value) -> Result<Self> {
        let key = text(&sketch["id"])?;
        let marker = key
            .strip_prefix("sldprt:model:sketch#markers:")
            .context("missing sketch marker")?;
        let (lane, _) = marker.split_once(':').context("missing source block")?;
        ensure!(
            sketch["native_ref"] == format!("sldprt:feature-input:resolved-features#{lane}"),
            "wrong sketch source"
        );
        let mut points = BTreeMap::new();
        let mut circles = BTreeMap::new();
        let mut centers = BTreeMap::new();
        let mut records = BTreeMap::new();
        let mut extra_origin = false;
        for entity in rows(&d["sketch_entities"])? {
            let id = text(&entity["id"])?;
            let native = text(&entity["native_ref"])?;
            let marker_id = id
                .strip_prefix(&format!("sldprt:model:sketch-entity#markers:{marker}:"))
                .context("wrong sketch marker")?
                .parse::<u64>()?;
            let offset = native
                .strip_prefix(&format!("sldprt:feature-input:sketch-entity#{lane}:"))
                .context("wrong sketch block")?
                .parse::<u64>()?;
            ensure!(
                entity["sketch"] == key
                    && entity["definition"]["kind"] == "free"
                    && records.insert(offset, (marker_id, id)).is_none()
                    && entity["native_options"] == json!({})
                    && entity["source_settings"] == json!({}),
                "unsupported sketch binding"
            );
            let geom = &entity["definition"]["value"];
            match text(&geom["kind"])? {
                "point" => {
                    let center = uv(&geom["value"])?;
                    if rows(&entity["roles"])?.is_empty() {
                        ensure!(!extra_origin && center == [0.; 2], "unknown point");
                        extra_origin = true;
                    } else {
                        ensure!(points.insert(id, center).is_none(), "duplicate center");
                    }
                    for role in rows(&entity["roles"])? {
                        ensure!(
                            role["role"] == json!({"kind":"center"})
                                && centers.insert(text(&role["of"])?, center).is_none(),
                            "circle has ambiguous center"
                        );
                    }
                }
                "circle" => {
                    let circle = &geom["value"];
                    let r = value(&circle["radius"])?;
                    ensure!(
                        r > MM
                            && entity["construction"] == false
                            && entity["roles"] == json!([])
                            && circles.insert(id, (uv(&circle["center"])?, r)).is_none(),
                        "invalid sketch circle"
                    );
                }
                _ => bail!("expected only circles and centers"),
            }
        }
        ensure!(
            circles.len() == centers.len()
                && circles.iter().all(|(k, (c, _))| centers.get(k) == Some(c)),
            "center roles disagree with stored curves"
        );
        // Native operands index the point and arc arrays independently.
        // Restrict recovery to complete blocks whose marker order agrees
        // with record offsets. Never index by the order of the IR rows.
        let mut slots = BTreeMap::new();
        let mut counts = [0_u64; 2];
        let mut last = None;
        for (marker, id) in records.into_values() {
            let group = usize::from(circles.contains_key(id));
            ensure!(
                last.is_none_or(|(k, m)| k <= group && m < marker)
                    && slots.insert(id, counts[group]).is_none(),
                "ambiguous sketch marker order"
            );
            counts[group] += 1;
            last = Some((group, marker));
        }
        Ok(Self {
            d,
            points,
            circles,
            slots,
            lane,
        })
    }

    /// Each recovered hole is a current, complete cylindrical wall. Sketch
    /// coordinates and radii are checked, then we keep the exact BREP values.
    fn sections(&self, g: &Value, x: [f64; 3], z: [f64; 3]) -> Result<Section> {
        let y = cross(z, x);
        let mut recognized = BTreeSet::new();
        let mut outer = None;
        let mut bore = None;
        let mut holes = Vec::new();
        for record in rows(&self.d["names"])? {
            let generated = &record[1]["name"]["value"];
            if generated["role"]["kind"] != "side" {
                continue;
            }
            let id = text(&generated["generator"]["value"])?;
            let &(center, r) = self
                .circles
                .get(id)
                .context("side generator is not a sketch circle")?;
            ensure!(recognized.insert(id), "ambiguous side generator");
            let face = find(&g["faces"], text(&record[0]["value"])?)?;
            let surface = &find(&g["surfaces"], text(&face["surface"])?)?["geometry"]["value"];
            let o = xyz(&surface["origin"])?;
            let uv = [dot(o, x), dot(o, y)];
            let radius = value(&surface["radius"])?;
            ensure!(
                surface["kind"] == "cylinder"
                    && distance(center, uv) < MM
                    && (radius - r).abs() < MM
                    && radius > 2. * MM,
                "frozen sketch disagrees with side"
            );
            let hole = Hole {
                center_mm: uv,
                diameter_mm: 2. * radius,
                circle: id.into(),
            };
            match text(&face["sense"])? {
                "forward" => ensure!(
                    uv == [0.; 2] && outer.replace(hole).is_none(),
                    "expected one centered outside"
                ),
                "reversed" if uv == [0.; 2] => ensure!(
                    bore.replace(Bore {
                        diameter_mm: hole.diameter_mm,
                        circle: hole.circle,
                        edges: Default::default()
                    })
                    .is_none(),
                    "multiple central bores"
                ),
                "reversed" => holes.push(hole),
                _ => bail!("unknown wall orientation"),
            }
        }
        holes.sort_by(|a, b| a.circle.cmp(&b.circle));
        ensure!(
            recognized.len() + usize::from(!holes.is_empty()) == self.circles.len(),
            "unmatched profiles"
        );
        Ok(Section {
            outer: outer.context("missing outside")?,
            diameter_id: None,
            holes,
            bore,
            guide: None,
            opaque: Vec::new(),
        })
    }

    fn guide(
        &self,
        s: &Section,
        owner: &str,
        source: &str,
        id: &str,
        target: &str,
    ) -> Result<Guide> {
        ensure!(
            s.holes.len() >= 2
                && !s.holes.iter().any(|h| h.circle == target)
                && s.outer.circle != target
                && !s.bore.as_ref().is_some_and(|b| b.circle == target),
            "guide also supplies a wall"
        );
        let ref_param = find(&self.d["parameters"], id)?;
        let pitch = value(&ref_param["value"]["value"])?;
        let owner_ref = json!({"kind":"feature","value":owner});
        ensure!(
            id == format!("sldprt:model:parameter#reference:{source}")
                && ref_param["owner"] == owner_ref
                && ref_param["scope"] == self.d["scopes"][0]["definition"]
                && ref_param["definition"] == json!({"kind":"driven"})
                && ref_param["kind"]
                    == json!({"kind":"quantity","value":{"length":1,"angle":0,"mass":0,"time":0}})
                && ref_param["value"]["kind"] == "number"
                && ref_param.get("position").is_none()
                && ref_param.get("native_ref").is_none()
                && ref_param["native_options"] == json!({})
                && ref_param["source_settings"] == json!({})
                && s.holes
                    .iter()
                    .all(|h| (2. * distance(h.center_mm, [0.; 2]) - pitch).abs() < 2. * MM),
            "inconsistent pitch reference"
        );
        let count = rows(&self.d["parameters"])?
            .iter()
            .find(|q| q["kind"]["kind"] == "integer")
            .context("missing frozen count")?;
        let n = s.holes.len();
        let token = text(&count["id"])?;
        let key = owner
            .strip_prefix("sldprt:model:feature#")
            .context("unknown count owner")?;
        ensure!(
            token == format!("sldprt:model:parameter#{key}:0")
                && count["owner"] == owner_ref
                && count["position"] == 0
                && count["scope"] == ref_param["scope"]
                && count["native_options"] == json!({})
                && count["source_settings"] == json!({})
                && text(&count["native_ref"])?
                    .starts_with(&format!("sldprt:feature-input:scalar#{}:", self.lane))
                && count["value"] == json!({"kind":"integer","value":n})
                && count["definition"]
                    == json!({"kind":"expression","value":{"kind":"source","value":{
               "dialect":{"kind":"solid_works"},"tokens":[{"kind":"text","value":n.to_string()}],"unplaced":[]}}}),
            "hole count differs from the saved sketch"
        );
        Ok(Guide {
            diameter_mm: pitch,
            diameter_id: id.into(),
            circle: target.into(),
            count_id: token.into(),
        })
    }
}

fn opaque(row: &Value, pattern: &Section, sketch: &Sketch<'_>) -> Result<()> {
    let o = &row["native_options"];
    let body = &row["relation"]["value"];
    let operands = rows(&body["operands"])?;
    let kind = text(&body["kind"])?;
    ensure!(
        o.as_object().is_some_and(|x| x.len() == 7)
            && o["sldprt:native_flags"]
                == json!({"kind":"integer","value":{"kind":"literal","value":0}})
            && operands.len() == 2
            && operands[0] != operands[1]
            && o["sldprt:operand.0.class-tag"] == o["sldprt:operand.1.class-tag"]
            && body["values"] == json!([]),
        "unknown sketch operand flags"
    );
    for (n, op) in operands.iter().enumerate() {
        let field = |k: &str| &o[format!("sldprt:operand.{n}.{k}")];
        let literal = |k: &str, x: Value| json!({"kind":k,"value":{"kind":"literal","value":x}});
        let class = text(&field("class-tag")["value"]["value"])?;
        let index = field("index")["value"]["value"]
            .as_u64()
            .context("missing operand index")?;
        let operand = text(&field("kind")["value"]["value"])?;
        ensure!(
            u16::from_str_radix(
                class.strip_prefix("0x").context("missing operand class")?,
                16
            )
            .is_ok()
                && field("class-tag") == &literal("text", json!(class))
                && field("index") == &literal("integer", json!(index))
                && field("kind") == &literal("text", json!(operand)),
            "invalid native relation"
        );
        if op["kind"] == "entity" {
            ensure!(
                sketch.slots.get(text(&op["value"])?) == Some(&index),
                "native slot does not identify this operand"
            );
        }
        match (kind, operand) {
            (
                "sldprt:sketch-relation:9",
                "sldprt:relation-operand:unknown:unresolved"
                | "sldprt:relation-operand:point:unresolved",
            ) => ensure!(
                *op == json!({"kind":"model","value":{"at":{"kind":"input"},"picks":{"kind":"named",
                 "value":[{"native":{"codec":"sldprt","value":{"kind":"integers","value":[index]}},"target":{"kind":"native","value":{}}}]}}}),
                "wrong unresolved operand"
            ),
            ("sldprt:sketch-relation:9", "sldprt:relation-operand:point") => ensure!(
                op["kind"] == "entity" && sketch.points.get(text(&op["value"])?) == Some(&[0.; 2]),
                "wrong reference point"
            ),
            ("sldprt:sketch-relation:57", "sldprt:relation-operand:arc") => ensure!(
                op["kind"] == "entity" && pattern.holes.iter().any(|h| op["value"] == h.circle),
                "unbound through hole"
            ),
            _ => bail!("unsupported native relation"),
        }
    }
    Ok(())
}

pub(super) fn recover(
    d: &Value,
    g: &Value,
    sketch: &Value,
    x: [f64; 3],
    z: [f64; 3],
) -> Result<Section> {
    let entity = Sketch::read(d, sketch)?;
    let mut s = entity.sections(g, x, z)?;
    let owner = text(&sketch["owner"])?;
    let mut radial = false;
    let mut ids = BTreeSet::new();
    for row in rows(&d["sketch_constraints"])? {
        ensure!(
            row["sketch"] == sketch["id"] && row["source_settings"] == json!({}),
            "wrong sketch constraint owner"
        );
        let rel = &row["relation"];
        let body = &rel["value"];
        let kind = text(&rel["kind"])?;
        let id = text(&row["id"])?;
        ensure!(ids.insert(id), "duplicate sketch constraint");
        if kind == "radial" {
            let source = id
                .strip_prefix("sldprt:model:sketch-constraint#relation:")
                .context("missing relation identity")?;
            let target = text(&body["of"])?;
            let param = text(&body["value"]["value"])?;
            ensure!(
                !radial
                    && source.starts_with(&format!("{}:", entity.lane))
                    && row["native_ref"]
                        == format!("sldprt:feature-input:relation-instance#{source}")
                    && body["measure"] == "diameter"
                    && body["value"]["kind"] == "parameter"
                    && row["native_options"] == json!({}),
                "invalid radial constraint"
            );
            radial = true;
            let &(center, r) = entity
                .circles
                .get(target)
                .context("unknown radial circle")?;
            let measured = if s.holes.is_empty() {
                let v = dimension(d, param, owner, 0, true, false)?;
                ensure!(
                    s.outer.circle == target && (v - s.outer.diameter_mm).abs() < MM,
                    "wrong diameter assignment"
                );
                s.diameter_id = Some(param.into());
                v
            } else {
                let guide = entity.guide(&s, owner, source, param, target)?;
                let v = guide.diameter_mm;
                s.guide = Some(guide);
                v
            };
            ensure!(
                center == [0.; 2] && (r - measured / 2.).abs() < MM,
                "stale driven dimension"
            );
            continue;
        }
        ensure!(
            row.get("native_ref").is_none()
                && id
                    .strip_prefix(&format!(
                        "sldprt:model:sketch-constraint#relation-row:{}:",
                        entity.lane
                    ))
                    .is_some_and(|n| n.parse::<u64>().is_ok()),
            "wrong native row"
        );
        if kind == "native" {
            opaque(row, &s, &entity)?;
            s.opaque.push(id.into());
            continue;
        }
        ensure!(
            body["a"]["kind"] == "entity"
                && body["b"]["kind"] == "entity"
                && row["native_options"] == json!({}),
            "unbound operands"
        );
        let a = entity
            .points
            .get(text(&body["a"]["value"])?)
            .context("unknown point")?;
        let b = text(&body["b"]["value"])?;
        // These are independent, recorded predicates. Several distinct
        // centers may lie on one pitch circle. Keep each original binding
        // in Program.sketch_constraints and infer no pattern seed.
        match kind {
            "coincident" => {
                let &(o, r) = entity.circles.get(b).context("unknown circle")?;
                ensure!((distance(*a, o) - r).abs() < MM, "point moved off circle");
            }
            "vertical" => ensure!(
                body["a"] != body["b"]
                    && (a[0] - entity.points.get(b).context("unknown second point")?[0]).abs() < MM,
                "vertical relation moved"
            ),
            _ => bail!("unsupported sketch constraint"),
        }
    }
    ensure!(radial, "missing frozen reference");
    s.opaque.sort_unstable();
    Ok(s)
}
