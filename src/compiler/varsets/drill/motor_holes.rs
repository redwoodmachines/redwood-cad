//! Offline recovery of a directly driven, terminal, symmetric drilled pattern.
//! The stock, sketch and cutter are separate witnesses. All coordinates below
//! are body-local unless the containing part placement is explicitly applied.
//! A successful extraction says nothing about host execution eligibility.
mod clearance;
mod element_map;
mod evidence;
mod material;
mod profile;
mod sketch;
#[cfg(test)]
mod tests;
mod xml;
use anyhow::{Context, Result, ensure};
pub use clearance::AxialLayer;
use roxmltree::{Document, Node};
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Cursor, Read},
};
use xml::*;
use zip::ZipArchive;

type P = [f64; 3];
type N<'a> = Node<'a, 'a>;
type Zip<'a> = ZipArchive<Cursor<&'a [u8]>>;
const EPS: f64 = 1e-7;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Driver {
    pub sheet: String,
    pub sheet_id: u64,
    pub cell: String,
    pub alias: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pair {
    /// Ordinals in centers_mm. The first owns a radial constraint.
    pub ordinals: [usize; 2],
    pub dimension: usize,
    pub symmetry: usize,
    pub guide_constraint: usize,
    /// Relative to the directed angle control, in positive sketch rotation.
    pub quarter_turns: i8,
    pub distance_mm: f64,
    /// A source relation here need not be independently writable.
    pub source: Option<Driver>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Pattern {
    pub body: String,
    pub body_id: u64,
    pub container: String,
    pub container_id: u64,
    /// Parent transform Tx, Ty, Tz, quaternion X, Y, Z, W.
    pub container_placement: [f64; 7],
    pub feature: String,
    pub feature_id: u64,
    pub stock: String,
    pub stock_id: u64,
    pub sketch: String,
    pub sketch_id: u64,
    pub support_ref: String,
    pub depth: Driver,
    pub angle: Driver,
    /// None when the distance is a local sketch dimension.
    pub radial: Option<Driver>,
    pub origin: [f64; 3],
    pub axis: [f64; 3],
    pub centers_mm: Vec<[f64; 3]>,
    pub geometry_ids: Vec<u64>,
    pub guide_ids: [u64; 2],
    pub angle_constraint: usize,
    pub profile_constraint: usize,
    pub equality_constraints: Vec<usize>,
    pub profile_mm: f64,
    pub pairs: Vec<Pair>,
    pub radial_pair: [usize; 2],
    pub radial_mm: f64,
    pub orientation_deg: f64,
    pub nominal_depth_mm: f64,
    pub apex_depth_mm: f64,
    pub point_angle_deg: f64,
    pub diameter_mm: f64,
    pub radial_margin_mm: f64,
    pub angle_margin_deg: f64,
    pub depth_margin_mm: f64,
    /// Certified radial bounds of stock over the swept cutter footprints.
    pub layers: Vec<AxialLayer>,
}

impl Pattern {
    /// Compare an entire proposed edit with the recovered source, before
    /// executing it in a CAD host. Re-run recover on a native save.
    pub fn validate_edit(
        &self,
        radial_mm: f64,
        orientation_deg: f64,
        nominal_depth_mm: f64,
    ) -> Result<()> {
        let dd = (nominal_depth_mm - self.nominal_depth_mm).abs();
        ensure!(
            nominal_depth_mm.is_finite()
                && nominal_depth_mm > 0.
                && dd <= self.depth_margin_mm + 1e-12,
            "drill depth outside measured stock clearance"
        );
        self.positions(radial_mm, orientation_deg)?;
        Ok(())
    }

    /// Rebuild the centers from the solved symmetric and perpendicular relations.
    /// The host sketch plane looks down, so positive local Y points towards -Y.
    pub fn positions(&self, radial_mm: f64, orientation_deg: f64) -> Result<Vec<P>> {
        let dr = (radial_mm - self.radial_mm).abs();
        let da = (orientation_deg - self.orientation_deg).abs();
        ensure!(
            radial_mm.is_finite()
                && radial_mm > 0.
                && orientation_deg.is_finite()
                && (0.0..180.).contains(&orientation_deg),
            "invalid drill input"
        );
        ensure!(
            self.radial.is_some() || dr == 0.,
            "unbound radial dimension"
        );
        ensure!(
            dr <= self.radial_margin_mm + 1e-12
                && da <= self.angle_margin_deg + 1e-12
                && (dr == 0.
                    || da == 0.
                    || dr / self.radial_margin_mm + da / self.angle_margin_deg <= 1. + 1e-12),
            "drill movement not certified"
        );
        let mut out = vec![None; self.centers_mm.len()];
        for pair in &self.pairs {
            let r = if pair.ordinals == self.radial_pair {
                radial_mm
            } else {
                pair.distance_mm
            };
            let (s, c) = (orientation_deg + 90. * f64::from(pair.quarter_turns))
                .to_radians()
                .sin_cos();
            for (&i, k) in pair.ordinals.iter().zip([1., -1.]) {
                let point = [
                    self.origin[0] + r * c * k,
                    self.origin[1] - r * s * k,
                    self.origin[2],
                ];
                ensure!(
                    out.get_mut(i)
                        .context("unknown drill center")?
                        .replace(point)
                        .is_none(),
                    "duplicate drill center"
                );
            }
        }
        out.into_iter()
            .map(|p| p.context("missing drill center"))
            .collect()
    }
}

fn group(obj: N<'_>) -> Result<Vec<&str>> {
    let group = list(node(obj, "Group", "LinkList")?, "Link")?
        .into_iter()
        .map(|n| attr(n, "value"))
        .collect::<Result<Vec<_>>>()?;
    ensure!(
        group.len() == group.iter().collect::<BTreeSet<_>>().len(),
        "ambiguous group membership"
    );
    Ok(group)
}

fn container<'a>(graph: &Graph<'a>, body: &str) -> Result<(&'a str, [f64; 7])> {
    let mut parents = Vec::new();
    for (&name, &obj) in &graph.data {
        if graph.kind(name) == Some("App::Part") && group(obj)?.contains(&body) {
            let part = graph.get(name, "App::Part")?;
            ensure!(
                value(part, "Visibility", "Bool")? == "true" && expressions(part)?.is_empty(),
                "hidden or expression-driven container"
            );
            let p = node(part, "Placement", "PropertyPlacement")?;
            let [x, y, z] = xyz(p, ["Px", "Py", "Pz"])?;
            let [a, b, c] = xyz(p, ["Q0", "Q1", "Q2"])?;
            let d = number(p, "Q3")?;
            ensure!(
                close(a * a + b * b + c * c + d * d, 1.),
                "invalid rotation quaternion"
            );
            parents.push((name, [x, y, z, a, b, c, d]));
        }
    }
    let (name, placement) = one(parents.into_iter(), "direct containing part")?;
    for (&n, &obj) in &graph.data {
        if graph.kind(n) == Some("App::Part") {
            ensure!(!group(obj)?.contains(&name), "nested container");
        }
    }
    Ok((name, placement))
}

fn geometry(zip: &mut Zip<'_>, graph: &Graph<'_>, name: &str, key: &str) -> Result<Vec<u8>> {
    let file = attr(
        node(
            *graph.data.get(name).context("missing cache owner")?,
            key,
            "Part",
        )?,
        "file",
    )?;
    ensure!(file == format!("{name}.{key}.brp"), "unowned shape cache");
    read(zip, file)
}

pub fn recover(bytes: &[u8]) -> Result<Pattern> {
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(
        zip.len() <= 8192 && !zip.has_duplicate_names(),
        "ambiguous document archive"
    );
    let raw = read(&mut zip, "Document.xml")?;
    let xml = Document::parse(std::str::from_utf8(&raw)?)?;
    let graph = Graph::new(xml.root_element())?;
    let mut possible = Vec::new();
    for (&body, &item) in &graph.data {
        if graph.kind(body) != Some("PartDesign::Body")
            || value(item, "Visibility", "Bool")? != "true"
        {
            continue;
        }
        let tip = value(item, "Tip", "Link")?;
        if graph.kind(tip) == Some("PartDesign::Hole")
            && expressions(graph.data[tip])?
                .iter()
                .any(|e| e.attribute("path") == Some("Depth"))
        {
            possible.push((body, tip));
        }
    }
    let (body, feature) = one(possible.into_iter(), "visible terminal driven drill")?;
    let item = graph.get(body, "PartDesign::Body")?;
    let hole = graph.get(feature, "PartDesign::Hole")?;
    identity(item)?;
    identity(hole)?;
    let (container, container_placement) = container(&graph, body)?;
    let stock = value(hole, "BaseFeature", "Link")?;
    let support = graph.get(stock, graph.kind(stock).context("missing stock")?)?;
    ensure!(
        graph
            .kind(stock)
            .is_some_and(|ty| ty.starts_with("PartDesign::"))
            && value(support, "Suppressed", "Bool")? == "false",
        "unsupported stock feature"
    );
    identity(support)?;
    let profile = node(hole, "Profile", "LinkSub")?;
    let sketch = attr(profile, "value")?;
    let sk = graph.get(sketch, "Sketcher::SketchObject")?;
    ensure!(
        attr(profile, "count")? == "1" && attr(child(profile, "Sub")?, "value")?.is_empty(),
        "partial profile"
    );
    let members = group(item)?;
    ensure!(
        [stock, sketch, feature]
            .iter()
            .all(|name| members.contains(name)),
        "unowned feature"
    );
    for flag in [
        "DrillForDepth",
        "Midplane",
        "ModelThread",
        "Reversed",
        "Suppressed",
        "Tapered",
        "Threaded",
        "UseCustomThreadClearance",
    ] {
        ensure!(
            value(hole, flag, "Bool")? == "false",
            "unsupported hole flag {flag}"
        );
    }
    ensure!(
        value(hole, "HoleCutType", "Integer")? == "0"
            && value(hole, "DepthType", "Integer")? == "0"
            && value(hole, "DrillPoint", "Integer")? == "1",
        "expected a simple finite pointed drill"
    );
    let nominal_depth_mm = number(node(hole, "Depth", "Float")?, "value")?;
    let diameter_mm = number(node(hole, "Diameter", "Float")?, "value")?;
    let point_angle_deg = number(node(hole, "DrillPointAngle", "Float")?, "value")?;
    ensure!(
        nominal_depth_mm > EPS && diameter_mm > EPS && (5.0..175.).contains(&point_angle_deg),
        "invalid cutter"
    );
    let apex_depth_mm =
        nominal_depth_mm + 0.5 * diameter_mm / (0.5 * point_angle_deg.to_radians()).tan();
    let dep = one(expressions(hole)?.into_iter(), "depth control")?;
    ensure!(attr(dep, "path")? == "Depth", "unowned depth");
    let depth = graph.driver(attr(dep, "expression")?, nominal_depth_mm, "mm", true)?;
    graph.depends(feature, &[stock, sketch, body, &depth.sheet])?;
    let map =
        element_map::ElementMap::read(&graph, &mut zip, stock).context("stock element map")?;
    let solved = sketch::solve(&graph, sk, stock, &map).context("drill sketch")?;
    graph.depends(sketch, &[stock, &solved.angle.sheet])?;
    ensure!(
        solved.angle.sheet == depth.sheet
            && solved
                .pairs
                .iter()
                .filter_map(|p| p.source.as_ref())
                .all(|d| d.sheet == depth.sheet),
        "mixed sheets"
    );
    let mut out = Pattern {
        body: body.into(),
        body_id: graph.id(body)?,
        container: container.into(),
        container_id: graph.id(container)?,
        container_placement,
        stock: stock.into(),
        stock_id: graph.id(stock)?,
        feature: feature.into(),
        feature_id: graph.id(feature)?,
        sketch: sketch.into(),
        sketch_id: graph.id(sketch)?,
        support_ref: solved.support_ref,
        depth,
        angle: solved.angle,
        radial: solved.radial,
        origin: solved.origin,
        axis: [0., 0., 1.],
        centers_mm: solved.centers,
        geometry_ids: solved.geometry_ids,
        guide_ids: solved.guide_ids,
        angle_constraint: solved.angle_constraint,
        profile_constraint: solved.profile_constraint,
        equality_constraints: solved.equality_constraints,
        profile_mm: solved.profile_mm,
        pairs: solved.pairs,
        radial_pair: solved.radial_pair,
        radial_mm: solved.radial_mm,
        orientation_deg: solved.orientation_deg,
        nominal_depth_mm,
        apex_depth_mm,
        point_angle_deg,
        diameter_mm,
        radial_margin_mm: 0.,
        angle_margin_deg: 0.,
        depth_margin_mm: 0.,
        layers: Vec::new(),
    };
    let rebuilt = out.positions(out.radial_mm, out.orientation_deg)?;
    ensure!(
        rebuilt
            .into_iter()
            .zip(&out.centers_mm)
            .all(|(p, q)| same(p, *q)),
        "unsolved sketch centers"
    );
    let stock_ir = evidence::stock(geometry(&mut zip, &graph, stock, "Shape")?)?;
    evidence::attest(&out, solved.face, &stock_ir, |name, key| {
        geometry(&mut zip, &graph, name, key)
    })?;
    let measured = clearance::inspect(&stock_ir)?;
    let (dr, da, dd) = clearance::limits(
        &measured,
        &out.centers_mm,
        out.radial_pair,
        out.diameter_mm,
        out.nominal_depth_mm,
        out.apex_depth_mm,
    )?;
    out.radial_margin_mm = if out.radial.is_some() { dr } else { 0. };
    out.angle_margin_deg = da;
    out.depth_margin_mm = dd;
    out.layers = clearance::layers(
        &measured,
        &out.centers_mm,
        out.diameter_mm,
        out.apex_depth_mm,
    )?;
    out.material_removed_mm3(out.radial_mm, out.orientation_deg, out.nominal_depth_mm)?;
    ensure!(
        out.symmetric_difference_lower_bound_mm3(
            out.radial_mm,
            out.orientation_deg,
            out.nominal_depth_mm
        )? == 0.,
        "nonzero self difference"
    );
    Ok(out)
}
