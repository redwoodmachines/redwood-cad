//! Project selected construction stock together with the rest of the visible
//! rigid assembly. The caller supplies the independently proven final feature's
//! immediate predecessor. Read only native metadata and its owned shape caches.
//! Exclude drawing, spreadsheet and presentation payloads from the geometry
//! decoder. No generated input is ever handed to an authoring application.
mod layout;
use super::{CHORD, Mesh, Sampling, dot, one, snapped};
use anyhow::{Context, Result, ensure};
use cadmpeg_codec_freecad::{FcstdDocumentBuilder, FcstdPropertyValue};
use cadmpeg_ir::{index::ModelIndex, topology::BodyKind};
use serde::{Deserialize, Serialize};
use std::{
    collections::BTreeMap,
    io::{Cursor, Read},
};
use zip::ZipArchive;

/// One occurrence. Apply transform once, outside any local cuts. The frozen
/// mesh includes the saved shape placement, which a local link can replace.
#[derive(Serialize, Deserialize, Clone, PartialEq, Debug)]
#[serde(deny_unknown_fields)]
pub struct PlacedMesh {
    pub object: String,
    pub path: Vec<String>,
    pub transform: [[f64; 4]; 3],
    pub mesh: Mesh,
}
const MEMBER_LIMIT: usize = 64 << 20;
type Archive<'a> = ZipArchive<Cursor<&'a [u8]>>;

fn retained_shape(zip: &mut Archive<'_>, item: &layout::Item, budget: &mut usize) -> Result<Mesh> {
    let owner = item
        .shape
        .strip_suffix(".Shape.brp")
        .context("expected shape cache")?;
    ensure!(
        !owner.is_empty()
            && owner
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_'),
        "invalid shape owner"
    );
    let mut raw = vec![];
    let entry = zip.by_name(&item.shape)?;
    let limit = MEMBER_LIMIT.min(*budget);
    let size = usize::try_from(entry.size())?;
    ensure!(
        size > 0 && size <= limit,
        "shape cache exceeds decode budget"
    );
    entry.take((limit + 1) as u64).read_to_end(&mut raw)?;
    ensure!(raw.len() == size, "invalid shape cache size");
    *budget -= size;
    let mut wrap = FcstdDocumentBuilder::new("Stock");
    wrap.add_object(owner, "Part::Feature")?
        .add_property(
            owner,
            "Shape",
            "Part::PropertyPartShape",
            vec![FcstdPropertyValue::attribute("Part", "file", &item.shape)],
        )?
        .add_side_entry(&item.shape, raw)?;
    let ir = wrap.build()?;
    let g = &ir.geometry;
    let body = one(g.bodies.iter())?;
    let region = one(g.regions.iter())?;
    let shell = one(g.shells.iter())?;
    ensure!(
        body.kind == BodyKind::Solid
            && region.body == body.id
            && shell.region == region.id
            && region.unstated.is_none()
            && shell.unstated.is_none()
            && shell.members.is_empty()
            && g.faces.iter().all(|f| f.shell == shell.id)
            && (1..=4096).contains(&g.faces.len())
            && g.edges.len() <= 16384,
        "expected one complete closed solid"
    );
    let pose = body.transform.unwrap_or_default();
    let rows = pose.rows();
    ensure!(
        pose.is_proper_rigid()
            && item
                .shape_placement
                .iter()
                .flatten()
                .zip(rows.iter().flatten())
                .all(|(a, b)| (a - b).abs() < 1e-7),
        "native shape placement disagrees with object"
    );
    let mut doc = crate::model::Document::new("cadir", &[]);
    crate::native::measure(
        &mut doc,
        cadmpeg_measure::MeasureInput {
            ir: &ir,
            fidelity: None,
            geometry_transferred: true,
        },
    )?;
    let shape = &one(doc.bodies.iter())?.shape;

    // Small shaft and bearing surfaces need a tighter chord at the boundary.
    // The final, independent acceptance criterion is the integrated BREP.
    let idx = ModelIndex::new_model_only(&ir);
    let mut sample = Sampling {
        edge_chord: Some(CHORD * 0.25),
        ..Sampling::default()
    };
    let mut faces = Vec::new();
    for f in &g.faces {
        let (chart, rings) = sample.face(&idx, f)?;
        faces.extend(chart.triangles(&rings, &sample.points, f.sense)?);
    }
    // cadmpeg carries the root location on the body, not its vertices.
    for point in &mut sample.points {
        *point = std::array::from_fn(|k| {
            snapped(dot([rows[k][0], rows[k][1], rows[k][2]], *point) + rows[k][3])
        });
    }
    Mesh::assemble(item.object.clone(), sample.points, faces, shape, None)
}

pub(crate) fn project_stock(
    bytes: &[u8],
    target: &str,
    stock_feature: &str,
) -> Result<Vec<PlacedMesh>> {
    let items = layout::layout(bytes, target, stock_feature)?;
    ensure!(
        (1..=64).contains(&items.len()) && items.iter().filter(|x| x.object == target).count() == 1,
        "expected one uninstanced stock target"
    );
    let mut archive = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(!archive.has_duplicate_names(), "duplicate shape cache");
    let mut budget = 256 << 20;
    let mut out = Vec::new();
    let mut bodies = BTreeMap::<String, Mesh>::new();
    for item in items {
        let instance = if let Some(saved) = bodies.get(&item.object) {
            saved.clone()
        } else {
            let body = retained_shape(&mut archive, &item, &mut budget)
                .with_context(|| format!("retained shape {}", item.object))?;
            bodies.insert(item.object.clone(), body.clone());
            body
        };
        out.push(PlacedMesh {
            object: item.object,
            path: item.path,
            transform: item.placement,
            mesh: instance,
        });
    }
    Ok(out)
}

/// Only the initial no-op recompute may resample a non-editable occurrence.
/// Later transactions must preserve the baseline stock exactly.
pub(crate) fn frozen_residual(a: &PlacedMesh, b: &PlacedMesh) -> Result<f64> {
    ensure!(
        !a.path.is_empty()
            && a.path == b.path
            && a.object == b.object
            && a.object == a.mesh.body
            && a.transform.iter().flatten().all(|x| x.is_finite())
            && a.transform == b.transform,
        "frozen occurrence identity or placement changed"
    );
    super::residual::bounded(&a.mesh, &b.mesh, 200.)
}
