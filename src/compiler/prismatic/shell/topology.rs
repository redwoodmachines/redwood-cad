//! Validate selected faces and external construction geometry by incidence in
//! native BREP order. Matching coordinates on an unrelated face are invalid.
use super::*;
use std::io::{Cursor, Read};
use zip::ZipArchive;

type P = [f64; 3];
fn same(a: P, b: P) -> bool {
    a.into_iter().zip(b).all(|(x, y)| near(x, y))
}
fn index(reference: &Link, kind: &str) -> Result<usize> {
    let key = &reference.subelement;
    ensure!(graph::indexed_ref(key, kind), "unknown native subelement");
    Ok(key[kind.len()..].parse()?)
}
fn member(archive: &mut ZipArchive<Cursor<&[u8]>>, name: &str) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    archive
        .by_name(name)?
        .take(1_048_577)
        .read_to_end(&mut bytes)?;
    ensure!(
        !bytes.is_empty() && bytes.len() <= 1_048_576,
        "unexpected cache size"
    );
    Ok(bytes)
}
pub(super) fn check(p: &Program, bytes: &[u8], records: &BTreeMap<&str, Item<'_>>) -> Result<()> {
    let mut archive = ZipArchive::new(Cursor::new(bytes))?;
    let dims = &p.drivers_mm;
    let m = &p.model;
    let x = m.inner_half[0].get(dims)?;
    let y = m.inner_half[1].get(dims)?;
    let t = m.thickness.get(dims)?;
    let z = m.height.get(dims)?;
    let h = z + m.rim_height.get(dims)?;
    let lip = &p.sketches[&p.order[3]];
    let holes = &p.sketches[&p.order[5]];
    for (owner, (selection, normal, bounds, sketch)) in [2, 3, 5].into_iter().zip([
        (&p.opening, [0., 0., 1.], [[-x, -y, z], [x, y, z]], None),
        (
            &lip.support,
            [0., 0., 1.],
            [[-x - t, -y - t, z], [x + t, y + t, z]],
            Some(lip),
        ),
        (
            &holes.support,
            [0., -1., 0.],
            [[-x - t, y, 0.], [x + t, y, h]],
            Some(holes),
        ),
    ]) {
        let data = member(&mut archive, &format!("{}.Shape.brp", selection.object))?;
        let shape = elements::elements(&data)?;
        let names = mapping::aliases(
            &member(&mut archive, &format!("{}.Shape.Map.txt", selection.object))?,
            [shape.vertices.len(), shape.edges.len(), shape.faces.len()],
        )?;
        let verify = |reference: &Link, node: Item<'_>| -> Result<()> {
            let key = &reference.subelement;
            let alias = names.get(key).context("missing persistent name")?;
            ensure!(
                attr(node, "shadow")? == format!("{alias}.{key}"),
                "incorrect persistent name for {}.{key}",
                reference.object
            );
            Ok(())
        };
        let obj = records[p.order[owner].as_str()];
        let support = match sketch {
            None => graph::child(graph::field(obj, "Base", "LinkSub")?, "Sub")?,
            Some(_) => graph::child(
                graph::field(obj, "AttachmentSupport", "LinkSubList")?,
                "Link",
            )?,
        };
        verify(selection, support)?;
        let face = shape
            .faces
            .get(index(selection, "Face")? - 1)
            .context("missing support face")?;
        ensure!(
            same(face.normal, normal) && face.bounds.iter().zip(bounds).all(|(&a, b)| same(a, b)),
            "wrong face for {}.{}",
            selection.object,
            selection.subelement
        );
        let Some(sketch) = sketch else { continue };
        let world = |coords: &Xy| -> Result<P> {
            let u = coords[0].get(dims)?;
            let v = coords[1].get(dims)?;
            Ok(if normal[2] == 1. {
                [u, v, z]
            } else {
                [u, y, v]
            })
        };
        let external = graph::field(obj, "ExternalGeometry", "LinkSubList")?
            .children()
            .filter(|node| node.has_tag_name("Link"))
            .collect::<Vec<_>>();
        ensure!(
            external.len() == sketch.external.len(),
            "external reference count mismatch"
        );
        for ((reference, projection), node) in sketch
            .external
            .iter()
            .zip(&sketch.projections)
            .zip(external)
        {
            verify(reference, node)?;
            ensure!(
                reference.object == selection.object,
                "reference changed owner"
            );
            match projection {
                Primitive::Point { p } => {
                    let i = index(reference, "Vertex")?;
                    let vertex = shape.vertices.get(i - 1).context("missing vertex")?;
                    ensure!(
                        face.vertex_ids.contains(&i) && same(*vertex, world(p)?),
                        "detached projected point"
                    );
                }
                Primitive::Line { a, b } => {
                    let i = index(reference, "Edge")?;
                    let &[u, v] = shape.edges.get(i - 1).context("missing edge")?;
                    let (a, b) = (world(a)?, world(b)?);
                    ensure!(
                        face.edge_ids.contains(&i)
                            && ((same(u, a) && same(v, b)) || (same(u, b) && same(v, a))),
                        "detached projected edge"
                    );
                }
                _ => bail!("unsupported external geometry"),
            }
        }
    }
    Ok(())
}
