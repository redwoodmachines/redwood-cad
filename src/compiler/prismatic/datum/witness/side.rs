//! Verify the physical identity of an extruded side face. An older FreeCAD
//! cache may split unrelated faces differently. The selected plane still
//! needs one unambiguous, closed and consistently directed polygon.
use super::{Point, decode, equal, same, traverse};
use crate::compiler::prismatic::{Feature, PlanarSupport, ProfileRef, TopologyChange};
use anyhow::{Context, Result, bail, ensure};
use std::collections::BTreeSet;

struct Boundary {
    normal: Point,
    offset: f64,
    vertices: Vec<Point>,
    faces: usize,
    edges: usize,
}

fn dot(a: Point, b: Point) -> f64 {
    a.into_iter().zip(b).map(|(u, v)| u * v).sum()
}

fn boundary(cache: &[u8], profile: &ProfileRef) -> Result<Boundary> {
    let link = profile.support.as_ref().context("missing face support")?;
    let ordinal = link
        .subelement
        .strip_prefix("Face")
        .context("expected planar support")?
        .parse::<usize>()?;
    let (nodes, root) = decode(cache)?;
    let (edges, faces) = traverse(&nodes, root)?;
    let normal = profile.placement.normal();
    let offset = dot(normal, profile.placement.translation_mm);
    let mut matches = faces.iter().enumerate().filter(|(_, u)| {
        let plane = nodes[u.id].placed(**u);
        let sign = if u.rev { -1. } else { 1. };
        plane[0] == 1.
            && equal(
                &normal,
                &[sign * plane[4], sign * plane[5], sign * plane[6]],
            )
            && same(dot(normal, [plane[1], plane[2], plane[3]]), offset)
    });
    let (index, &face) = matches.next().context("support sketch off its face")?;
    ensure!(
        index + 1 == ordinal && matches.next().is_none(),
        "ambiguous or stale face selection"
    );
    let [wire] = nodes[face.id].children.as_slice() else {
        bail!("expected one side boundary")
    };
    let wire = wire.at(face);
    let uses = &nodes[wire.id].children;
    ensure!((3..=512).contains(&uses.len()), "invalid polygon size");
    let mut ordered = Vec::new();
    let mut endpoints = Vec::new();
    let mut visited = BTreeSet::new();
    for edge in uses {
        let e = edge.at(wire);
        let record = &nodes[e.id];
        let line = record.placed(e);
        ensure!(
            line.len() == 9
                && line[0] == 1.
                && line[8] > line[7]
                && same(
                    line[4] * line[4] + line[5] * line[5] + line[6] * line[6],
                    1.
                )
                && !record.children[0].rev
                && record.children[1].rev,
            "invalid straight boundary"
        );
        let mut points = [[0.; 3]; 2];
        let mut pair = [record.children[0].at(e), record.children[1].at(e)];
        for (i, v) in pair.iter().enumerate() {
            points[i].copy_from_slice(&nodes[v.id].placed(*v)[1..4]);
            ensure!(
                (0..3).all(|j| same(points[i][j], line[1 + j] + line[4 + j] * line[7 + i]))
                    && same(dot(points[i], normal), offset),
                "vertex off the selected plane or line"
            );
        }
        if e.rev {
            pair.swap(0, 1);
            points.swap(0, 1);
        }
        let [a, b] = pair.map(|v| v.key());
        ensure!(
            visited.insert(a) && !equal(&points[0], &points[1]),
            "repeated boundary vertex"
        );
        endpoints.push((a, b));
        ordered.push(points[0]);
    }
    ensure!(
        endpoints
            .iter()
            .zip(endpoints.iter().cycle().skip(1))
            .all(|(a, b)| a.1 == b.0),
        "open or reversed side boundary"
    );
    Ok(Boundary {
        normal,
        offset,
        vertices: ordered,
        faces: faces.len(),
        edges: edges.len(),
    })
}

fn span(feature: &Feature) -> Result<[f64; 2]> {
    let placement = &feature.profile.placement;
    let normal = placement.normal();
    ensure!(
        same(normal[0], 0.)
            && same(normal[1], 0.)
            && same(normal[2].abs(), 1.)
            && !feature.midplane,
        "expected normal one-sided extrusion"
    );
    let start = placement.translation_mm[2];
    let sign = if (feature.kind == "PartDesign::Pocket") != feature.reversed {
        -1.
    } else {
        1.
    };
    let depth = feature.depth_mm.context("unsupported extrusion limit")?;
    Ok([start, start + sign * normal[2].signum() * depth])
}

pub(in crate::compiler::prismatic::datum) fn verify(
    cache: [&[u8]; 2],
    owners: [&Feature; 2],
    profiles: [&ProfileRef; 2],
    topology: Option<&TopologyChange>,
) -> Result<PlanarSupport> {
    let mut a = boundary(cache[0], profiles[0])?;
    let b = boundary(cache[1], profiles[1])?;
    let census = TopologyChange {
        faces: [a.faces, b.faces],
        edges: [a.edges, b.edges],
    };
    ensure!(
        if let Some(expected) = topology {
            expected == &census
        } else {
            a.faces == b.faces && a.edges == b.edges
        },
        "cache and live topology counts disagree"
    );
    ensure!(
        same(a.normal[2], 0.)
            && equal(&a.normal, &b.normal)
            && same(a.offset, b.offset)
            && a.vertices.len() == b.vertices.len(),
        "support plane or polygon changed"
    );
    let before = span(owners[0])?;
    let after = span(owners[1])?;
    let mut moved = 0;
    for p in &mut a.vertices {
        if let Some(k) = before.iter().position(|&z| same(z, p[2])) {
            moved += usize::from(!same(before[k], after[k]));
            p[2] += after[k] - before[k];
        }
    }
    // Native wires can change their first edge. Reversal and permutations
    // still change the directed boundary.
    let mut starts = b
        .vertices
        .iter()
        .enumerate()
        .filter(|(_, p)| equal(&a.vertices[0], &p[..]));
    let (start, _) = starts.next().context("missing first polygon vertex")?;
    ensure!(starts.next().is_none(), "ambiguous polygon vertex");
    let residual = a
        .vertices
        .iter()
        .zip(b.vertices.iter().cycle().skip(start))
        .flat_map(|(x, y)| x.iter().zip(y).map(|(u, v)| (u - v).abs()))
        .fold(0f64, f64::max);
    ensure!(
        same(residual, 0.),
        "side profile does not follow the extrusion"
    );
    Ok(PlanarSupport {
        normal: a.normal,
        signed_offset_mm: a.offset,
        boundary_edges: a.vertices.len(),
        moved_vertices: moved,
        max_vertex_residual_mm: residual,
    })
}
