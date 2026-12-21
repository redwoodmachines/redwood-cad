use super::occ::{self, Kind, Point, Side, norm, sub};
use anyhow::{Result, bail, ensure};

/// Verify a closed polygon as an ordered list of directed, trimmed segments.
/// The first index remains the authored seam. Matching only the vertex set
/// could accept a reversed profile or different connectivity.
pub(crate) fn check_wire(data: &[u8], expected: &[Point]) -> Result<()> {
    let m = occ::read_wire(data)?;
    let wire = &m.nodes[m.root.index];
    let n = expected.len();
    ensure!(
        n >= 3 && wire.uses.len() == n && m.root.side == Side::Forward,
        "wire size or orientation changed"
    );
    let frame = m.locations[m.root.location];
    let mut ids = vec![None; n];
    for (index, link) in wire.uses.iter().enumerate() {
        let e = &m.nodes[link.index];
        let Kind::Edge { tol, points } = e.kind else {
            bail!("expected polygon edge")
        };
        ensure!(
            tol <= 1e-6 && link.side != Side::Internal,
            "internal or degenerate wire edge"
        );
        let pose = frame.compose(m.locations[link.location]);
        let &[a, b] = e.uses.as_slice() else {
            bail!("expected two terminal vertices")
        };
        let ends = match (a.side, b.side) {
            (Side::Forward, Side::Reverse) => [a, b],
            (Side::Reverse, Side::Forward) => [b, a],
            _ => bail!("ambiguous endpoint orientation"),
        };
        for (j, endpoint) in ends.iter().enumerate() {
            let Kind::Vertex { p, tol } = m.nodes[endpoint.index].kind else {
                bail!("expected polygon vertex")
            };
            let xyz = pose.compose(m.locations[endpoint.location]).position(p);
            let k = (index + (j ^ usize::from(link.side == Side::Reverse))) % n;
            ensure!(
                tol <= 1e-6
                    && norm(sub(xyz, expected[k])) <= 1e-7
                    && norm(sub(xyz, pose.position(points[j]))) <= 1e-7,
                "wire edge {index} disagrees with corner {k} or trim"
            );
            ensure!(
                ids[k]
                    .replace(endpoint.index)
                    .is_none_or(|prior| prior == endpoint.index),
                "split wire corner"
            );
        }
    }
    Ok(())
}
