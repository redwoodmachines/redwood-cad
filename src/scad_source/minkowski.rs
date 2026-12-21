//! An axis-aligned box swept by a straight polygonal cylinder. The section is
//! the union of two strips and four translated copies of the polygon when the
//! polygon has vertices on all four coordinate axes. Z intervals add directly.
use super::{Dim, Node, syntax::Domain};
use anyhow::{Result, bail, ensure};

pub(super) fn rounded_box(
    children: &[Node],
    mut sum: impl FnMut(&[(f64, &Dim)]) -> Result<Dim>,
) -> Result<Node> {
    let (block, round) = match children {
        [a @ Node::Cube { .. }, b] | [b, a @ Node::Cube { .. }] => (a, b),
        _ => bail!("Minkowski sum requires one box and one cylinder"),
    };
    let Node::Cube { size, center } = block else {
        unreachable!()
    };
    let Node::Cylinder {
        height,
        bottom_radius: r,
        top_radius,
        center: disk_center,
        facets,
    } = round
    else {
        bail!("Minkowski sum requires an untransformed polygonal cylinder")
    };
    ensure!(
        facets.is_multiple_of(4) && r == top_radius,
        "Minkowski sweep needs a straight polygon with cardinal vertices"
    );
    let [x, y, z] = size;
    let h = sum(&[(1., z), (1., height)])?;
    let across = sum(&[(1., x), (2., r)])?;
    let along = sum(&[(1., y), (2., r)])?;
    ensure!(
        [&across, &along, &h]
            .into_iter()
            .all(|d| Domain::Positive.permits(d.value)),
        "Minkowski extent outside domain"
    );
    let half = if *center { -0.5 } else { 0. };
    let disk = if *disk_center { -0.5 } else { 0. };
    let floor = sum(&[(half, z), (disk, height)])?;
    let place = |u: Dim, v: Dim, child| Node::Translate {
        offset: [u, v, floor.clone()],
        child: Box::new(child),
    };
    let slab = |w, l| Node::Cube {
        size: [w, l, h.clone()],
        center: false,
    };
    let x0 = sum(&[(half, x)])?;
    let y0 = sum(&[(half, y)])?;
    let mut parts = vec![
        place(
            sum(&[(half, x), (-1., r)])?,
            y0.clone(),
            slab(across, y.clone()),
        ),
        place(
            x0.clone(),
            sum(&[(half, y), (-1., r)])?,
            slab(x.clone(), along),
        ),
    ];
    for u in [x0, sum(&[(half + 1., x)])?] {
        for v in [y0.clone(), sum(&[(half + 1., y)])?] {
            parts.push(place(
                u.clone(),
                v,
                Node::Cylinder {
                    height: h.clone(),
                    bottom_radius: r.clone(),
                    top_radius: r.clone(),
                    center: false,
                    facets: *facets,
                },
            ));
        }
    }
    Ok(Node::Union(parts))
}
