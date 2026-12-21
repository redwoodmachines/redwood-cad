//! A straight slot is the convex hull of two equal circles. For a variable
//! width, require semicircular ends, explicit endpoint tangencies and a
//! common radius driver. The connecting sides then keep their lengths.
use super::{Curve, EPS, Item, attr};
use anyhow::{Context, Result, bail, ensure};
use std::f64::consts::PI;

type Point = [f64; 2];

pub(super) struct Member {
    pub curve: Option<Curve>,
    mates: [Option<usize>; 2],
    pub fixed_center: bool,
    pub axial_side: bool,
}

impl Member {
    pub fn new(curve: Option<Curve>) -> Self {
        Self {
            curve,
            mates: [None, None],
            fixed_center: false,
            axial_side: false,
        }
    }
    pub fn radius(&self) -> Option<f64> {
        match self.curve? {
            Curve::Arc { radius, .. } | Curve::Circle { radius, .. } => Some(radius),
            _ => None,
        }
    }
    fn joins(&self) -> Result<[usize; 2]> {
        match self.mates {
            [Some(first), Some(second)] if first != second => Ok([first, second]),
            _ => bail!("incomplete slot tangencies"),
        }
    }
}

/// An axial side tangent to two ends whose aligned centers are held by
/// projections fixes their distances to the side, hence the missing radius.
pub(super) fn implied_equality(geometry: &[Member], i: usize, j: usize) -> Result<bool> {
    let [l, r] = geometry[i].joins()?;
    Ok(geometry[i].fixed_center
        && geometry[j].fixed_center
        && (geometry[l].axial_side || geometry[r].axial_side))
}

/// Validate a tangent endpoint and record the native geometry index on
/// either end. Mere coincidence of solved coordinates is insufficient.
pub(super) fn connect(geometry: &mut [Member], c: Item<'_>) -> Result<()> {
    let parse = |id: &str, pos: &str| -> Result<(usize, usize, Curve, Point)> {
        let i = attr(c, id)?.parse::<usize>()?;
        let curve = geometry
            .get(i)
            .and_then(|e| e.curve)
            .context("unbound tangency")?;
        match attr(c, pos)? {
            "1" => Ok((i, 0, curve, curve.start())),
            "2" => Ok((i, 1, curve, curve.end())),
            _ => bail!("tangency requires endpoints"),
        }
    };
    let (i, a, first, p) = parse("First", "FirstPos")?;
    let (j, b, second, q) = parse("Second", "SecondPos")?;
    ensure!(
        attr(c, "Third")? == "-2000"
            && matches!(
                (first, second),
                (Curve::Line { .. }, Curve::Arc { .. }) | (Curve::Arc { .. }, Curve::Line { .. })
            )
            && libm::hypot(p[0] - q[0], p[1] - q[1]) < EPS
            && geometry[i].mates[a].replace(j).is_none()
            && geometry[j].mates[b].replace(i).is_none(),
        "invalid side-to-cap tangency"
    );
    Ok(())
}

/// The native arc sweeps positively. Its midpoint must point away from the
/// other center along the slot axis. This excludes inward-facing semicircles.
fn outward(arc: Curve, other: Point) -> Result<()> {
    let Curve::Arc {
        center,
        start_rad,
        sweep_rad,
        ..
    } = arc
    else {
        bail!("expected slot arc")
    };
    let (x, y) = (center[0] - other[0], center[1] - other[1]);
    let d = libm::hypot(x, y);
    let (sin, cos) = libm::sincos(start_rad + sweep_rad * 0.5);
    ensure!(
        (sweep_rad - PI).abs() < EPS
            && d > EPS
            && (x / d - cos).abs() < EPS
            && (y / d - sin).abs() < EPS,
        "unsupported slot curvature"
    );
    Ok(())
}

pub(super) fn partner(geometry: &[Member], i: usize) -> Result<usize> {
    let [left, right] = geometry[i].joins()?;
    let ends = |line: usize| -> Result<usize> {
        let [x, y] = geometry[line].joins()?;
        ensure!(x == i || y == i, "inconsistent tangent");
        Ok(if x == i { y } else { x })
    };
    let j = ends(left)?;
    ensure!(j == ends(right)?, "slot has more than two caps");
    let arc = |k: usize| -> Result<(Curve, Point)> {
        let Some(c @ Curve::Arc { center, .. }) = geometry[k].curve else {
            bail!("unbound slot arc")
        };
        Ok((c, center))
    };
    let (a, p) = arc(i)?;
    let (b, q) = arc(j)?;
    outward(a, q)?;
    outward(b, p)?;
    Ok(j)
}
