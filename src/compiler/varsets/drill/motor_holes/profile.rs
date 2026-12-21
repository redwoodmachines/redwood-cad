//! Independent volume check for a pointed drill in proven concentric stock.
//! Each layer is certified over the local cutter disk. A virtual wall bounds
//! that neighborhood and must never clip the cutter.
use super::AxialLayer;
use anyhow::{Result, ensure};
use std::f64::consts::PI;

/// Intersection area of a drill disk and a coaxial stock disk offset by d.
/// Split into two circular segments at the common chord.
fn overlap(r: f64, stock: f64, d: f64) -> f64 {
    if d >= r + stock || r <= 0. || stock <= 0. {
        return 0.;
    }
    let limit = PI * r.min(stock).powi(2);
    if d <= (r - stock).abs() {
        return limit;
    }
    let x = ((d - stock) * (d + stock) + r * r) / (2. * d);
    let y = ((r - x) * (r + x)).max(0.).sqrt();
    let segment = |radius: f64, axis: f64| {
        // For a tiny cap use a series for theta - sin(2*theta)/2.
        let t = y.atan2(axis);
        let segment_factor = if t < 0.02 {
            let q = t * t;
            t * q * (2. / 3. + q * (-2. / 15. + q * (4. / 315. - 2. * q / 2835.)))
        } else {
            t - 0.5 * (2. * t).sin()
        };
        radius.powi(2) * segment_factor
    };
    (segment(r, x) + segment(stock, d - x)).clamp(0., limit)
}

/// Return removed volume in mm³. Depth is the straight cylindrical length.
/// Layer heights use the entrance as zero and increase along the tool axis.
pub fn drill_loss(
    radius: f64,
    center_radius: f64,
    depth: f64,
    included_angle_deg: f64,
    layers: &[AxialLayer],
) -> Result<f64> {
    ensure!(
        (1..=8192).contains(&layers.len())
            && (1e-6..=1e5).contains(&radius)
            && (0.0..=1e5).contains(&center_radius)
            && (1e-6..=1e5).contains(&depth)
            && (0.0..180.).contains(&included_angle_deg),
        "invalid drill dimensions or layer count"
    );
    let slope = (0.5 * included_angle_deg).to_radians().tan();
    let apex = depth + radius / slope;
    ensure!(depth < apex && apex <= 1e5, "invalid conical tip");
    let mut previous = f64::NEG_INFINITY;
    let mut volume = 0.;
    let mut total_slices = 0usize;
    for layer in layers {
        let (inner, outer) = (layer.inner_radius_mm, layer.outer_radius_mm);
        let (lo, hi) = (layer.z_low, layer.z_high);
        ensure!(
            0. <= inner
                && inner < outer
                && outer <= 1e5
                && -1e5 <= lo
                && lo < hi
                && hi <= 1e5
                && previous <= lo,
            "invalid or overlapping stock layers"
        );
        previous = hi;
        let lo = lo.max(0.);
        let hi = hi.min(apex);
        if lo >= hi {
            continue;
        }
        let cutter = |z: f64| (radius - (z - depth).max(0.) * slope).max(0.);
        let reach = cutter(lo);
        ensure!(
            (!layer.inner_virtual || inner <= (center_radius - reach).max(0.))
                && (!layer.outer_virtual || center_radius + reach <= outer),
            "drill outside certified stock neighborhood"
        );
        let area = |r: f64| {
            (overlap(r, outer, center_radius) - overlap(r, inner, center_radius))
                .clamp(0., PI * r.powi(2))
        };
        volume += (hi.min(depth) - lo).max(0.) * area(radius);
        let lo = lo.max(depth);
        if lo >= hi {
            continue;
        }
        let (a, b) = (cutter(lo), cutter(hi));
        if center_radius >= outer + a || center_radius + a <= inner {
            continue;
        }
        if center_radius + a <= outer && inner <= (center_radius - a).max(0.) {
            volume += PI * (hi - lo) * (a * a + a * b + b * b) / 3.;
            continue;
        }
        // The cutter disks nest as depth increases. Their intersection with
        // a fixed annulus has monotone area. Midpoint integration therefore
        // has absolute discretization error at most
        // (hi-lo) * (area(a)-area(b)) / (2*n), apart from floating point.
        let n = (((hi - lo) / (apex - depth) * 8192.).ceil() as usize).max(1);
        total_slices += n;
        ensure!(
            total_slices <= 16_384,
            "excessive clipped drill integration"
        );
        let step = (hi - lo) / n as f64;
        volume += step
            * (0..n)
                .map(|i| area(cutter(lo + (i as f64 + 0.5) * step)))
                .sum::<f64>();
    }
    let limit = PI * radius.powi(2) * (depth + (apex - depth) / 3.);
    ensure!(
        volume.is_finite() && volume > 0. && volume <= limit * (1. + 1e-10),
        "drill removes no material or exceeds its full volume"
    );
    Ok(volume)
}
