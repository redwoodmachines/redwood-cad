//! The certified intervals are local descriptions of material beneath the
//! swept cutters. A virtual inner or outer limit is a covering boundary, not
//! a measured edge of the original part. The owner BREP remains authoritative.
use super::*;

impl Pattern {
    /// Local volume loss for a single simultaneous change of the
    /// verified controls. Both stock and cutter profiles are measured in mm.
    /// Straight walls use disk intersections, clipped tips use quadrature.
    /// A rotation inside the verified envelope preserves this volume while
    /// moving the actual holes. Use center and boundary tests as well.
    pub fn material_removed_mm3(
        &self,
        radial_mm: f64,
        orientation_deg: f64,
        nominal_depth_mm: f64,
    ) -> Result<f64> {
        self.validate_edit(radial_mm, orientation_deg, nominal_depth_mm)?;
        let radius = self.diameter_mm * 0.5;
        let tip = nominal_depth_mm + radius / (0.5 * self.point_angle_deg.to_radians()).tan();
        ensure!(
            radius.is_finite() && radius > 0. && tip.is_finite() && tip > nominal_depth_mm,
            "invalid pointed drill"
        );
        ensure!(
            !self.layers.is_empty()
                && self.layers.len() <= 4096
                && !self.pairs.is_empty()
                && self.pairs.len() * 2 == self.centers_mm.len(),
            "missing stock proof"
        );
        let mut last = 0.;
        for layer in &self.layers {
            ensure!(
                layer.z_low.is_finite()
                    && layer.z_high.is_finite()
                    && layer.z_low >= 0.
                    && close(layer.z_low, last)
                    && layer.z_low < layer.z_high
                    && layer.inner_radius_mm.is_finite()
                    && layer.outer_radius_mm.is_finite()
                    && layer.inner_radius_mm >= 0.
                    && layer.outer_radius_mm > layer.inner_radius_mm,
                "invalid stock band"
            );
            last = layer.z_high;
        }
        ensure!(last >= tip, "drill exceeds axial stock proof");
        let mut removed = 0.;
        for pair in &self.pairs {
            let reach = if pair.ordinals == self.radial_pair {
                radial_mm
            } else {
                pair.distance_mm
            };
            ensure!(reach.is_finite() && reach > 0., "invalid radial placement");
            for layer in &self.layers {
                ensure!(
                    !layer.outer_virtual || reach + radius < layer.outer_radius_mm,
                    "outside outer stock coverage"
                );
                ensure!(
                    !layer.inner_virtual
                        || layer.inner_radius_mm == 0.
                        || reach - radius > layer.inner_radius_mm,
                    "inside inner stock coverage"
                );
            }
            // Opposite holes have the same radial coordinate. All profiles
            // in the certified region are concentric or continuous there.
            let one = profile::drill_loss(
                radius,
                reach,
                nominal_depth_mm,
                self.point_angle_deg,
                &self.layers,
            )?;
            ensure!(one.is_finite() && one > 0., "invalid local volume");
            removed += 2. * one;
        }
        ensure!(removed.is_finite() && removed > 0., "invalid total volume");
        Ok(removed)
    }
}

impl Pattern {
    /// Lower bound on the symmetric difference of the two ideal body solids,
    /// in mm³. A radial or angular move can have zero net volume change.
    /// Count only the swept differences in a proven solid entrance slab.
    /// A pure depth edit is deliberately left to the volume check.
    pub fn symmetric_difference_lower_bound_mm3(
        &self,
        radial_mm: f64,
        orientation_deg: f64,
        nominal_depth_mm: f64,
    ) -> Result<f64> {
        self.validate_edit(radial_mm, orientation_deg, nominal_depth_mm)?;
        let radius = self.diameter_mm * 0.5;
        ensure!(radius > 0. && radius.is_finite(), "invalid drill radius");
        let old = self.positions(self.radial_mm, self.orientation_deg)?;
        let new = self.positions(radial_mm, orientation_deg)?;
        ensure!(
            old.len() == new.len() && !old.is_empty(),
            "missing matched drill centers"
        );
        let xy = |a: P, b: P| (a[0] - b[0]).hypot(a[1] - b[1]);
        let mut last = 0.;
        for slab in &self.layers {
            ensure!(
                slab.z_low == last && slab.z_high > last && slab.z_high.is_finite(),
                "invalid stock interval"
            );
            let covers_all = old.iter().chain(&new).all(|&point| {
                let d = xy(point, self.origin);
                point[2] == self.origin[2]
                    && d - radius > slab.inner_radius_mm + EPS
                    && d + radius < slab.outer_radius_mm - EPS
            });
            if !covers_all {
                break;
            }
            last = slab.z_high;
        }
        let height = last.min(self.nominal_depth_mm).min(nominal_depth_mm);
        ensure!(height > EPS, "no complete entrance coverage");
        let mut area = 0.;
        for (i, (&before, &after)) in old.iter().zip(&new).enumerate() {
            // No pair's old or new footprint can share area with any other
            // pair of footprints. This makes the per-center differences additive.
            for j in 0..i {
                for p in [before, after] {
                    for q in [old[j], new[j]] {
                        ensure!(
                            xy(p, q) > 2. * radius + EPS,
                            "overlapping drill differences"
                        );
                    }
                }
            }
            // Equal-disk XOR via the common chord. This form avoids subtracting
            // nearly equal disk areas when the displacement is small.
            let u = (xy(before, after) / (2. * radius)).min(1.);
            area += 4. * radius * radius * (u.asin() + u * ((1. - u) * (1. + u)).max(0.).sqrt());
        }
        let changed = area * height;
        ensure!(changed.is_finite() && changed >= 0., "invalid swept volume");
        // Round inward at the model's coordinate tolerance. Translating either
        // center by at most sqrt(2)*EPS can change the disk area by at most
        // 4*r*sqrt(2)*EPS. The additional factor covers both placements.
        let allowance = (old.len() as f64) * 16. * radius * height * EPS;
        Ok((changed - allowance).max(0.))
    }
}
