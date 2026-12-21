use super::*;
use std::f64::consts::PI;

pub(super) struct Expected {
    pub volume: f64,
    pub area: f64,
    pub bounds: [[f64; 3]; 2],
    pub moments: [f64; 3],
}
impl Expected {
    pub fn center(&self) -> [f64; 3] {
        self.moments.map(|m| m / self.volume)
    }
    pub fn verify(&self, m: &Metrics, c: [f64; 3]) -> Result<()> {
        let same = |a: f64, b: f64| (a - b).abs() < 1e-6_f64.max(b.abs() * 1e-8);
        ensure!(
            same(m.volume_mm3, self.volume)
                && same(m.area_mm2, self.area)
                && m.bounds_mm
                    .iter()
                    .flatten()
                    .zip(self.bounds.iter().flatten())
                    .all(|(&a, &b)| same(a, b))
                && c.into_iter().zip(self.center()).all(|(a, b)| same(a, b)),
            "cached shell differs from dimensions. volume={}, area={}, bounds={:?}, center={c:?}, expected {}, {}, {:?}, {:?}",
            m.volume_mm3,
            m.area_mm2,
            m.bounds_mm,
            self.volume,
            self.area,
            self.bounds,
            self.center()
        );
        Ok(())
    }
}
impl Model {
    /// Material balance by feature. Use solid rather than surface centroids
    /// to detect a tool on the opposite wall or an offset support face.
    pub(super) fn measured(&self, dims: &Edits) -> Result<[Expected; 4]> {
        let w = 2. * self.inner_half[0].get(dims)?;
        let d = 2. * self.inner_half[1].get(dims)?;
        let h = self.height.get(dims)?;
        let t = self.thickness.get(dims)?;
        let s = self.rim_height.get(dims)?;
        ensure!(
            [w, d, h, t, s].iter().all(|&v| v > MARGIN && v < 1e5)
                && dims.values().all(|&v| v > MARGIN && v < 1e5),
            "shell dimension outside supported domain"
        );
        let (a, b) = (w + 2. * t, d + 2. * t);
        let block = Expected {
            volume: w * d * h,
            area: 2. * (w * d + (w + d) * h),
            bounds: [[-w / 2., -d / 2., 0.], [w / 2., d / 2., h]],
            moments: [0., 0., w * d * h * h / 2.],
        };
        let shell = Expected {
            volume: a * b * (h + t) - block.volume,
            area: 2. * (a * b + (a + b) * (h + t) + (w + d) * h),
            bounds: [[-a / 2., -b / 2., -t], [a / 2., b / 2., h]],
            moments: [0., 0., a * b * (h + t) * (h - t) / 2. - block.moments[2]],
        };
        let depth_center = (d + t) / 2.;
        let added = a * t * s;
        let rim = Expected {
            volume: shell.volume + added,
            area: shell.area + 2. * (a + t) * s,
            bounds: [shell.bounds[0], [a / 2., b / 2., h + s]],
            moments: [
                0.,
                added * depth_center,
                shell.moments[2] + added * (h + s / 2.),
            ],
        };
        let mut result = Expected { ..rim };
        let mut previous = Vec::<[f64; 3]>::new();
        ensure!(!self.bores.is_empty(), "no bores to solve");
        for bore in &self.bores {
            let x = bore.center_xz[0].get(dims)?;
            let z = bore.center_xz[1].get(dims)?;
            let r = bore.radius.get(dims)?;
            ensure!(
                r > MARGIN
                    && x.abs() + r + MARGIN < a / 2.
                    && z - r > h + MARGIN
                    && z + r + MARGIN < h + s,
                "bore reaches another support"
            );
            ensure!(
                previous
                    .iter()
                    .all(|&[u, v, q]| (x - u).hypot(z - v) > r + q + MARGIN),
                "overlapping bores"
            );
            previous.push([x, z, r]);
            let removed = PI * r * r * t;
            result.volume -= removed;
            result.area += 2. * PI * r * (t - r);
            for (m, k) in result.moments.iter_mut().zip([x, depth_center, z]) {
                *m -= removed * k;
            }
        }
        Ok([block, shell, rim, result])
    }
}
