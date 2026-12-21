//! Independent section integrals for the two tested edit sequences. The
//! only inputs are source dimensions. These formulas apply while features
//! retain the documented intersections. The CSG evaluator is not used here.
use super::{DEPTH, HEIGHT, HOLE, WIDTH};
use redwood_cad::scad_source::Source;
use std::f64::consts::{PI, TAU};

fn area(n: f64, r: f64) -> f64 {
    0.5 * n * r * r * (TAU / n).sin()
}
fn perimeter(n: f64, r: f64) -> f64 {
    2. * n * r * (PI / n).sin()
}

pub fn bracket(source: &Source) -> (f64, f64) {
    let v = |id: &str| source.bindings[id].value.unwrap();
    let height = v(HEIGHT);
    let outside = v("ScanseToActobotics_bracket_radius_mm");
    let bore = v("group_0_cylinder_2_r");
    let screw = v(HOLE);
    let clearance = v("group_0_cylinder_4_r");
    let mouth = v("group_0_cylinder_5_r1");
    let taper = v("group_0_cylinder_5_h") * (1. - clearance / mouth);
    let depth = v(DEPTH);
    let width = v(WIDTH);
    let length = v("group_0_cable_channel_dimensions_x");
    let half = v("group_0_cable_channel_dimensions_y") / 2.;

    // Clip the 128-sided bore by the positive-X cable slot. Trapezoids
    // integrate the overlap, while the clipped edges give removed skirt.
    let mut overlap = 0.;
    let mut arc = 0.;
    let (mut x, mut y) = (bore, 0.);
    for i in 1..=32 {
        let theta = i as f64 * TAU / 128.;
        let (sx, sy) = (bore * theta.cos(), bore * theta.sin());
        let dy = sy.min(half) - y;
        let next = x + dy * (sx - x) / (sy - y);
        overlap += (x + next) * dy;
        arc += 2. * dy.hypot(next - x);
        x = next;
        y += dy;
        if sy >= half {
            break;
        }
    }
    let low = area(128., bore) + 4. * area(64., screw) + 2. * half * length - overlap;
    let high = width * width + 2. * half * (length - width / 2.);
    let countersink = area(64., 1.) * (height - taper) * clearance.powi(2)
        + area(64., 1.) * taper * (clearance.powi(2) + clearance * mouth + mouth.powi(2)) / 3.;
    let disc = area(256., outside);
    let volume = disc * height - low * (height - depth) - high * depth - 4. * countersink;
    let flat = 2. * (disc - low) - 4. * (area(64., mouth) + area(64., clearance));
    let lower = perimeter(128., bore) - arc + 2. * (half + length - x) + 4. * perimeter(64., screw);
    let upper = 4. * width + 2. * (length - width / 2.);
    let slant = taper.hypot((mouth - clearance) * (PI / 64.).cos());
    let side = perimeter(64., clearance) * (height - taper)
        + (perimeter(64., mouth) + perimeter(64., clearance)) * slant / 2.;
    let surface = flat
        + height * perimeter(256., outside)
        + lower * (height - depth)
        + upper * depth
        + 4. * side;
    (volume, surface)
}

// Each end column overlaps a rounded inner corner. Its excess thickness
// is piecewise linear. Integrate each change in slope against the vent's
// polygonal chord to account for both the extra cut and exposed wall.
fn corner_intersection(distance: f64, radius: f64, corner: f64) -> (f64, f64) {
    let theta = TAU / 100.;
    let (mut slope, mut stretch) = (0., 1.);
    let (mut volume, mut surface) = (0., 0.);
    for i in 0..25 {
        let start = distance + corner * (theta * i as f64).sin();
        if start >= radius {
            break;
        }
        let direction = theta * (i as f64 + 0.5);
        let (s, g) = (direction.tan(), 1. / direction.cos());
        for j in 0..25 {
            let a = theta * j as f64;
            let (right, top) = (radius * a.cos(), radius * a.sin());
            if right <= start {
                break;
            }
            let next = radius * (a + theta).cos();
            let left = next.max(start);
            let dx = right - left;
            let end = top + dx * (radius * (a + theta).sin() - top) / (right - next);
            let (u, v) = (left - start, right - start);
            let moment = dx * ((2. * u + v) * end + (u + 2. * v) * top) / 6.;
            volume += (s - slope) * moment;
            surface += ((s - slope) * dx.hypot(top - end) * (u + v)
                - (g - stretch) * dx * (end + top))
                / 2.;
        }
        slope = s;
        stretch = g;
    }
    (volume, surface)
}

pub fn shelf(source: &Source) -> (f64, f64) {
    let v = |id: &str| source.bindings[id].value.unwrap();
    let (x, y, h) = (
        v("size_x"),
        v("size_y"),
        v("size_z") + v("roundedBox_cylinder_1_h"),
    );
    let (wall, corner) = (v("wallThickness"), v("cornerRadius"));
    let vent = v("ventHoleRadius");
    let pitch = vent + 2. * v("ventHoleSpacing");
    let screw = v("mountingHoleRadius");
    let footprint = x * y - (x - 2. * wall) * (y - 2. * wall);
    let perimeter_sum = 4. * (x + y - 2. * wall - 4. * corner) + 2. * perimeter(100., corner);
    // The border allows 12 columns by 17 rows on both faces.
    let area_removed = 408. * area(100., vent) + 4. * (area(100., screw) + area(100., 3. * screw));
    let skirt =
        408. * perimeter(100., vent) + 4. * (perimeter(100., screw) + perimeter(100., 3. * screw));
    let mut volume = footprint * h - wall * area_removed;
    let mut surface = 2. * (footprint - area_removed) + perimeter_sum * h + wall * skirt;
    for gap in [
        vent + pitch - (wall + corner),
        x - (wall + corner) - (vent + 12. * pitch),
    ] {
        let (removed, added) = corner_intersection(gap, vent, corner);
        // Two walls, two halves of each vent, seventeen rows.
        volume -= 68. * removed;
        surface += 68. * added;
    }
    (volume, surface)
}
