//! A vertical fillet followed by an inward shell open at the top. Along
//! the straight part of either Y wall a cut has a constant XZ section.
//! The corner arcs, floor and other cuts must stay outside that section.
use super::super::{
    Body, Design, DimExpr as D, Feature, dim,
    enclosures::{corners, feature, new_body},
};
use super::point;
use anyhow::{Context, Result, bail, ensure};
use serde_json::{Value, json};
use std::f64::consts::PI;

fn lengths(design: &Design, f: &Feature) -> Result<[D; 3]> {
    let s = &f.source;
    let size = [
        dim(&s["length"], design)?,
        dim(&s["width"], design)?,
        dim(&s["height"], design)?,
    ];
    ensure!(size.iter().all(|v| v.value > 0.), "invalid box dimensions");
    Ok(size)
}

struct Cut {
    lo: [f64; 3],
    hi: [f64; 3],
    area_xz: f64,
    scad: String,
}

impl Cut {
    fn read(design: &Design, tool: &Feature, top: f64) -> Result<Self> {
        let s = &tool.source;
        ensure!(s["operation"] == "cut", "unsupported shell operation");
        match tool.kind.as_str() {
            "box" => {
                let [x, y, z] = point(&s["corner"], design)?;
                let [w, d, h] = lengths(design, tool)?;
                // A notch may extend above the lip. Preserve the full tool in
                // the solid model and clip only the section for measurement.
                let z1 = (z.value + h.value).min(top);
                Ok(Self {
                    lo: [x.value, y.value, z.value],
                    hi: [x.value + w.value, y.value + d.value, z1],
                    area_xz: w.value * (z1 - z.value),
                    scad: format!(
                        concat!(
                            "  let(tx=({}), ty=({}), tz=({}), tw=({}), td=({}), th=({}))\n",
                            "    assert(tw>0 && td>0 && th>0 && tz>bz+bt && tz<bz+bh)\n",
                            "    assert(tx>bx+br && tx+tw<bx+bw-br)\n",
                            "    translate([tx,ty,tz]) cube([tw,td,th]);\n"
                        ),
                        x.scad, y.scad, z.scad, w.scad, d.scad, h.scad
                    ),
                })
            }
            "cylinder" => {
                let axis = s["axis"].as_array().context("missing bore axis")?;
                ensure!(
                    axis.len() == 3
                        && axis[0].as_f64() == Some(0.)
                        && axis[2].as_f64() == Some(0.)
                        && axis[1].as_f64().is_some_and(|v| v.abs() == 1.),
                    "expected a Y-axis bore"
                );
                let [x, mut y, z] = point(&s["base"], design)?;
                let r = dim(&s["radius"], design)?;
                let h = dim(&s["height"], design)?;
                ensure!(h.value > 0. && r.value > 0., "invalid bore dimensions");
                ensure!(z.value + r.value < top, "bore intersects the lip");
                // Normalize a -Y cylinder to the same +Y primitive.
                if axis[1].as_f64() == Some(-1.) {
                    y.value -= h.value;
                    y.scad = format!("(({}) - ({}))", y.scad, h.scad);
                }
                Ok(Self {
                    lo: [x.value - r.value, y.value, z.value - r.value],
                    hi: [x.value + r.value, y.value + h.value, z.value + r.value],
                    area_xz: PI * r.value * r.value,
                    scad: format!(
                        concat!(
                            "  let(tx=({}), ty=({}), tz=({}), tr=({}), td=({}))\n",
                            "    assert(tr>0 && td>0 && tz-tr>bz+bt && tz+tr<bz+bh)\n",
                            "    assert(tx-tr>bx+br && tx+tr<bx+bw-br)\n",
                            "    translate([tx,ty,tz]) rotate([-90,0,0]) cylinder(h=td,r=tr,$fn=256);\n"
                        ),
                        x.scad, y.scad, z.scad, r.scad, h.scad
                    ),
                })
            }
            _ => bail!("unsupported shell cutting tool"),
        }
    }

    fn separate(&self, other: &Self) -> bool {
        (0..3).any(|i| self.hi[i] < other.lo[i] || other.hi[i] < self.lo[i])
    }

    fn overlap_y(&self, lo: f64, hi: f64) -> f64 {
        (self.hi[1].min(hi) - self.lo[1].max(lo)).max(0.)
    }
}

pub(super) fn lower(
    design: &Design,
    stock: &Feature,
    fillet: &Feature,
    shell: &Feature,
    tools: &[&Feature],
) -> Result<Body> {
    let name = new_body(stock)?;
    let s = &shell.source;
    let mut fields = vec!["body", "face_names", "faces", "thickness"];
    if design.format == "solidcraft/96" {
        ensure!(
            s["plain_face_names"] == true,
            "unsupported shell face names"
        );
        fields.push("plain_face_names");
    }
    feature(shell, &fields)?;
    ensure!(
        stock.kind == "box"
            && fillet.kind == "fillet"
            && shell.kind == "shell"
            && fillet.source["body"] == name.as_str()
            && s["body"] == name.as_str()
            && s["face_names"] == json!([format!("F{}:+z", stock.id)]),
        "expected a shell removing the stock top face"
    );
    // Fallback picks are sampled at authoring time. The named face stays
    // authoritative when a driver changes the stock height.
    ensure!(
        s["faces"].as_array().is_some_and(|picks| picks.len() == 1
            && picks[0]
                .as_array()
                .is_some_and(|v| v.len() == 3 && v.iter().all(Value::is_number))),
        "invalid shell face pick"
    );
    let [x, y, z] = point(&stock.source["corner"], design)?;
    let [w, d, h] = lengths(design, stock)?;
    let r = corners(design, stock, fillet, &name, ["+x", "+y", "-x", "-y"])?;
    let t = dim(&s["thickness"], design)?;
    ensure!(
        t.value > 0.
            && t.value < r.value
            && t.value < h.value
            && 2. * r.value < w.value.min(d.value),
        "invalid wall thickness or collapsed rounded section"
    );
    let lo = [x.value, y.value, z.value];
    let hi = [x.value + w.value, y.value + d.value, z.value + h.value];

    // The two rounded rectangles are offsets of the same inner rectangle.
    // Extend the void slightly into free space above the open face.
    let mut scad = format!(
        concat!(
            "let(bx=({}), by=({}), bz=({}), bw=({}), bd=({}), bh=({}), br=({}), bt=({}))\n",
            "assert(bt>0 && br>bt && bh>bt && bw>2*br && bd>2*br)\n",
            "difference() {{\n",
            "  translate([bx+br,by+br,bz]) linear_extrude(height=bh)\n",
            "    offset(r=br,$fn=256) square([bw-2*br,bd-2*br]);\n",
            "  translate([bx+br,by+br,bz+bt]) linear_extrude(height=bh-bt+0.001)\n",
            "    offset(r=br-bt,$fn=256) square([bw-2*br,bd-2*br]);\n"
        ),
        x.scad, y.scad, z.scad, w.scad, d.scad, h.scad, r.scad, t.scad
    );

    // Floor plus wall ring. Factor out t to avoid subtracting two large
    // volumes when the walls are thin compared to the footprint.
    let area = w.value * d.value - (4. - PI) * r.value.powi(2);
    let ring =
        t.value * (2. * (w.value + d.value - 2. * t.value) - (4. - PI) * (2. * r.value - t.value));
    let mut volume_mm3 = area * t.value + ring * (h.value - t.value);
    let mut prior = Vec::new();
    for tool in tools {
        let cut = Cut::read(design, tool, hi[2])?;
        ensure!(
            cut.lo[0] > lo[0] + r.value
                && cut.hi[0] < hi[0] - r.value
                && cut.lo[2] > lo[2] + t.value
                && (0..3).all(|i| cut.lo[i] < cut.hi[i]),
            "cut outside the straight shell wall"
        );
        ensure!(
            prior.iter().all(|p| cut.separate(p)),
            "potentially overlapping shell cuts"
        );
        // Include only the part of the tool in material. A directed cut
        // can cross either wall, both walls, or end inside the wall.
        let depth = cut.overlap_y(lo[1], lo[1] + t.value) + cut.overlap_y(hi[1] - t.value, hi[1]);
        ensure!(depth > 0., "cut misses both shell walls");
        volume_mm3 -= cut.area_xz * depth;
        scad.push_str(&cut.scad);
        prior.push(cut);
    }
    scad.push('}');
    ensure!(
        volume_mm3.is_finite() && volume_mm3 > 0.,
        "invalid shell volume"
    );
    Ok(Body {
        name,
        scad,
        volume_mm3,
        bounds_mm: [lo, hi],
    })
}
