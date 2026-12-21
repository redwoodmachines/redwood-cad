//! Preserve occurrence transforms, then re-apply the terminal drill cutters
//! to measured pre-drill stock. Generated values are numbers and fixed tokens
//! only. No source label, formula, path or attachment is emitted as code.
use super::{Program, bind, key};
use anyhow::{Result, ensure};
use std::fmt::Write as _;

impl Program {
    pub fn openscad(&self) -> Result<String> {
        let p = &self.pattern;
        ensure!(
            self.working_sha256.len() == 64
                && self.working_sha256.bytes().all(|b| b.is_ascii_hexdigit())
                && bind(p)? == self.bindings
                && self.bindings.keys().eq(self.drivers.keys())
                && p.axis == [0., 0., 1.]
                && p.origin.iter().all(|x| x.is_finite())
                && p.diameter_mm > 0.
                && p.diameter_mm < 1e6
                && p.apex_depth_mm > p.nominal_depth_mm
                && p.apex_depth_mm < 1e6
                && p.angle_margin_deg > 0.
                && p.depth_margin_mm > 0.
                && p.pairs.len() * 2 == p.centers_mm.len()
                && !p.pairs.is_empty()
                && self.terminal == p.body
                && self.stock.iter().filter(|v| v.object == p.body).count() == 1,
            "unsupported or ambiguous drill projection"
        );
        let radial_value = p
            .radial
            .as_ref()
            .map(|d| -> Result<f64> { Ok(self.drivers[&key(d)?].value) })
            .transpose()?
            .unwrap_or(p.radial_mm);
        p.validate_edit(
            radial_value,
            self.drivers[&key(&p.angle)?].value,
            self.drivers[&key(&p.depth)?].value,
        )?;
        let mut out = format!(
            "// MCAD terminal drill {} | millimetres and degrees\n",
            self.working_sha256
        );
        for (name, q) in &self.drivers {
            let b = &self.bindings[name];
            ensure!(
                q.value.is_finite() && q.unit == b.unit && q.value > 0.,
                "invalid receiver quantity"
            );
            writeln!(out, "rw_{name} = {};", q.value)?;
        }
        let angle = format!("rw_{}", key(&p.angle)?);
        let depth = format!("rw_{}", key(&p.depth)?);
        let radial = if let Some(driver) = &p.radial {
            ensure!(p.radial_margin_mm > 0., "no radial clearance");
            format!("rw_{}", key(driver)?)
        } else {
            p.radial_mm.to_string()
        };
        writeln!(
            out,
            "// The preceding inputs control a mechanical working copy. Drawing sheets remain frozen."
        )?;
        writeln!(
            out,
            "assert(abs({depth} - {}) <= {} + 1e-12);",
            p.nominal_depth_mm, p.depth_margin_mm
        )?;
        let shifted = format!(
            "abs({angle} - {}) / {}",
            p.orientation_deg, p.angle_margin_deg
        );
        if p.radial.is_some() {
            writeln!(
                out,
                "assert({shifted} + abs({radial} - {}) / {} <= 1 + 1e-12);",
                p.radial_mm, p.radial_margin_mm
            )?;
        } else {
            writeln!(out, "assert({shifted} <= 1 + 1e-12);")?;
        }
        writeln!(out, "module mcad_drill(r, a) {{")?;
        writeln!(
            out,
            "  for (k = [-1, 1]) translate([k*r*cos(a), -k*r*sin(a), 0]) {{"
        )?;
        writeln!(
            out,
            "    translate([0,0,-0.002]) cylinder(h={depth}+0.002, d={}, $fn=256);",
            p.diameter_mm
        )?;
        writeln!(
            out,
            "    translate([0,0,{depth}]) cylinder(h={}, d1={}, d2=0, $fn=256);",
            p.apex_depth_mm - p.nominal_depth_mm,
            p.diameter_mm
        )?;
        writeln!(out, "  }}\n}}")?;
        for (index, body) in self.stock.iter().enumerate() {
            let m = &body.mesh;
            ensure!(
                body.transform
                    .iter()
                    .flatten()
                    .chain(m.points.iter().flatten())
                    .all(|x| x.is_finite())
                    && !m.faces.is_empty()
                    && m.faces.iter().flatten().all(|&i| i < m.points.len()),
                "invalid stock occurrence"
            );
            let transform = serde_json::to_string(&body.transform)?;
            let pts = serde_json::to_string(&m.points)?;
            let tris: Vec<_> = m.faces.iter().map(|&[a, b, c]| [a, c, b]).collect();
            let poly = format!(
                "polyhedron(points={pts}, faces={}, convexity=24);",
                serde_json::to_string(&tris)?
            );
            writeln!(
                out,
                "module mcad_part_{index}() {{\n  multmatrix(m=concat({transform},[[0,0,0,1]])) {{"
            )?;
            if body.object == p.body {
                writeln!(out, "    difference() {{\n      {poly}")?;
                writeln!(
                    out,
                    "      translate({}) {{",
                    serde_json::to_string(&p.origin)?
                )?;
                for pair in &p.pairs {
                    ensure!(
                        pair.distance_mm > 0. && pair.distance_mm < 1e6,
                        "invalid station"
                    );
                    let distance = if pair.ordinals == p.radial_pair {
                        radial.clone()
                    } else {
                        pair.distance_mm.to_string()
                    };
                    writeln!(
                        out,
                        "        mcad_drill({distance}, {angle} + ({}));",
                        i32::from(pair.quarter_turns) * 90
                    )?;
                }
                writeln!(out, "      }}\n    }}")?;
            } else {
                writeln!(out, "    {poly}")?;
            }
            writeln!(out, "  }}\n}}")?;
        }
        writeln!(
            out,
            "// Frozen occurrences appear in preview only. Rendering exports the drilled part alone."
        )?;
        for (index, body) in self.stock.iter().enumerate() {
            let preview = if body.object == self.terminal {
                ""
            } else {
                "%"
            };
            writeln!(out, "{preview}mcad_part_{index}();")?;
        }
        ensure!(
            out.len() <= 256 << 20,
            "drill view exceeds rendering budget"
        );
        Ok(out)
    }
}
