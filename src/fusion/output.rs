//! Checked target for one Fusion sketch sweep. The only editable text is the
//! positive depth literal. Every other byte is part of the checked template.
use super::*;
use crate::{digest, json};
use std::fmt::Write as _;

fn contour(out: &mut String, path: &Contour) -> Result<()> {
    match path {
        Contour::Polygon { vertices_mm } => {
            writeln!(
                out,
                "      polygon(points = {});",
                serde_json::to_string(vertices_mm)?
            )?;
        }
        Contour::Circle {
            center_mm: [x, y],
            radius_mm: r,
        } => {
            writeln!(
                out,
                "      translate([{x}, {y}]) circle(r = {r}, $fn = 256);"
            )?;
        }
    }
    Ok(())
}

fn template(history: &History, feature: &str) -> Result<(String, String)> {
    let e = history.extrusion(feature)?;
    let f = &history.features[history.index(feature)?];
    let scope = match e.source_intent {
        Intent::NewBody => "Isolated new-body sweep",
        Intent::JoinTool => "Join tool only, recipient body excluded",
        Intent::CutTool => "Cut tool only, recipient body excluded",
    };
    let rev = digest(&json(&(history.source_sha256.as_str(), &f.id, e))?);
    let prefix = format!(
        "// Redwood Fusion {rev} | mm\n// {scope}. Solved profile and frame stay fixed.\nrw_{} = ",
        e.driver
    );
    let mut tail = String::from(";\nmultmatrix(m = [\n");
    let frame = &e.frame;
    let sign = if e.reversed { -1. } else { 1. };
    for i in 0..3 {
        writeln!(
            tail,
            "  [{}, {}, {}, {}],",
            frame.x_axis[i],
            frame.y_axis[i],
            sign * frame.normal[i],
            frame.origin_mm[i]
        )?;
    }
    writeln!(
        tail,
        "  [0, 0, 0, 1]\n]) linear_extrude(height = rw_{}, convexity = 10) union() {{",
        e.driver
    )?;
    for region in &e.regions {
        tail.push_str("    difference() {\n");
        contour(&mut tail, &region.outer)?;
        for hole in &region.holes {
            contour(&mut tail, hole)?;
        }
        tail.push_str("    }\n");
    }
    tail.push_str("}\n");
    Ok((prefix, tail))
}

pub fn openscad(history: &History, feature: &str) -> Result<String> {
    let (prefix, tail) = template(history, feature)?;
    Ok(format!(
        "{prefix}{}{tail}",
        history.extrusion(feature)?.depth_mm
    ))
}

impl History {
    /// Read one edited portable depth. An upstream/source change or any other
    /// edit to the projection makes a different template and is rejected.
    pub fn read_edit(&self, feature: &str, text: &str) -> Result<Self> {
        let (prefix, tail) = template(self, feature)?;
        let literal = text
            .strip_prefix(&prefix)
            .and_then(|s| s.strip_suffix(&tail))
            .context("edited profile or stale Fusion projection")?;
        ensure!(
            literal.len() <= 64
                && literal
                    .bytes()
                    .all(|b| b.is_ascii_digit() || matches!(b, b'.' | b'e' | b'E' | b'+' | b'-')),
            "expected a numeric depth literal"
        );
        let mut next = self.clone();
        next.set_depth(feature, literal.parse()?)?;
        Ok(next)
    }
}
