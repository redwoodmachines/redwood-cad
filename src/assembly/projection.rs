//! Emit only verified analytic pad profiles. Matrix products mirror the native
//! Assembly4 equations, including the inverse attached frame. Repeated instances
//! call a single module so one editable dimension changes every occurrence.
use super::*;
use std::fmt::Write as _;

fn matrix(p: Pose, z: Option<String>) -> String {
    let [x, y, z_axis] = [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]].map(|axis| p.rotate(axis));
    let mut rows = String::new();
    for i in 0..3 {
        let t = if i == 2 {
            z.clone().unwrap_or_else(|| p.mm[i].to_string())
        } else {
            p.mm[i].to_string()
        };
        write!(rows, "[{},{},{},{}],", x[i], y[i], z_axis[i], t).unwrap();
    }
    format!("[{rows}[0,0,0,1]]")
}

fn frame(frame: &Frame, report: &Report, inverse: bool) -> Result<String> {
    let mut pose = frame.placement;
    let mut z = None;
    if let Some((key, panel)) = report
        .linked_pads
        .iter()
        .find(|(_, p)| p.file == frame.file)
    {
        // The checked panel has one unrotated top-face coordinate system.
        let top = Pose {
            mm: [0., 0., panel.thickness_mm],
            ..Pose::IDENTITY
        };
        ensure!(pose == top, "panel frame differs from its top face");
        z = Some(format!("{}rw_{key}", if inverse { "-" } else { "" }));
    }
    if inverse {
        pose = pose.inverse();
    }
    Ok(matrix(pose, z))
}

fn header(report: &Report) -> String {
    format!(
        "// MCAD panel assembly {} | lengths in mm\n",
        report.revision
    )
}

pub(super) fn emit(report: &Report) -> Result<String> {
    ensure!(
        !report.linked_pads.is_empty(),
        "no verified single-pad panels to project"
    );
    let mut out = header(report);
    let mut solids = BTreeMap::new();
    for (key, panel) in &report.linked_pads {
        writeln!(out, "rw_{key} = {};", panel.thickness_mm)?;
        for name in &panel.occurrences {
            ensure!(
                solids.insert(name.clone(), key).is_none(),
                "ambiguous occurrence"
            );
        }
    }
    out.push_str(
        "// Only the thickness literals above are writable. Curves are chordal approximations.\n",
    );
    out.push_str(
        "// Omitted link geometry and any scripted hardware stay in the native sources.\n",
    );
    writeln!(
        out,
        "// Includes {} of {} root link instances.",
        solids.len(),
        report.occurrences.len()
    )?;
    let mut required = BTreeSet::new();
    out.push_str("// Set mcad_isolate with OpenSCAD -D to export one occurrence at its assembled pose.\nmcad_isolate = \"\";\n");
    for name in report.occurrences.keys() {
        if solids.contains_key(name) {
            let mut next = Some(name);
            while let Some(k) = next {
                if !required.insert(k) {
                    break;
                }
                next = report.occurrences[k].parent.as_ref();
            }
        } else {
            writeln!(out, "// Omitted {name}")?;
        }
    }
    for (key, panel) in &report.linked_pads {
        let solid = panel.program.solid.as_ref().context("missing panel")?;
        let profile = solid.profile.as_ref().context("missing profile")?;
        let module = profile.openscad(key);
        let body = module
            .strip_prefix("module rw_part()")
            .context("unrecognized profile projection")?;
        write!(out, "module mcad_panel_{key}(){body}")?;
    }
    for name in order(&report.occurrences)? {
        if !required.contains(&name) {
            continue;
        }
        let n = &report.occurrences[&name];
        let offset_z = n
            .driven_z
            .as_ref()
            .filter(|d| report.linked_pads.contains_key(&d.alias))
            .map(|d| format!("rw_{}", d.alias));
        let from = frame(&n.from, report, false)?;
        let offset = matrix(n.offset, offset_z);
        let to = frame(&n.to, report, true)?;
        write!(out, "mcad_pose_{name} = ")?;
        if let Some(p) = &n.parent {
            write!(out, "mcad_pose_{p} * ")?;
        }
        writeln!(out, "{from} * {offset} * {to};")?;
        if let Some(alias) = solids.get(&name) {
            writeln!(
                out,
                "if (mcad_isolate == \"\" || mcad_isolate == \"{name}\") multmatrix(mcad_pose_{name}) mcad_panel_{alias}();"
            )?;
        }
    }
    Ok(out)
}

pub(super) fn read(before: &Report, text: &str) -> Result<Edits> {
    let base = emit(before)?;
    let mut changed = text
        .strip_prefix(&header(before))
        .context("wrong or stale panel revision")?;
    let mut original = &base[header(before).len()..];
    let mut edits = Edits::new();
    for key in before.linked_pads.keys() {
        let (line, rest) = changed
            .split_once('\n')
            .context("missing assembly driver")?;
        changed = rest;
        original = original
            .split_once('\n')
            .context("missing driver definition")?
            .1;
        let value = line
            .strip_prefix(&format!("rw_{key} = "))
            .and_then(|a| a.strip_suffix(';'))
            .context("altered panel binding")?;
        ensure!(
            value
                .bytes()
                .all(|b| b.is_ascii_digit() || matches!(b, b'e' | b'E' | b'.' | b'-' | b'+')),
            "expected numeric literal"
        );
        let mm = value.parse::<f64>()?;
        ensure!(mm.is_finite() && mm > 0., "invalid panel thickness");
        if mm != before.linked_pads[key].thickness_mm {
            edits.insert(format!("master.{key}"), mm);
        }
    }
    ensure!(changed == original, "protected assembly structure changed");
    Ok(edits)
}
