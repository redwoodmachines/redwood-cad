//! Verify audited edits to a native shell and its driving sketches. Hole
//! translation may move material while preserving both area and volume.
use super::{Pass, count, host, literal, number, object_name, same_state, verify_pass, volume};
use anyhow::{Context, Result, ensure};
use serde_json::Value;
use std::path::Path;

#[derive(Clone, Copy, Debug)]
pub(crate) enum Input<'a> {
    Depth,
    Thickness,
    Sketch { index: usize, kind: &'a str },
}
#[derive(Clone, Copy, Debug)]
pub(crate) struct Change<'a> {
    pub object: &'a str,
    pub input: Input<'a>,
    pub old: f64,
    pub value: f64,
}
impl Change<'_> {
    pub(super) fn field(self) -> &'static str {
        match self.input {
            Input::Depth => "pad_length",
            Input::Thickness => "thickness",
            Input::Sketch { .. } => "constraint",
        }
    }
    fn args(self) -> Result<Vec<String>> {
        object_name(self.object)?;
        ensure!(
            [self.old, self.value].iter().all(|&n| n > 1e-6 && n < 1e5)
                && (self.old - self.value).abs() > 1e-9,
            "invalid native shell edit"
        );
        let flag = match self.input {
            Input::Depth => "--pad-length",
            Input::Thickness => "--thickness",
            Input::Sketch { .. } => "--constraint",
        };
        let mut args = vec![flag.into(), self.object.to_string()];
        if let Input::Sketch { index, kind } = self.input {
            ensure!(
                index < 4096 && matches!(kind, "Distance" | "DistanceX" | "DistanceY" | "Diameter"),
                "unsupported native sketch input"
            );
            args.push(index.to_string());
        }
        args.push(format!("{}mm", self.value));
        Ok(args)
    }
}
pub(crate) fn run(
    runner: &Path,
    source: &[u8],
    terminal: &str,
    edit: Option<Change<'_>>,
) -> Result<(Vec<u8>, Value)> {
    let mut args = vec!["--thickness-profile".to_string()];
    if let Some(change) = edit {
        args.extend(change.args()?);
    }
    let flags: Vec<_> = args.iter().map(String::as_str).collect();
    let (saved, report) = host::run(runner, source, terminal, &flags)?;
    verify_pass(&report, source, &saved, terminal, Pass::Shell(edit))?;
    Ok((saved, report))
}

pub(super) fn inventory(report: &Value, edit: Option<Change<'_>>) -> Result<()> {
    for key in ["archive_before", "saved_archive"] {
        let archive = &report[key];
        let shell = &archive["thickness_profile"];
        ensure!(
            archive.get("drill_profile").is_none()
                && archive.get("variable_object").is_none()
                && shell["feature"].is_string()
                && shell["face"].is_string()
                && shell["base"].is_string()
                && shell["terminal"] == report["exported_object"]
                && number(&shell["thickness_mm"])? > 0.
                && count(&shell["sketches"])? > 0
                && count(&shell["constraints"])? > 0,
            "missing shell preflight"
        );
    }
    let mut expected = report["archive_before"]["thickness_profile"].clone();
    let actual = &report["saved_archive"]["thickness_profile"];
    if let Some(edit) = edit {
        let driver = &expected["driver"];
        ensure!(
            driver["object"] == edit.object && number(&driver["mm"])? == edit.old,
            "unexpected driver"
        );
        match edit.input {
            Input::Depth => ensure!(driver["property"] == "Length", "expected pad depth"),
            Input::Thickness => {
                ensure!(
                    driver["property"] == "Value"
                        && expected["feature"] == edit.object
                        && expected["thickness_mm"] == edit.old,
                    "expected shell thickness"
                );
                expected["thickness_mm"] = edit.value.into();
            }
            Input::Sketch { index, kind } => ensure!(
                driver["index"] == index && driver["kind"] == kind,
                "expected constrained dimension"
            ),
        }
        expected["driver"]["mm"] = edit.value.into();
    } else {
        ensure!(expected.get("driver").is_none(), "unexpected shell edit");
    }
    ensure!(
        same_state(&expected, actual),
        "native shell binding changed"
    );
    Ok(())
}

pub(super) fn response(
    report: &Value,
    edit: Change<'_>,
    before: &Value,
    after: &Value,
) -> Result<()> {
    let event = &report[edit.field()];
    let (v, w) = (volume(before)?, volume(after)?);
    let tol = v.max(w).max(1.) * 1e-7;
    ensure!(
        event["object"] == edit.object
            && event["exported_object"] == report["exported_object"]
            && event["old_mm"] == edit.old
            && event["requested_mm"] == edit.value
            && event["after_mm"] == edit.value
            && event["reopened_mm"] == edit.value
            && (number(&event["before_mm3"])? - v).abs() <= tol
            && (number(&event["after_mm3"])? - w).abs() <= tol,
        "wrong native shell transaction"
    );
    count(&event["recomputed"])?;
    let audit = &report["audit"];
    let name = format!("main/{}", edit.object);
    let initial = &audit["initial"];
    let edited = &audit["edited"];
    ensure!(
        literal(&audit["undo_value"], true)? == edit.old
            && literal(&audit["redo_value"], true)? == edit.value
            && literal(&audit["reopened_value"], true)? == edit.value,
        "failed shell undo or readback"
    );
    let mut depth = initial["pad_lengths_mm"].clone();
    let mut thickness = initial["thickness_mm"].clone();
    let mut sketches = initial["sketches"].clone();
    match edit.input {
        Input::Depth => {
            ensure!(
                event["kind"] == "PartDesign::Pad"
                    && event["type_index"] == 0
                    && depth[&name] == edit.old
                    && (w - v) * (edit.value - edit.old) > 0.,
                "wrong pad response"
            );
            depth[&name] = edit.value.into();
        }
        Input::Thickness => {
            ensure!(
                event["kind"] == "PartDesign::Thickness"
                    && event["property"] == "Value"
                    && thickness[&name] == edit.old
                    && (w - v) * (edit.value - edit.old) > 0.,
                "wrong shell response"
            );
            thickness[&name] = edit.value.into();
        }
        Input::Sketch { index, kind } => {
            let dim = &sketches[&name]["constraints"][index];
            ensure!(
                event["kind"] == kind
                    && event["index"] == index
                    && dim["active"] == true
                    && dim["driving"] == true
                    && dim["kind"] == kind
                    && dim["value"] == edit.old,
                "wrong dimension"
            );
            sketches[&name]["constraints"][index]["value"] = edit.value.into();
            let diff = &event["change"];
            let added = number(&diff["added_mm3"])?;
            let removed = number(&diff["removed_mm3"])?;
            let limit = number(&diff["tolerance_mm3"])?;
            ensure!(
                limit > 0.
                    && limit <= tol
                    && added >= 0.
                    && removed >= 0.
                    && added <= w + tol
                    && removed <= v + tol
                    && added + removed > 10. * tol
                    && (added - removed - (w - v)).abs() <= limit
                    && ((w - v).abs() > tol || (removed > tol && added > tol)),
                "invalid Boolean change in shell material"
            );
        }
    }
    ensure!(
        same_state(&depth, &edited["pad_lengths_mm"])
            && same_state(&thickness, &edited["thickness_mm"])
            && initial["cells"] == edited["cells"],
        "additional shell changes"
    );
    for (id, prior) in sketches.as_object().context("no sketches")? {
        let current = &edited["sketches"][id];
        ensure!(
            same_state(&prior["constraints"], &current["constraints"])
                && current["degrees_of_freedom"] == 0
                && current["fully_constrained"] == true,
            "unrequested constraint change"
        );
    }
    Ok(())
}
