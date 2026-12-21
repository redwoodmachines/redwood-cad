//! Audit one isolated, spreadsheet-driven drill operation. A change in the
//! cutter angle can move material while leaving total volume unchanged.
use super::{Pass, count, host, number, object_name, same_metrics, verify_pass, volume};
use anyhow::{Context, Result, ensure};
use serde_json::Value;
use std::path::Path;

#[derive(Debug, Clone, Copy)]
pub(crate) struct Change<'a> {
    pub owner: &'a str,
    pub address: &'a str,
    pub alias: &'a str,
    pub receiver: &'a str,
    pub property: &'a str,
    pub unit: &'a str,
    pub old: f64,
    pub value: f64,
}

impl Change<'_> {
    fn arguments(&self) -> Result<Vec<String>> {
        object_name(self.owner)?;
        object_name(self.alias)?;
        object_name(self.receiver)?;
        let split = self
            .address
            .bytes()
            .take_while(u8::is_ascii_uppercase)
            .count();
        ensure!(
            (1..=3).contains(&split)
                && (split + 1..=split + 7).contains(&self.address.len())
                && self.address[split..].bytes().all(|c| c.is_ascii_digit())
                && !self.address[split..].starts_with('0'),
            "invalid spreadsheet coordinate"
        );
        let (flag, upper) = match self.unit {
            "mm" => ("--cell", 1e6),
            "deg" => ("--angle-cell", 360.),
            _ => anyhow::bail!("unsupported driver unit"),
        };
        ensure!(
            [self.old, self.value]
                .iter()
                .all(|&v| v > 1e-6 && v < upper)
                && (self.old - self.value).abs() > 1e-9,
            "invalid drill input"
        );
        Ok(vec![
            flag.into(),
            self.owner.into(),
            self.address.into(),
            format!("{}{}", self.value, self.unit),
        ])
    }
}
pub(crate) fn run(
    runner: &Path,
    bytes: &[u8],
    terminal: &str,
    change: Option<Change<'_>>,
) -> Result<(Vec<u8>, Value)> {
    let args = change
        .as_ref()
        .map(Change::arguments)
        .transpose()?
        .unwrap_or_default();
    let mut argv = vec!["--drill-profile"];
    argv.extend(args.iter().map(String::as_str));
    let (saved, report) = host::run_restricted(runner, bytes, terminal, &argv)?;
    verify_pass(&report, bytes, &saved, terminal, Pass::Drill(change))?;
    Ok((saved, report))
}

fn literal(v: &Value, unit: &str) -> Result<f64> {
    let raw = v.as_str().context("absent cell literal")?.trim();
    let text = raw
        .strip_prefix('=')
        .unwrap_or(raw)
        .trim()
        .strip_suffix(unit)
        .context("wrong literal unit")?
        .trim();
    ensure!(
        text.len() <= 64 && text.bytes().all(|b| b.is_ascii_digit() || b == b'.'),
        "unsupported drill cell"
    );
    let number = text.parse::<f64>()?;
    ensure!(number.is_finite(), "non-finite input");
    Ok(number)
}

pub(super) fn inventory(report: &Value, change: Option<Change<'_>>) -> Result<()> {
    let before = &report["archive_before"];
    let after = &report["saved_archive"];
    ensure!(
        before["drill_profile"] == true
            && after["drill_profile"] == true
            && before.get("variable_object").is_none()
            && after.get("variable_object").is_none(),
        "missing scoped spreadsheet preflight"
    );
    let mut expected = before["literal_cells"].clone();
    ensure!(
        expected.as_object().is_some_and(|m| !m.is_empty()),
        "missing literal inventory"
    );
    if let Some(edit) = change {
        let cell = &expected[edit.owner][edit.address];
        ensure!(
            cell["unit"] == edit.unit
                && cell["alias"] == edit.alias
                && number(&cell["value"])? == edit.old,
            "stale drill binding"
        );
        expected[edit.owner][edit.address]["value"] = edit.value.into();
    }
    ensure!(
        expected == after["literal_cells"],
        "unrequested literal, unit or alias change"
    );
    Ok(())
}

fn difference(proof: &Value, before: &Value, after: &Value) -> Result<()> {
    same_metrics(&proof["source"], before)?;
    same_metrics(&proof["result"], after)?;
    let v = volume(before)?;
    let w = volume(after)?;
    let delta = &proof["boolean"];
    let add = number(&delta["added_mm3"])?;
    let remove = number(&delta["removed_mm3"])?;
    let tol = number(&delta["tolerance_mm3"])?;
    let limit = 1e-7 * v.max(1.);
    ensure!(
        tol > 0.
            && tol <= limit
            && add >= 0.
            && remove >= 0.
            && add <= w + tol
            && remove <= v + tol
            && add + remove > limit
            && (add - remove - (w - v)).abs() <= tol,
        "insufficient or unbalanced Boolean material response"
    );
    Ok(())
}

pub(super) fn response(
    report: &Value,
    edit: Change<'_>,
    before: &Value,
    after: &Value,
) -> Result<()> {
    let audit = &report["audit"];
    let source = &audit["initial"];
    let result = &audit["edited"];
    let event = &report["cell"];
    let name = format!("main/{}", edit.owner);
    let key = edit.address;
    ensure!(
        event["object"] == edit.owner
            && event["address"] == key
            && event["unit"] == edit.unit
            && event["alias"] == edit.alias
            && event["receiver"]["object"] == edit.receiver
            && event["receiver"]["property"] == edit.property
            && source["objects"][&name]["type"] == "Spreadsheet::Sheet",
        "wrong live spreadsheet binding"
    );
    count(&event["recomputed"])?;
    for field in [
        &event["old"],
        &source["cells"][&name][key],
        &audit["undo_value"],
    ] {
        ensure!(
            literal(field, edit.unit)? == edit.old,
            "drill original or undo differs"
        );
    }
    for field in [
        &event["requested"],
        &event["after"],
        &event["reopened"],
        &result["cells"][&name][key],
        &audit["redo_value"],
        &audit["reopened_value"],
    ] {
        ensure!(
            literal(field, edit.unit)? == edit.value,
            "drill request or saved readback differs"
        );
    }
    let mut cells = source["cells"].clone();
    cells[&name][key] = result["cells"][&name][key].clone();
    ensure!(
        cells == result["cells"]
            && source["variables"] == result["variables"]
            && source["pad_lengths_mm"] == result["pad_lengths_mm"],
        "an unrelated dimension changed"
    );
    let loaded = &report["on_open"]["objects"][report["exported_object"]
        .as_str()
        .context("missing export terminal")?]["shape"];
    difference(&audit["loaded_edit_difference"], loaded, after)?;
    difference(&audit["edit_difference"], before, after)?;
    let a = &audit["loaded_edit_difference"]["boolean"];
    let b = &audit["edit_difference"]["boolean"];
    for field in ["added_mm3", "removed_mm3"] {
        ensure!(
            (number(&a[field])? - number(&b[field])?).abs() <= number(&b["tolerance_mm3"])?,
            "changed Boolean response after forced rebuild"
        );
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    #[ignore = "Requires MCAD_VARSET_EVIDENCE with real native measurement records"]
    fn reject_unbalanced_or_absent_cut_evidence() -> Result<()> {
        let fixture =
            std::env::var_os("MCAD_VARSET_EVIDENCE").context("missing MCAD_VARSET_EVIDENCE")?;
        let record: Value = serde_json::from_slice(&std::fs::read(
            Path::new(&fixture).join("original/through.json"),
        )?)?;
        let terminal = record["exported_object"].as_str().context("missing body")?;
        let a = &record["after_recompute"]["objects"][terminal]["shape"];
        let b = &record["after_edit"]["objects"][terminal]["shape"];
        let mut proof = record["audit"]["step_comparison"].clone();
        assert!(difference(&proof, b, b).is_err());
        proof["source"] = a.clone();
        proof["result"] = b.clone();
        let lost = volume(a)? - volume(b)?;
        proof["boolean"]["added_mm3"] = lost.into();
        assert!(difference(&proof, a, b).is_err());
        proof["boolean"]["added_mm3"] = 0.0.into();
        proof["boolean"]["removed_mm3"] = (lost + 1.).into();
        assert!(difference(&proof, a, b).is_err());
        proof["boolean"]["removed_mm3"] = lost.into();
        difference(&proof, a, b)?;
        proof["boolean"]["tolerance_mm3"] = (lost + 1.).into();
        assert!(difference(&proof, a, b).is_err());
        Ok(())
    }
}
