//! Real published sheets with row insertions, both with and without a rule change.
use anyhow::{Context, Result};
use redwood_cad::{interpret, load, model::Document, review};
use std::{env, path::PathBuf};

fn sheet(name: &str) -> Result<Document> {
    let source = PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?)
        .join("corpus")
        .join(name)
        .join("master.FCStd");
    interpret(&source, &load(&source)?, false)
}

#[test]
#[ignore = "requires the collected projects"]
fn alias_moves_remain_visible_independently_of_formula_changes() -> Result<()> {
    let earlier = sheet("lmn-before-touch")?;
    let touch = sheet("lmn-touch")?;
    let latest = sheet("lmn")?;
    let diff = review::diff(&earlier, &touch);
    assert_eq!(diff.relocated_aliases.len(), 30);
    let key = "Spreadsheet.hyperpixel_screen_width";
    let width = diff
        .relocated_aliases
        .iter()
        .find(|v| v.key == key)
        .unwrap();
    assert_eq!(width.before.as_ref().unwrap(), &["B21"]);
    assert_eq!(width.after.as_ref().unwrap(), &["B22"]);
    assert!(diff.expressions.iter().any(|v| v.key == key));

    let diff = review::diff(&touch, &latest);
    assert_eq!(diff.relocated_aliases.len(), 1);
    let tolerance = &diff.relocated_aliases[0];
    assert_eq!(tolerance.key, "Spreadsheet.printer_tolerance");
    assert_eq!(tolerance.before.as_ref().unwrap(), &["B53"]);
    assert_eq!(tolerance.after.as_ref().unwrap(), &["B55"]);
    assert!(!diff.expressions.iter().any(|v| v.key == tolerance.key));
    Ok(())
}
