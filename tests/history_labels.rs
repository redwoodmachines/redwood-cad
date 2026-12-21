//! Check byte changes that only modify a STEP product label, using the
//! published exports of the same RepRap-XY spacer.
use anyhow::{Context, Result};
use redwood_cad::{interpret, load, review};
use std::{env, path::PathBuf};

#[test]
#[ignore = "requires the collected projects"]
fn label_changes_are_independent_of_measured_changes() -> Result<()> {
    let root =
        PathBuf::from(env::var_os("REDWOOD_DATA").context("set REDWOOD_DATA")?).join("corpus");
    let read = |rev: &str| {
        let path = root.join(rev).join("step/spacer-7mm.step");
        interpret(&path, &load(&path)?, false)
    };
    let diff = review::diff(&read("reprap")?, &read("reprap-fixed")?);
    assert_ne!(diff.before_sha256, diff.after_sha256);
    assert!(diff.changed_measurements.is_empty());
    assert_eq!(diff.definition_labels.len(), 1);
    assert_eq!(
        diff.definition_labels[0].before.as_deref(),
        Some("Open CASCADE STEP translator 6.6 55")
    );
    assert_eq!(
        diff.definition_labels[0].after.as_deref(),
        Some("Open CASCADE STEP translator 6.6 16")
    );
    Ok(())
}
