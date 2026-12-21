//! A native author may add spreadsheet aliases, move their addresses or change
//! a formula. This is a reviewed publication, separate from merging input values.
use super::{Quantity, Revision, Rule};
use crate::{digest, json, scad};
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, PartialEq, Serialize)]
pub struct Cell {
    pub field: String,
    pub rule: Rule,
    pub value: Quantity,
}

#[derive(Debug, Serialize)]
pub struct Change {
    pub before: Option<Cell>,
    pub after: Cell,
}

#[derive(Debug, Serialize)]
pub struct Plan {
    pub schema: &'static str,
    pub design: String,
    pub document_uid: String,
    pub parent: String,
    pub revision: String,
    pub native_before: String,
    pub native_after: String,
    pub scad_before: String,
    pub scad_after: String,
    pub local_references: BTreeSet<String>,
    pub changes: BTreeMap<String, Change>,
}

#[derive(Debug, Serialize)]
pub struct Preview {
    pub plan_sha256: String,
    pub plan: Plan,
}

fn cells(rev: &Revision) -> Result<BTreeMap<String, Cell>> {
    ensure!(
        rev.program.solid.is_none(),
        "refresh requires two dimension sheets"
    );
    let values = rev.program.check()?.values;
    rev.program
        .rules
        .iter()
        .map(|(key, rule)| {
            let field = rev
                .bindings
                .fields
                .get(key)
                .context("missing cell binding")?;
            Ok((
                key.clone(),
                Cell {
                    field: field.clone(),
                    rule: rule.clone(),
                    value: values[key],
                },
            ))
        })
        .collect()
}

pub(crate) fn preview(
    old: Revision,
    next: Revision,
    parent: String,
    revision: String,
    scad_before: String,
    scad_after: String,
    local: &str,
) -> Result<Preview> {
    let uid = old
        .bindings
        .uid
        .as_deref()
        .context("missing native document UID")?;
    ensure!(
        !uid.trim().is_empty()
            && uid.chars().any(|c| c.is_ascii_hexdigit() && c != '0')
            && next.bindings.uid.as_deref() == Some(uid),
        "expected the same identified native document"
    );
    let local_references: BTreeSet<_> = scad::tokens(local)?
        .into_iter()
        .filter_map(|token| token.strip_prefix("rw_").map(str::to_owned))
        .collect();
    let mut previous = cells(&old)?;
    let mut changes = BTreeMap::new();
    for (key, after) in cells(&next)? {
        let before = previous.remove(&key);
        if let Some(prior) = &before {
            // Stable document, owner, alias, units and writability. An address
            // can move when the author inserts rows in the same spreadsheet.
            ensure!(
                prior.field.rsplit_once('.').map(|x| x.0)
                    == after.field.rsplit_once('.').map(|x| x.0),
                "sheet owner changed for {key}"
            );
            ensure!(
                prior.value.with_value(after.value.value()) == after.value,
                "unit change at {key}"
            );
            ensure!(
                matches!(prior.rule, Rule::Input(_)) == matches!(after.rule, Rule::Input(_)),
                "change in editability at {key}"
            );
            if prior == &after {
                continue;
            }
        } else {
            ensure!(
                !local_references.contains(&key),
                "new alias would capture a local reference to rw_{key}"
            );
        }
        changes.insert(key, Change { before, after });
    }
    ensure!(
        previous.is_empty(),
        "removed or renamed aliases require republication: {:?}",
        previous.keys()
    );
    let plan = Plan {
        schema: "mcad.sheet-refresh/1",
        design: old.program.id,
        document_uid: uid.to_owned(),
        parent,
        revision,
        native_before: old.source_sha256,
        native_after: next.source_sha256.clone(),
        scad_before,
        scad_after,
        local_references,
        changes,
    };
    Ok(Preview {
        plan_sha256: digest(&json(&plan)?),
        plan,
    })
}
