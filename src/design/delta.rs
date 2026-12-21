//! Compare sealed revisions by their declared inputs and member digests.
//! Combining edits is stricter. Both branches must be reproducible from the
//! same base, including all native bytes, attachments and derived members.
use super::{Design, Driver, Edits, MASTER, Member, Options, Target};
use anyhow::{Context, Result, ensure};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

/// A missing side denotes an addition or removal. Unit and authority changes
/// are visible even when the numerical value stays the same.
#[derive(Debug, Serialize)]
pub struct FieldChange<T> {
    pub before: Option<T>,
    pub after: Option<T>,
}

#[derive(Debug, Serialize)]
pub struct RevisionSummary {
    pub revision: String,
    pub parent: Option<String>,
    pub name: String,
    pub format: String,
    pub source_sha256: String,
    pub master_sha256: Option<String>,
    pub options: Options,
    pub features: Vec<String>,
}

impl From<&Design> for RevisionSummary {
    fn from(d: &Design) -> Self {
        let m = d.meta();
        Self {
            revision: d.revision().into(),
            parent: m.parent.clone(),
            name: m.name.clone(),
            format: m.format.clone(),
            source_sha256: m.source_sha256.clone(),
            master_sha256: m.members.get(MASTER).map(|v| v.sha256.clone()),
            options: m.options.clone(),
            features: m.features.clone(),
        }
    }
}

#[derive(Debug, Serialize)]
pub struct Delta {
    pub schema: &'static str,
    pub id: String,
    /// The manifests' immediate parent pointers alone, without replay.
    pub declared_relation: &'static str,
    pub before: RevisionSummary,
    pub after: RevisionSummary,
    pub drivers: BTreeMap<String, FieldChange<Driver>>,
    pub targets: BTreeMap<Target, FieldChange<String>>,
    pub limitations: BTreeMap<String, FieldChange<String>>,
    pub members: BTreeMap<String, FieldChange<Member>>,
}

fn changed<K: Ord + Clone, V: Clone>(
    before: &BTreeMap<K, V>,
    after: &BTreeMap<K, V>,
    equal: impl Fn(&V, &V) -> bool,
) -> BTreeMap<K, FieldChange<V>> {
    let keys: BTreeSet<_> = before.keys().chain(after.keys()).collect();
    keys.into_iter()
        .filter_map(|key| {
            let (old, new) = (before.get(key), after.get(key));
            if let (Some(a), Some(b)) = (old, new)
                && equal(a, b)
            {
                return None;
            }
            Some((
                key.clone(),
                FieldChange {
                    before: old.cloned(),
                    after: new.cloned(),
                },
            ))
        })
        .collect()
}

impl Design {
    /// Independently imported versions of the same design can be compared.
    /// Equal field names here imply neither common ancestry nor geometric fit.
    pub fn delta(&self, next: &Self) -> Result<Delta> {
        let (a, b) = (self.meta(), next.meta());
        ensure!(a.id == b.id, "cannot compare different design IDs");
        let declared_relation = if self.revision() == next.revision() {
            "identical"
        } else if b.parent.as_deref() == Some(self.revision()) {
            "after_is_child"
        } else if a.parent.as_deref() == Some(next.revision()) {
            "before_is_child"
        } else if a.parent.is_some() && a.parent == b.parent {
            "siblings"
        } else {
            "unlinked"
        };
        Ok(Delta {
            schema: "mcad.delta/1",
            id: a.id.clone(),
            declared_relation,
            before: self.into(),
            after: next.into(),
            drivers: changed(&a.drivers, &b.drivers, |x, y| {
                x == y && x.value.to_bits() == y.value.to_bits()
            }),
            targets: changed(&a.targets, &b.targets, PartialEq::eq),
            limitations: changed(&a.limitations, &b.limitations, PartialEq::eq),
            members: changed(&a.members, &b.members, PartialEq::eq),
        })
    }

    fn apply_to_copy(&self, edits: Edits, local: Option<&str>) -> Result<Self> {
        Self {
            header: self.header.clone(),
            files: self.files.clone(),
        }
        .apply(edits, None, local)
    }

    fn verified_edits(&self, branch: &Self, side: &str) -> Result<Edits> {
        if self.files == branch.files {
            return Ok(Edits::new());
        }
        let (base, other) = (self.meta(), branch.meta());
        ensure!(base.id == other.id, "{side} has a different design ID");
        ensure!(
            other.parent.as_deref() == Some(self.revision()),
            "{side} is not a direct child of base {}",
            self.revision()
        );
        ensure!(
            base.drivers.keys().eq(other.drivers.keys()),
            "{side} added or removed inputs"
        );
        let mut edits = Edits::new();
        for (key, old) in &base.drivers {
            let new = &other.drivers[key];
            ensure!(
                new.scope == old.scope && new.unit == old.unit,
                "{side} changed unit or authority for {key}"
            );
            if !base.same_input(old.value, new.value) {
                edits.insert(key.clone(), new.value);
            }
        }
        let local = branch.local_scad()?;
        ensure!(
            !edits.is_empty() || local != self.local_scad()?,
            "{side} changed without a reproducible input or recipient edit"
        );
        let expected = self
            .apply_to_copy(edits.clone(), local)
            .with_context(|| format!("cannot reconstruct {side} from its inputs"))?;
        // This includes design.json. A claimed parent and a valid self-hash
        // alone cannot show that a private edit would survive this operation.
        ensure!(
            expected.files == branch.files,
            "{side} contains changes outside the reproducible driver edits and local recipient code"
        );
        Ok(edits)
    }

    /// Check-in can preserve a complete application-authored save. A merge
    /// of two different saves still requires reproducible literal patches.
    pub(super) fn verify_successor(
        &self,
        child: &Self,
        host: Option<&mut super::NativeHost<'_>>,
    ) -> Result<()> {
        self.replay()?;
        ensure!(
            child.meta().parent.as_deref() == Some(self.revision()),
            "expected a direct successor of the checkout"
        );
        ensure!(
            child.local_scad()? == self.local_scad()?,
            "this checkout has no destination for changed OpenSCAD source, retain the .mcad revision in Git"
        );
        ensure!(
            !self.is_derivative(),
            "isolated working copies cannot replace a project source"
        );
        if self.requires_solver() {
            let rebuilt = self.accept_solved(child.get(super::NATIVE)?.to_vec(), host)?;
            ensure!(
                rebuilt.files == child.files,
                "child differs from verified native save"
            );
            return Ok(());
        }
        ensure!(host.is_none(), "no native solver route for this design");
        if child.meta().source_sha256 != self.meta().source_sha256
            && let Ok(rebuilt) = self.accept_native(child.get(super::NATIVE)?.to_vec())
            && rebuilt.files == child.files
        {
            return Ok(());
        }
        self.verified_edits(child, "check-in")?;
        Ok(())
    }

    /// Each side must equal this base or be one direct, reproducible edit.
    /// Rebuild the union of two compatible edits against this base. Its
    /// revision is the single design parent. Git can record the two heads.
    pub fn reconcile(&self, left: &Self, right: &Self) -> Result<Self> {
        self.replay().context("cannot replay the merge base")?;
        // The recipient owns an opaque source region. Keep the exact bytes
        // if only one side changed it. Never concatenate competing programs.
        let (base_code, a, b) = (self.local_scad()?, left.local_scad()?, right.local_scad()?);
        ensure!(
            a == base_code || b == base_code || a == b,
            "conflicting local OpenSCAD edits"
        );
        let local = if a == base_code { b } else { a };
        let mut edits = self.verified_edits(left, "left")?;
        let mut conflicts = Vec::new();
        for (key, r) in self.verified_edits(right, "right")? {
            // The two signs of zero produce different source literals.
            if let Some(&l) = edits.get(&key)
                && l.to_bits() != r.to_bits()
            {
                let base = &self.meta().drivers[&key];
                conflicts.push(format!(
                    "{key} ({}), base {}, left {l}, right {r}",
                    base.unit, base.value
                ));
            } else {
                edits.insert(key, r);
            }
        }
        ensure!(
            conflicts.is_empty(),
            "conflicting edits to {}",
            conflicts.join(", ")
        );
        let merged = self
            .apply_to_copy(edits, local)
            .context("combined edits failed readback")?;
        if merged.revision() == left.revision() || merged.revision() == right.revision() {
            return Ok(merged);
        }
        for &target in left.meta().targets.keys() {
            if !right.meta().targets.contains_key(&target) {
                continue;
            }
            ensure!(
                merged.meta().targets.contains_key(&target),
                "combined edits invalidate the shared {target:?} route"
            );
            // A declared writer can still reject the union on readback.
            // Probe editable views in memory, respecting default loss gates.
            if matches!(target, Target::Sheet | Target::Freecad | Target::Openscad)
                && let Err(e) = merged.project(target, false, false)
                && left.project(target, false, false).is_ok()
                && right.project(target, false, false).is_ok()
            {
                return Err(e.context(format!("combined edits break {target:?} export")));
            }
        }
        Ok(merged)
    }
}
