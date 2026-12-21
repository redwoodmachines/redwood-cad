//! A dimension-sheet author may change expressions, add aliases or move rows.
//! Refresh is reviewed separately from ordinary numerical driver edits.
use super::*;
use compiler::refresh::{self, Preview};

impl Design {
    fn sheet_change(&self, upstream: &Path) -> Result<(Self, Preview)> {
        self.replay()?;
        let m = self.meta();
        ensure!(
            m.format == "fcstd" && !self.files.contains_key(MASTER) && self.local_scad()?.is_some(),
            "expected a standalone FreeCAD sheet"
        );
        let old: compiler::Revision = self.decode(PROGRAM)?;
        ensure!(old.program.solid.is_none(), "expected a dimension sheet");
        let name = upstream
            .file_name()
            .and_then(|v| v.to_str())
            .context("missing native filename")?;
        ensure!(
            container::normalize(name)? == "fcstd",
            "expected a FreeCAD input"
        );
        let native = load(upstream)?;
        ensure!(digest(&native) != m.source_sha256, "sheet is unchanged");
        // The stable project filename belongs to the checkout. The candidate
        // can come from another worktree or an externally named download.
        let next = Self::assemble(
            &m.name,
            native,
            None,
            &m.id,
            m.options.clone(),
            Some(self.revision().into()),
            self.complements()?,
        )?
        .inherit(self)?;
        let review = refresh::preview(
            old,
            next.decode(PROGRAM)?,
            self.revision().into(),
            next.revision().into(),
            self.project(Target::Openscad, false, false)?.1.sha256,
            next.project(Target::Openscad, false, false)?.1.sha256,
            self.local_scad()?.context("missing recipient")?,
        )?;
        Ok((next, review))
    }

    pub fn preview_refresh(&self, upstream: &Path) -> Result<Preview> {
        Ok(self.sheet_change(upstream)?.1)
    }

    /// Recalculate the candidate from current inputs. The digest prevents
    /// stale approvals and says nothing about the reviewer's identity.
    pub fn refresh(&self, upstream: &Path, accepted: &str) -> Result<Self> {
        let (next, review) = self.sheet_change(upstream)?;
        ensure!(
            review.plan_sha256 == accepted,
            "sheet review is stale or mismatched"
        );
        next.replay()?;
        Ok(next)
    }
}
