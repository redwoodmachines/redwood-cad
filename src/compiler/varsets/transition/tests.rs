use super::*;
use std::{fs, path::PathBuf};

#[test]
#[ignore = "Requires MCAD_VARSET_EVIDENCE with local FreeCAD transactions"]
fn reconcile_sequential_native_edits() -> Result<()> {
    let root = PathBuf::from(
        std::env::var_os("MCAD_VARSET_EVIDENCE").context("set MCAD_VARSET_EVIDENCE")?,
    );
    for name in ["original", "copy"] {
        let dir = root.join(name);
        let read = |key: &str| lift(name, &fs::read(dir.join(format!("{key}.FCStd")))?);
        let mut previous = read("source")?;
        let canonical = read("baseline")?;
        let residuals = baseline(&previous, &canonical)?;
        assert_eq!(residuals.len(), 1);
        let mut prior = Vec::new();
        for key in ["through", "counterbore", "depth"] {
            let saved = read(key)?;
            let proof: Value = serde_json::from_slice(&fs::read(dir.join(format!("{key}.json")))?)?;
            let path = format!(
                "{}.{}",
                proof["variable"]["object"]
                    .as_str()
                    .context("missing variable owner")?,
                proof["variable"]["property"]
                    .as_str()
                    .context("missing variable name")?
            );
            let id = super::super::key(&path)?;
            let requested = proof["variable"]["requested_mm"]
                .as_f64()
                .context("missing native request")?;
            let step = check(&previous, &saved, &canonical, &id, requested, &proof)
                .with_context(|| format!("{name} {key}"))?;
            assert!(step.solver_dof.values().all(|&v| v == 0));
            assert!(!prior.contains(&id));
            prior.push(id.clone());
            let mut swapped = proof.clone();
            swapped["after_edit"]["objects"][&saved.terminal]["shape"]["volume_mm3"] = 1.into();
            assert!(check(&previous, &saved, &canonical, &id, requested, &swapped).is_err());
            let mut hidden_edit = saved.clone();
            hidden_edit.stock[1].points[0][0] += 0.01;
            assert!(check(&previous, &hidden_edit, &canonical, &id, requested, &proof).is_err());
            eprintln!("{name} {key} {}", serde_json::to_string(&step)?);
            previous = saved;
        }
        let failed: Value = serde_json::from_slice(&fs::read(dir.join("clamp.json"))?)?;
        assert_eq!(failed["ok"], false);
    }
    Ok(())
}
