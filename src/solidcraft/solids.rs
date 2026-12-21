//! Resolve operations against explicitly named bodies. Copies capture the
//! original history at the pattern, before any later world-space operations.
//! Unsupported trees remain driver-only or use the separate enclosure prefix.
mod rectilinear;
mod shell;

use super::{Body, Design, DimExpr as D, Feature, Geometry, dim, enclosures::feature};
use anyhow::{Context, Result, bail, ensure};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

/// SolidCraft 0.68 saves migrated box histories as version 96. On this
/// route body selection must remain explicit and the recorded picks must
/// identify exactly the pattern operations in timeline order. New kernel
/// options are checked here and again when their geometry is lowered.
pub(super) fn check_saved_history(design: &Design, picks: &[u64]) -> Result<()> {
    ensure!(
        eligible(design)
            && design.features.iter().all(|f| {
                f.source["least_face_piece_order"] == true
                    && (f.kind != "fillet" || f.source["overflow"] == "roll_past")
                    && (f.kind != "shell" || f.source["plain_face_names"] == true)
            })
            && design
                .features
                .iter()
                .filter(|f| f.kind == "pattern")
                .map(|f| f.id)
                .eq(picks.iter().copied()),
        "unsupported SolidCraft 96 history, body selection or kernel options"
    );
    Ok(())
}

pub(super) fn eligible(design: &Design) -> bool {
    let ops = &design.features;
    ops.first()
        .is_some_and(|f| f.kind == "box" && f.source["operation"] == "new_body")
        && ops.iter().all(|f| {
            !f.suppressed
                && matches!(
                    f.kind.as_str(),
                    "box" | "fillet" | "shell" | "cylinder" | "pattern"
                )
        })
        && (ops.iter().any(|f| f.kind == "shell")
            || ops
                .iter()
                .all(|f| matches!(f.kind.as_str(), "box" | "pattern")))
}

fn point(raw: &Value, design: &Design) -> Result<[D; 3]> {
    let [x, y, z] = raw.as_array().context("expected XYZ position")?.as_slice() else {
        bail!("expected three coordinates")
    };
    Ok([dim(x, design)?, dim(y, design)?, dim(z, design)?])
}

fn names(v: &Value) -> Result<Vec<&str>> {
    let mut unique = BTreeSet::new();
    let list = v.as_array().context("expected named bodies")?;
    ensure!(list.len() <= 64, "too many named bodies");
    list.iter()
        .map(|v| {
            let name = v.as_str().context("invalid body name")?;
            ensure!(
                !name.trim().is_empty() && name.len() <= 512 && unique.insert(name),
                "ambiguous body name"
            );
            Ok(name)
        })
        .collect()
}

fn single(v: &Value) -> Result<&str> {
    let list = names(v)?;
    ensure!(list.len() == 1, "expected a single body");
    Ok(list[0])
}

#[derive(Clone)]
struct Recipe<'a> {
    stock: &'a Feature,
    fillet: Option<&'a Feature>,
    shell: Option<&'a Feature>,
    tools: Vec<&'a Feature>,
    copy: Option<(usize, [D; 3])>,
}

impl Recipe<'_> {
    fn project(&self, design: &Design) -> Result<Body> {
        match (self.fillet, self.shell) {
            (Some(f), Some(s)) => {
                let mut body = shell::lower(design, self.stock, f, s, &self.tools)?;
                if let Some((split, offset)) = &self.copy {
                    ensure!(
                        *split == self.tools.len(),
                        "unsupported tool on a copied shell"
                    );
                    body.scad = format!(
                        "translate([{}, {}, {}]) {{\n{}\n}}",
                        offset[0].scad, offset[1].scad, offset[2].scad, body.scad
                    );
                    for corner in &mut body.bounds_mm {
                        for i in 0..3 {
                            corner[i] += offset[i].value;
                        }
                    }
                }
                Ok(body)
            }
            (None, None) => match &self.copy {
                Some((split, offset)) => {
                    rectilinear::lower_translated(design, self.stock, &self.tools, *split, offset)
                }
                None => rectilinear::lower(design, self.stock, &self.tools),
            },
            _ => bail!("expected a shell on the rounded stock"),
        }
    }
}

/// Two instances along one principal axis. Keep the spacing expression, even
/// if it also sets the stock size. Never infer copies from matching labels.
fn offset(f: &Feature, design: &Design) -> Result<[D; 3]> {
    let s = &f.source;
    feature(f, &["bodies", "features", "body_names", "pattern"])?;
    let p = &s["pattern"];
    ensure!(
        s["features"].as_array().is_some_and(Vec::is_empty)
            && p.as_object().is_some_and(|m| m.len() == 4)
            && p["type"] == "rectangular"
            && p["count1"] == "2",
        "unsupported body pattern"
    );
    let axis: [f64; 3] = serde_json::from_value(p["dir1"].clone())?;
    ensure!(
        axis.iter().filter(|&&v| v != 0.).count() == 1 && axis.iter().any(|v| v.abs() == 1.),
        "expected an axial pattern"
    );
    let spacing = dim(&p["spacing1"], design)?;
    ensure!(spacing.value > 0., "nonpositive pattern spacing");
    Ok(axis.map(|sign| D {
        value: sign * spacing.value,
        scad: match sign {
            0. => "0".into(),
            1. => spacing.scad.clone(),
            _ => format!("(-({}))", spacing.scad),
        },
    }))
}

pub(super) fn lower(design: &Design) -> Result<Option<Geometry>> {
    if !eligible(design) {
        return Ok(None);
    }
    ensure!(design.features.len() <= 512, "too many solid operations");
    let mut jobs = BTreeMap::<&str, Recipe<'_>>::new();
    let mut order = Vec::new();
    for f in &design.features {
        let s = &f.source;
        match f.kind.as_str() {
            "box" if s["operation"] == "new_body" => {
                feature(
                    f,
                    &[
                        "corner",
                        "length",
                        "width",
                        "height",
                        "operation",
                        "body_names",
                    ],
                )?;
                let name = single(&s["body_names"])?;
                ensure!(!jobs.contains_key(name), "duplicate stock name");
                order.push(name);
                jobs.insert(
                    name,
                    Recipe {
                        stock: f,
                        fillet: None,
                        shell: None,
                        tools: vec![],
                        copy: None,
                    },
                );
            }
            "fillet" | "shell" => {
                let name = s["body"].as_str().context("missing target body")?;
                let job = jobs.get_mut(name).context("unknown shell target")?;
                ensure!(
                    job.tools.is_empty() && job.copy.is_none(),
                    "unsupported rounding order"
                );
                match (f.kind.as_str(), job.fillet.is_some(), job.shell.is_some()) {
                    ("fillet", false, false) => job.fillet = Some(f),
                    ("shell", true, false) => job.shell = Some(f),
                    _ => bail!("unexpected shell operation order"),
                }
            }
            "box" | "cylinder" => {
                if f.kind == "box" {
                    feature(
                        f,
                        &[
                            "corner",
                            "length",
                            "width",
                            "height",
                            "operation",
                            "participants",
                        ],
                    )?;
                } else {
                    feature(
                        f,
                        &[
                            "axis",
                            "base",
                            "radius",
                            "height",
                            "operation",
                            "participants",
                        ],
                    )?;
                }
                let name = single(&s["participants"])?;
                jobs.get_mut(name)
                    .context("unknown tool target")?
                    .tools
                    .push(f);
            }
            "pattern" => {
                let delta = offset(f, design)?;
                let sources = names(&s["bodies"])?;
                let copies = names(&s["body_names"])?;
                ensure!(
                    !sources.is_empty()
                        && sources.len() == copies.len()
                        && sources.iter().all(|k| jobs.contains_key(k))
                        && copies.iter().all(|k| !jobs.contains_key(k)),
                    "ambiguous body pattern"
                );
                for (source, name) in sources.into_iter().zip(copies) {
                    let mut job = jobs[source].clone();
                    ensure!(job.copy.is_none(), "nested body pattern");
                    job.copy = Some((job.tools.len(), delta.clone()));
                    jobs.insert(name, job);
                    order.push(name);
                }
            }
            _ => bail!("unexpected solid operation"),
        }
        ensure!(order.len() <= 64, "too many named bodies");
    }
    let cost: usize = jobs.values().map(|job| 1 + job.tools.len()).sum();
    ensure!(
        cost <= 512,
        "body pattern expansion exceeds operation limit"
    );
    let mut bodies = Vec::new();
    for name in order {
        let mut body = jobs[name]
            .project(design)
            .with_context(|| format!("body {name}"))?;
        body.name = name.to_owned();
        bodies.push(body);
    }
    Ok(Some(Geometry {
        consumed: design.features.len(),
        bodies,
    }))
}

/// Enable body dependencies only after unique, sequential resolution above.
/// A tool consumes the most recent operation on its target. A pattern reads
/// all named sources but changes only the newly produced bodies.
pub(super) fn link_operations(features: &mut [Feature]) {
    let mut latest = BTreeMap::<String, u64>::new();
    for f in features {
        let s = &f.source;
        let names = |key| {
            s[key]
                .as_array()
                .into_iter()
                .flatten()
                .filter_map(Value::as_str)
        };
        let mut links: BTreeSet<_> = f.depends_on.iter().copied().collect();
        for body in names("bodies")
            .chain(names("participants"))
            .chain(s["body"].as_str())
        {
            if let Some(last) = latest.get(body) {
                links.insert(*last);
            }
        }
        for body in names("body_names")
            .chain(names("participants"))
            .chain(s["body"].as_str())
        {
            latest.insert(body.to_owned(), f.id);
        }
        f.depends_on = links.into_iter().collect();
    }
}
