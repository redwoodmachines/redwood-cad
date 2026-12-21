//! Radius drivers are useful only where the rest of the profile stays fixed.
//! Resolve equality classes by native geometry indices. Equal floating point
//! radii alone do not prove that two holes share a constraint.
mod slots;
use super::{Curve, EPS, Item, Profile, attr, field, identifier, profile, value};
use anyhow::{Context, Result, bail, ensure};
use slots::Member;
use std::{
    collections::{BTreeMap, BTreeSet},
    fmt::Write,
};

fn list<'a>(parent: Item<'a>, name: &str) -> Result<Vec<Item<'a>>> {
    let items: Vec<_> = parent
        .children()
        .filter(roxmltree::Node::is_element)
        .collect();
    ensure!(
        attr(parent, "count")?.parse::<usize>()? == items.len()
            && items.iter().all(|n| n.has_tag_name(name)),
        "malformed {name} list"
    );
    Ok(items)
}

/// The only permitted motion is a change of radius. A center may follow the
/// center of a projected circle on a preceding pocket, never its perimeter.
fn fixed_centers(
    c: Item<'_>,
    mutable_external: bool,
    external_count: i32,
    geometry: &mut [Member],
) -> Result<()> {
    let f = attr(c, "First")?.parse::<i32>()?;
    let s = attr(c, "Second")?.parse::<i32>()?;
    let t = attr(c, "Third")?.parse::<i32>()?;
    let fp = attr(c, "FirstPos")?;
    let sp = attr(c, "SecondPos")?;
    let is_point = |id: i32, pos: &str| {
        if id < 0 {
            return (id == -1 && pos == "1")
                || (-2 - external_count..=-3).contains(&id)
                    && (pos == "3" || (!mutable_external && matches!(pos, "1" | "2")));
        }
        geometry.get(id as usize).is_some_and(|e| match e.curve {
            None => matches!(pos, "1" | "2"),
            Some(Curve::Line { .. }) => false,
            _ => pos == "3",
        })
    };
    let known = match attr(c, "Type")? {
        // Coincident, horizontal and vertical distance between centers or
        // to a fixed edge endpoint before any radius changes.
        "1" | "7" | "8" => is_point(f, fp) && is_point(s, sp) && t == -2000,
        "2" | "3" => {
            fp == "0"
                && s == -2000
                && t == -2000
                && geometry
                    .get(f as usize)
                    .is_some_and(|e| e.radius().is_none())
        }
        // Point on an axis and symmetric centers about an axis.
        "13" => {
            is_point(f, fp)
                && sp == "0"
                && (matches!(s, -1 | -2)
                    || geometry.get(s as usize).is_some_and(|e| e.curve.is_none()))
                && t == -2000
        }
        "14" => is_point(f, fp) && is_point(s, sp) && matches!(t, -1 | -2),
        _ => false,
    };
    ensure!(known, "radius may drive a sketch center or tangent");
    match attr(c, "Type")? {
        "1" if fp == "3" && sp == "3" => {
            for (id, other) in [(f, s), (s, f)] {
                if id >= 0 && other <= -3 {
                    geometry[id as usize].fixed_center = true;
                }
            }
        }
        kind @ ("2" | "3") => {
            let line = &mut geometry[f as usize];
            if let Some(Curve::Line { start, end }) = line.curve {
                let axis = usize::from(kind == "2");
                ensure!((start[axis] - end[axis]).abs() < EPS, "skewed slot side");
                line.axial_side = true;
            }
        }
        _ => (),
    }
    Ok(())
}

pub(super) fn tools(
    sketch: Item<'_>,
    sections: &[Profile],
    drivers: &BTreeMap<String, f64>,
    used: &mut BTreeSet<String>,
    mutable_external: bool,
) -> Result<String> {
    let exprs = list(
        field(sketch, "ExpressionEngine", "ExpressionEngine")?,
        "Expression",
    )?;
    let mut paths = BTreeMap::new();
    for e in exprs {
        let index = attr(e, "path")?
            .strip_prefix("Constraints[")
            .and_then(|s| s.strip_suffix(']'))
            .context("not a radius path")?
            .parse::<usize>()?;
        let alias = attr(e, "expression")?
            .strip_prefix("Spreadsheet.")
            .filter(|s| identifier(s))
            .context("expected direct sheet alias")?;
        let key = format!("Spreadsheet_{alias}");
        ensure!(paths.insert(index, key).is_none(), "duplicate radius path");
    }
    let geo = list(field(sketch, "Geometry", "GeometryList")?, "Geometry")?;
    ensure!(
        sections.iter().all(|s| s.holes.is_empty()),
        "nested dynamic contours"
    );
    let mut geometry = vec![];
    for g in geo {
        let curve = profile::geometry(g)?;
        ensure!(
            curve.is_some() || attr(g, "type")? == "Part::GeomLineSegment",
            "unsupported radius guide"
        );
        geometry.push(Member::new(curve));
    }
    let cons = list(field(sketch, "Constraints", "ConstraintList")?, "Constrain")?;
    // FreeCAD stores the two sketch axes at -1 and -2, then external
    // geometry from -3 downward. -2000 denotes an absent argument.
    let external_count =
        attr(field(sketch, "ExternalGeometry", "LinkSubList")?, "count")?.parse::<i32>()?;
    ensure!(
        (0..1998).contains(&external_count),
        "invalid projection count"
    );
    let mut edges = vec![vec![]; geometry.len()];
    let mut seeds = vec![];
    for (i, c) in cons.into_iter().enumerate() {
        ensure!(
            attr(c, "IsActive")? == "1" && attr(c, "IsDriving")? == "1",
            "inactive radius relationship"
        );
        let index = |key: &str| -> Result<usize> {
            let n = attr(c, key)?.parse::<usize>()?;
            ensure!(n < geometry.len(), "missing radius geometry");
            Ok(n)
        };
        match attr(c, "Type")? {
            "5" => slots::connect(&mut geometry, c)?,
            "11" | "12" => {
                ensure!(
                    attr(c, "FirstPos")? == "0"
                        && attr(c, "SecondPos")? == "0"
                        && attr(c, "Third")? == "-2000",
                    "non-circular equality or radius"
                );
                let a = index("First")?;
                if attr(c, "Type")? == "12" {
                    let b = index("Second")?;
                    if geometry[a].radius().is_none() && geometry[b].radius().is_none() {
                        // Both fixed guides or tangent sides. Their lengths
                        // depend on center distances, not the slot radius.
                        continue;
                    }
                    edges[a].push(b);
                    edges[b].push(a);
                } else {
                    let key = paths.remove(&i).context("unbound radius")?;
                    let driver = drivers
                        .get(&key)
                        .with_context(|| format!("missing {key}"))?;
                    ensure!(
                        attr(c, "Second")? == "-2000" && (value(c, "Value")? - driver).abs() < EPS,
                        "stale radius constraint"
                    );
                    seeds.push((a, key));
                }
            }
            _ => fixed_centers(c, mutable_external, external_count, &mut geometry)?,
        }
    }
    ensure!(paths.is_empty(), "unsupported sheet expression");
    for (i, member) in geometry.iter().enumerate() {
        if matches!(member.curve, Some(Curve::Arc { .. })) {
            let j = slots::partner(&geometry, i)?;
            if j > i && slots::implied_equality(&geometry, i, j)? {
                edges[i].push(j);
                edges[j].push(i);
            }
        }
    }
    let mut keys = vec![None; geometry.len()];
    for (start, key) in &seeds {
        ensure!(keys[*start].is_none(), "conflicting radius constraints");
        let mut stack = vec![*start];
        while let Some(index) = stack.pop() {
            if keys[index].is_some() {
                continue;
            }
            ensure!(
                (geometry[index]
                    .radius()
                    .context("radius on non-circular curve")?
                    - drivers[key])
                    .abs()
                    < EPS,
                "stale equal-circle geometry"
            );
            keys[index] = Some(key);
            stack.extend(&edges[index]);
        }
        used.insert(key.clone());
    }
    let mut result = String::new();
    let mut count = 0;
    for (i, entry) in geometry.iter().enumerate() {
        let Some(curve) = entry.curve else { continue };
        let key = || keys[i].context("unconstrained circle radius");
        match curve {
            Curve::Circle { center: [x, y], .. } => {
                writeln!(
                    result,
                    "      translate([{x},{y}]) circle(r = rw_{}, $fn = 512);",
                    key()?
                )?;
            }
            Curve::Arc { center, .. } => {
                let j = slots::partner(&geometry, i)?;
                if j < i {
                    continue;
                }
                let key = key()?;
                ensure!(keys[j] == Some(key), "different drivers on slot ends");
                let Some(Curve::Arc { center: other, .. }) = geometry[j].curve else {
                    bail!("missing opposite cap")
                };
                writeln!(result, "      hull() {{")?;
                for [x, y] in [center, other] {
                    writeln!(
                        result,
                        "        translate([{x:.9},{y:.9}]) circle(r = rw_{key}, $fn = 512);"
                    )?;
                }
                writeln!(result, "      }}")?;
            }
            Curve::Line { .. } => continue,
        }
        count += 1;
    }
    ensure!(count == sections.len(), "unrepresented opening");
    Ok(result)
}
