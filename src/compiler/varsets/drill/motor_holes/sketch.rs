//! Solve the admitted branches directly. A directed center line owns the
//! angle. Its second line is perpendicular. A circle pair is symmetric about
//! the origin, with its distance owned by one center. No geometry ordinal
//! or constraint index is assigned a role until those relationships agree.
use super::*;

pub(super) struct Solved {
    pub origin: P,
    pub face: usize,
    pub support_ref: String,
    pub profile_constraint: usize,
    pub profile_mm: f64,
    pub equality_constraints: Vec<usize>,
    pub centers: Vec<P>,
    pub geometry_ids: Vec<u64>,
    pub guide_ids: [u64; 2],
    pub pairs: Vec<Pair>,
    pub angle: Driver,
    pub angle_constraint: usize,
    pub orientation_deg: f64,
    pub radial: Option<Driver>,
    pub radial_pair: [usize; 2],
    pub radial_mm: f64,
}
type End = (i32, u8);
const EMPTY: End = (-2000, 0);
const ZERO: End = (-1, 1);
struct Rule {
    index: usize,
    kind: u8,
    a: End,
    b: End,
    c: End,
    amount: f64,
}
fn read_rule(index: usize, row: N<'_>) -> Result<Rule> {
    ensure!(
        attr(row, "IsDriving")? == "1" && attr(row, "IsActive")? == "1",
        "inactive or reference constraint"
    );
    let end = |name: &str| -> Result<End> {
        Ok((
            attr(row, name)?.parse()?,
            attr(row, &format!("{name}Pos"))?.parse()?,
        ))
    };
    let [a, b, c] = [end("First")?, end("Second")?, end("Third")?];
    match (
        row.attribute("ElementIds"),
        row.attribute("ElementPositions"),
    ) {
        (None, None) => {}
        (Some(ids), Some(positions)) => {
            ensure!(
                ids.split_whitespace()
                    .eq([a, b, c].map(|e| e.0.to_string()))
                    && positions
                        .split_whitespace()
                        .eq([a, b, c].map(|e| e.1.to_string())),
                "solver references disagree"
            );
        }
        _ => anyhow::bail!("incomplete solver references"),
    }
    let kind = attr(row, "Type")?.parse::<u8>()?;
    ensure!(
        matches!(kind, 1 | 6 | 9 | 10 | 12 | 13 | 14 | 18) && (c == EMPTY || kind == 14),
        "unexpected sketch relation"
    );
    Ok(Rule {
        index,
        kind,
        a,
        b,
        c,
        amount: number(row, "Value")?,
    })
}
pub(super) fn solve(
    graph: &Graph<'_>,
    sk: N<'_>,
    stock: &str,
    map: &element_map::ElementMap,
) -> Result<Solved> {
    identity_placement(sk, "AttachmentOffset")?;
    ensure!(
        value(sk, "MapMode", "Integer")? == "5"
            && value(sk, "MapReversed", "Bool")? == "false"
            && value(sk, "FullyConstrained", "Bool")? == "true"
            && value(sk, "AttacherType", "String")? == "Attacher::AttachEnginePlane",
        "unsupported profile attachment"
    );
    let placement = node(sk, "Placement", "PropertyPlacement")?;
    let origin = xyz(placement, ["Px", "Py", "Pz"])?;
    ensure!(
        same(origin, [0.; 3])
            && close(number(placement, "Q0")?.abs(), 1.)
            && same(xyz(placement, ["Q1", "Q2", "Q3"])?, [0.; 3]),
        "expected downward XY sketch"
    );
    let support = one(
        list(node(sk, "AttachmentSupport", "LinkSubList")?, "Link")?.into_iter(),
        "planar support",
    )?;
    ensure!(attr(support, "obj")? == stock, "wrong stock attachment");
    let face = map.check(support, "Face")?;
    ensure!(
        list(node(sk, "ExternalGeometry", "LinkSubList")?, "Link")?.is_empty()
            && list(node(sk, "ExternalGeo", "GeometryList")?, "Geometry")?.len() == 2,
        "external sketch dependencies"
    );
    let mut bindings = BTreeMap::new();
    for e in expressions(sk)? {
        let path = attr(e, "path")?;
        let index = path
            .strip_prefix("Constraints[")
            .and_then(|v| v.strip_suffix(']'))
            .context("expected indexed constraint")?
            .parse::<usize>()?;
        ensure!(
            path == format!("Constraints[{index}]")
                && bindings.insert(index, attr(e, "expression")?).is_none(),
            "duplicate constraint binding"
        );
    }
    let rules = list(node(sk, "Constraints", "ConstraintList")?, "Constrain")?
        .into_iter()
        .enumerate()
        .map(|(i, row)| read_rule(i, row))
        .collect::<Result<Vec<_>>>()?;
    ensure!(rules.len() <= 256, "excessive sketch");
    let kind = |ty| rules.iter().filter(move |r| r.kind == ty);
    let diameter = one(kind(18), "profile diameter")?;
    let theta = one(kind(9), "guide orientation")?;
    let normal = one(kind(10), "perpendicular guides")?;
    ensure!(
        theta.a.1 == 0
            && theta.b == EMPTY
            && normal.a == theta.a
            && normal.b.1 == 0
            && normal.a != normal.b
            && diameter.a.1 == 0
            && diameter.b == EMPTY
            && diameter.amount > EPS,
        "invalid dimension endpoints"
    );
    let orientation_deg = theta.amount.to_degrees();
    let angle = graph.driver(
        bindings
            .remove(&theta.index)
            .context("missing orientation control")?,
        orientation_deg,
        "deg",
        true,
    )?;
    let mut circles = BTreeMap::new();
    let mut geometry_ids = Vec::new();
    let mut centers = Vec::new();
    let mut lines = BTreeMap::new();
    let mut ids = BTreeSet::new();
    let profile = list(node(sk, "Geometry", "GeometryList")?, "Geometry")?;
    ensure!(profile.len() <= 66, "excessive geometry");
    for (index, g) in profile.into_iter().enumerate() {
        let id = attr(g, "id")?.parse::<u64>()?;
        ensure!(id > 0 && ids.insert(id), "ambiguous sketch identity");
        if mode(g)? {
            circles.insert(index as i32, centers.len());
            centers.push(circle(g, origin, diameter.amount)?);
            geometry_ids.push(id);
        } else {
            lines.insert(index as i32, (id, endpoints(g, origin)?));
        }
    }
    let ordinal = |e: End, pos: u8| -> Result<usize> {
        ensure!(e.1 == pos, "wrong circle endpoint");
        Ok(*circles.get(&e.0).context("unresolved circle")?)
    };
    let n = circles.len();
    ensure!(
        (4..=64).contains(&n) && n % 2 == 0 && lines.len() == 2,
        "unsupported drill pattern"
    );
    let mut reached = BTreeSet::from([ordinal(diameter.a, 0)?]);
    let mut equal = Vec::new();
    for e in kind(12) {
        equal.push((e.index, ordinal(e.a, 0)?, ordinal(e.b, 0)?));
    }
    for _ in 0..n {
        for &(_, a, b) in &equal {
            if reached.contains(&a) || reached.contains(&b) {
                reached.extend([a, b]);
            }
        }
    }
    ensure!(
        equal.len() == n - 1 && reached.len() == n,
        "incomplete equal-radius graph"
    );
    let u = normal.a.0;
    let v = normal.b.0;
    let (u_id, u_line) = *lines.get(&u).context("missing primary guide")?;
    let (v_id, v_line) = *lines.get(&v).context("missing perpendicular guide")?;
    ensure!(
        same(u_line[0], origin) && same(v_line[1], origin),
        "detached guide origin"
    );
    let mut primary = None;
    let mut secondary = None;
    let mut links = BTreeMap::new();
    for r in kind(1) {
        if r.a == (u, 1) && r.b == ZERO || r.a == (v, 2) && r.b == (u, 1) {
            continue;
        }
        let i = ordinal(r.b, 3)?;
        match r.a {
            (l, 2) if l == u && same(u_line[1], centers[i]) => primary = Some(i),
            (l, 1) if l == v && same(v_line[0], centers[i]) => secondary = Some(i),
            _ => anyhow::bail!("detached guide endpoint"),
        }
        ensure!(
            links.insert(i, (r.index, r.a.0)).is_none(),
            "duplicate guide attachment"
        );
    }
    ensure!(
        kind(1).count() == 4
            && kind(1).filter(|r| r.a == (u, 1) && r.b == ZERO).count() == 1
            && kind(1).filter(|r| r.a == (v, 2) && r.b == (u, 1)).count() == 1,
        "incomplete construction axes"
    );
    let primary = primary.context("missing directed guide owner")?;
    let secondary = secondary.context("missing secondary guide owner")?;
    for r in kind(13) {
        let i = ordinal(r.a, 3)?;
        ensure!(
            r.b.1 == 0 && lines.contains_key(&r.b.0) && links.insert(i, (r.index, r.b.0)).is_none(),
            "ambiguous collinearity"
        );
    }
    let mut symmetry = BTreeMap::new();
    for r in kind(14) {
        let (a, b) = (ordinal(r.a, 3)?, ordinal(r.b, 3)?);
        ensure!(
            r.c == ZERO
                && a != b
                && symmetry.insert(a, (r.index, b)).is_none()
                && symmetry.insert(b, (r.index, a)).is_none(),
            "broken central symmetry"
        );
    }
    ensure!(
        symmetry.len() == n && links.len() * 2 == n,
        "incomplete radial pairs"
    );
    let mut pairs = Vec::new();
    let mut owned = BTreeSet::new();
    for r in kind(6) {
        ensure!(
            r.a == ZERO && r.amount > EPS,
            "expected positive distance from origin"
        );
        let i = ordinal(r.b, 3)?;
        let (symmetry, j) = symmetry[&i];
        let (guide_constraint, line) = *links.get(&i).context("unattached dimension")?;
        ensure!(
            owned.insert(i) && owned.insert(j),
            "multiply dimensioned center"
        );
        let source = bindings
            .remove(&r.index)
            .map(|expr| graph.driver(expr, r.amount, "mm", i == primary))
            .transpose()?;
        let quarters: &[i8] = if i == primary {
            &[0]
        } else if line == u {
            &[0, 2]
        } else {
            &[-1, 1]
        };
        let quarter_turns = one(
            quarters.iter().copied().filter(|q| {
                let (s, c) = (theta.amount + f64::from(*q) * std::f64::consts::FRAC_PI_2).sin_cos();
                same([c * r.amount, -s * r.amount, 0.], centers[i])
                    && same([-c * r.amount, s * r.amount, 0.], centers[j])
            }),
            "analytically consistent radial direction",
        )?;
        pairs.push(Pair {
            ordinals: [i, j],
            dimension: r.index,
            symmetry,
            guide_constraint,
            quarter_turns,
            distance_mm: r.amount,
            source,
        });
    }
    ensure!(
        bindings.is_empty() && owned.len() == n && pairs.iter().any(|p| p.ordinals[0] == secondary),
        "unclaimed geometry or binding"
    );
    let radial = one(
        pairs.iter().filter(|p| p.ordinals[0] == primary),
        "primary radial pair",
    )?;
    Ok(Solved {
        origin,
        face,
        support_ref: attr(support, "shadow")?.into(),
        profile_constraint: diameter.index,
        profile_mm: diameter.amount,
        equality_constraints: equal.into_iter().map(|(i, _, _)| i).collect(),
        centers,
        geometry_ids,
        guide_ids: [u_id, v_id],
        angle,
        angle_constraint: theta.index,
        orientation_deg,
        radial: radial.source.clone(),
        radial_pair: radial.ordinals,
        radial_mm: radial.distance_mm,
        pairs,
    })
}
