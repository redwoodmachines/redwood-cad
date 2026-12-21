//! 3MF assembly interpretation. References are scoped to a package part, never global.
use super::*;
use anyhow::bail;
use roxmltree::Node;
use std::{
    collections::BTreeMap,
    io::{Cursor, Read},
};
use zip::ZipArchive;
pub(super) const IDENTITY: Placement = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]];
pub(super) const PRODUCTION: &str =
    "http://schemas.microsoft.com/3dmanufacturing/production/2015/06";

pub(super) fn scale(unit: &str) -> Result<f64> {
    Ok(match unit {
        "millimeter" => 1.,
        "centimeter" => 10.,
        "micron" => 0.001,
        "meter" => 1000.,
        "inch" => 25.4,
        "foot" => 304.8,
        _ => bail!("unknown 3MF unit {unit}"),
    })
}
pub(super) fn part_name(path: &str, source: &str) -> Result<String> {
    ensure!(
        !path.contains([':', '\\', '#', '?']),
        "invalid package path"
    );
    let mut components: Vec<_> = if path.starts_with('/') {
        vec![]
    } else {
        source
            .rsplit_once('/')
            .map(|(base, _)| base.split('/').collect())
            .unwrap_or_default()
    };
    for p in path.trim_start_matches('/').split('/') {
        match p {
            "." => {}
            ".." => {
                components.pop().context("reference outside package")?;
            }
            "" => bail!("empty part name"),
            _ => components.push(p),
        }
    }
    Ok(components.join("/"))
}

pub(super) fn at<'a>(n: Node<'a, '_>, k: &str) -> Result<&'a str> {
    n.attribute(k).with_context(|| format!("missing {k}"))
}
pub(super) fn parse_transform(n: Node<'_, '_>, mm: f64) -> Result<Placement> {
    let Some(text) = n.attribute("transform") else {
        return Ok(IDENTITY);
    };
    let v = text
        .split_whitespace()
        .map(str::parse::<f64>)
        .collect::<Result<Vec<_>, _>>()?;
    ensure!(
        v.len() == 12 && v.iter().all(|x| x.is_finite()),
        "malformed transform"
    );
    // 3MF uses row vectors. Normalize translation to mm and use column vectors.
    Ok(std::array::from_fn(|i| {
        [v[i], v[i + 3], v[i + 6], mm * v[i + 9]]
    }))
}
pub(super) fn apply(m: Placement, p: Point) -> Point {
    m.map(|r| r[0] * p[0] + r[1] * p[1] + r[2] * p[2] + r[3])
}
pub(super) fn compose(a: Placement, b: Placement) -> Placement {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let dot: f64 = (0..3).map(|k| a[i][k] * b[k][j]).sum();
            if j == 3 { dot + a[i][3] } else { dot }
        })
    })
}
#[derive(Default)]
struct Object {
    name: Option<String>,
    mesh: Vec<Triangle>,
    links: Vec<Occurrence>,
}
type Library = BTreeMap<String, Object>;
fn resource(n: Node<'_, '_>, source: &str, id: &str, mm: f64) -> Result<Object> {
    let mut object = Object {
        name: n.attribute("name").map(str::to_owned),
        ..Default::default()
    };
    let mut points = vec![];
    for el in n.descendants().filter(|e| e.is_element()) {
        match el.tag_name().name() {
            "vertex" => {
                let coord = |k| Ok::<_, anyhow::Error>(at(el, k)?.parse::<f64>()? * mm);
                ensure!(points.len() < MAX_TRIANGLES * 3, "vertex budget exceeded");
                points.push([coord("x")?, coord("y")?, coord("z")?]);
            }
            "triangle" => {
                ensure!(
                    object.mesh.len() < MAX_TRIANGLES,
                    "triangle budget exceeded"
                );
                let p = |k| {
                    points
                        .get(at(el, k)?.parse::<usize>()?)
                        .copied()
                        .context("bad vertex index")
                };
                object.mesh.push([p("v1")?, p("v2")?, p("v3")?]);
            }
            "component" | "item" => {
                let part = match el.attribute((PRODUCTION, "path")) {
                    Some(path) => part_name(path, source)?,
                    None => source.to_string(),
                };
                object.links.push(Occurrence {
                    id: format!("{id}/{}", object.links.len()),
                    prototype: format!("{part}#{}", at(el, "objectid")?),
                    local_to_parent: Some(parse_transform(el, mm)?),
                    name: None,
                    suppressed: None,
                    visible: None,
                });
            }
            _ => {}
        }
    }
    ensure!(
        object.mesh.is_empty() != object.links.is_empty(),
        "empty or mixed 3MF object {id}"
    );
    Ok(object)
}
struct Walker<'a> {
    items: &'a Library,
    doc: &'a mut Document,
    chain: Vec<String>,
    visits: usize,
    triangles: usize,
}
impl Walker<'_> {
    fn visit(&mut self, id: &str, transform: Placement) -> Result<()> {
        self.visits += 1;
        ensure!(
            self.visits <= 100_000 && self.chain.len() <= 64,
            "cyclic or excessive 3MF graph"
        );
        let object = self
            .items
            .get(id)
            .with_context(|| format!("missing 3MF object {id}"))?;
        for link in &object.links {
            self.chain.push(link.id.clone());
            self.visit(
                &link.prototype,
                compose(transform, link.local_to_parent.unwrap()),
            )?;
            self.chain.pop();
        }
        if !object.mesh.is_empty() {
            self.triangles += object.mesh.len();
            ensure!(
                self.triangles <= 10 * MAX_TRIANGLES,
                "excessive instance expansion"
            );
            let shape = integrate(
                object
                    .mesh
                    .iter()
                    .map(|tri| tri.map(|p| apply(transform, p))),
            )?;
            if let Some(reason) = &shape.volume_issue {
                self.doc.note("mesh.volume_unavailable", reason);
            }
            self.doc.bodies.push(Body {
                id: id.into(),
                chain: self.chain.clone(),
                kind: "mesh".into(),
                visible: None,
                shape,
                edge_estimate: None,
            });
        }
        Ok(())
    }
}

pub(crate) fn three_mf(doc: &mut Document, bytes: &[u8]) -> Result<()> {
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(zip.len() <= 10_000, "too many entries");
    let mut remaining = 256 * 1024 * 1024_u64;
    let mut read = |name: &str| -> Result<String> {
        let mut s = String::new();
        let file = zip.by_name(name)?;
        ensure!(file.size() <= remaining, "3MF XML limit");
        file.take(remaining + 1).read_to_string(&mut s)?;
        remaining = remaining
            .checked_sub(s.len() as u64)
            .context("3MF XML limit")?;
        Ok(s)
    };
    let rels = read("_rels/.rels")?;
    let rel_tree = roxmltree::Document::parse(&rels)?;
    let mut roots = rel_tree
        .descendants()
        .filter(|n| n.attribute("Type").is_some_and(|s| s.ends_with("/3dmodel")));
    let main = roots.next().context("missing 3MF start part")?;
    ensure!(
        roots.next().is_none() && main.attribute("TargetMode") != Some("External"),
        "ambiguous or external 3MF start part"
    );
    let start = part_name(at(main, "Target")?, "")?;
    let mut files = std::collections::BTreeSet::new();
    let mut pending = vec![start.clone()];
    let mut items = Library::new();
    while let Some(source) = pending.pop() {
        if !files.insert(source.clone()) {
            continue;
        }
        let text = read(&source)?;
        let xml = roxmltree::Document::parse(&text)?;
        let model = xml.root_element();
        ensure!(model.has_tag_name("model"), "wrong 3MF root");
        let mm = scale(model.attribute("unit").unwrap_or("millimeter"))?;
        for n in model
            .descendants()
            .filter(|n| n.has_tag_name("object") || n.has_tag_name("build") && source == start)
        {
            let id = if n.has_tag_name("build") {
                "build".to_owned()
            } else {
                format!("{source}#{}", at(n, "id")?)
            };
            let obj = resource(n, &source, &id, mm)?;
            for link in &obj.links {
                let (path, _) = link
                    .prototype
                    .rsplit_once('#')
                    .context("malformed component")?;
                if path != source {
                    pending.push(path.into());
                }
            }
            ensure!(items.insert(id, obj).is_none(), "duplicate 3MF object");
        }
    }
    doc.units = Some("mm (from package units)".into());
    for (id, o) in &items {
        doc.definitions.push(Definition {
            id: id.clone(),
            name: o.name.clone(),
            bodies: if o.mesh.is_empty() {
                vec![]
            } else {
                vec![id.clone()]
            },
            children: o.links.iter().map(|l| l.id.clone()).collect(),
        });
        doc.occurrences.extend(o.links.iter().cloned());
    }
    doc.note(
        "3mf.geometry_only",
        "material assignments, slicer settings and extensions retained in source only",
    );
    Walker {
        items: &items,
        doc,
        chain: vec![],
        visits: 0,
        triangles: 0,
    }
    .visit("build", IDENTITY)
}
