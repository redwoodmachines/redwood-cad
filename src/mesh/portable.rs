//! Export actual mesh geometry, independently of the measurements in Document.
//! The portable graph uses column-vector placements and millimetres. An index
//! names one definition. Every use of that definition keeps a separate placement.
//! Source bytes live beside this payload so unsupported settings remain recoverable.
use super::{
    MAX_TRIANGLES, Triangle, cross, dot, key,
    package::{IDENTITY, PRODUCTION, apply, at, compose, parse_transform, part_name, scale},
    stl_triangles, sub,
};
use crate::{
    FILE_LIMIT, digest,
    model::{Placement, Point},
};
use anyhow::{Context, Result, bail, ensure};
use roxmltree::Node;
use serde::{Deserialize, Serialize};
use std::{
    collections::{BTreeMap, BTreeSet, HashMap},
    fmt::Write as _,
    io::{Cursor, Read, Write as _},
    path::Path,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

const VERSION: &str = "redwood.mesh/1";
const CORE: &str = "http://schemas.microsoft.com/3dmanufacturing/core/2015/02";
const MATERIAL: &str = "http://schemas.microsoft.com/3dmanufacturing/material/2015/02";
const MODEL_PATH: &str = "3D/3dmodel.model";
const XML_LIMIT: usize = 128 * 1024 * 1024;
const PAYLOAD_LIMIT: usize = 128 * 1024 * 1024;
const MAX_LINKS: usize = 100_000;
const MAX_OBJECTS: usize = 20_000;
const MAX_DEPTH: usize = 64;
const STL_TOLERANCE_MM: f64 = 0.001;
type PlacedMesh = (usize, Placement);

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Source {
    pub format: String,
    pub source_sha256: String,
    pub assumed_mm: bool,
    pub part_units: BTreeMap<String, String>,
    pub mesh_definitions: usize,
    pub component_definitions: usize,
    pub palette_count: usize,
    pub build_items: usize,
    pub instances: usize,
    pub unplaced_objects: usize,
    pub placed_triangles: usize,
    pub nonprintable_items: usize,
    /// Opaque vendor IDs stay scoped to the source object or component.
    pub slicer_extruders: BTreeMap<String, String>,
    pub painted_faces: usize,
    pub source_only: BTreeSet<String>,
    pub notes: BTreeSet<String>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Check {
    pub format: String,
    /// True when several independent build items became one 3MF assembly.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub as_assembly: bool,
    pub output_sha256: String,
    pub units: String,
    pub triangles: usize,
    pub max_vertex_error_mm: f64,
    pub tolerance_mm: f64,
    pub graph_preserved: bool,
    pub losses: BTreeSet<String>,
    pub notices: BTreeSet<String>,
}

#[derive(Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Payload {
    schema: String,
    source: Source,
    /// Resource indices in the graph resolve to these keys in the original file.
    origin_keys: Vec<String>,
    scene: Scene,
}

#[derive(Default, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Scene {
    resources: Vec<Resource>,
    build: Vec<Link>,
    build_uuid: Option<String>,
}

#[derive(Debug, Serialize, Deserialize, PartialEq)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
enum Resource {
    BaseMaterials(Vec<(String, String)>),
    ColorGroup(Vec<String>),
    Object(Box<Object>),
}

#[derive(Default, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Object {
    name: Option<String>,
    part_number: Option<String>,
    uuid: Option<String>,
    material: Option<[usize; 2]>,
    vertices_mm: Vec<Point>,
    triangles: Vec<[u32; 3]>,
    /// Triangle index to [palette, property at each corner].
    paint: BTreeMap<usize, [usize; 4]>,
    components: Vec<Link>,
}

#[derive(Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
struct Link {
    target: usize,
    local_to_parent: Placement,
    uuid: Option<String>,
    part_number: Option<String>,
    printable: bool,
}

#[derive(Default)]
struct Summary {
    extruders: BTreeMap<String, String>,
    painted_faces: usize,
    units: BTreeMap<String, String>,
    source_only: BTreeSet<String>,
    notes: BTreeSet<String>,
}

fn valid_point(p: Point) -> bool {
    p.iter().all(|x| x.is_finite() && x.abs() < 1e12)
}

fn determinant(m: Placement) -> Result<f64> {
    let [x, y, z] = m.map(|a| [a[0], a[1], a[2]]);
    let d = dot(x, cross(y, z));
    ensure!(
        m.iter().flatten().all(|v| v.is_finite() && v.abs() < 1e12) && d.is_finite() && d != 0.,
        "singular or out-of-range mesh placement"
    );
    Ok(d)
}

fn xml_text(s: &str) -> Result<()> {
    ensure!(
        s.len() <= 4096
            && s.chars()
                .all(|c| !c.is_control() && !matches!(c, '\u{FFFE}' | '\u{FFFF}')),
        "invalid XML field"
    );
    Ok(())
}
fn color(s: &str) -> Result<()> {
    ensure!(
        matches!(s.len(), 7 | 9)
            && s.starts_with('#')
            && s.as_bytes()[1..].iter().all(u8::is_ascii_hexdigit),
        "invalid material color"
    );
    Ok(())
}

impl Scene {
    /// Group items without duplicating meshes, baking placements into vertices,
    /// or changing the source graph in the portable payload. Some slicers move
    /// each build item independently so that it touches their build plate.
    fn group_build_items(&mut self) -> Result<()> {
        ensure!(
            self.build.len() > 1,
            "3mf-assembly requires multiple build items"
        );
        ensure!(
            self.build.iter().all(|item| item.printable),
            "refusing to promote a nonprintable item into a printable assembly"
        );
        ensure!(
            self.build.iter().all(|item| item.part_number.is_none()),
            "3MF components cannot preserve item-level part numbers"
        );
        let original = self.placements()?.0;
        let target = self.resources.len();
        self.resources.push(Resource::Object(Box::new(Object {
            name: Some("Redwood assembly".into()),
            components: std::mem::take(&mut self.build),
            ..Object::default()
        })));
        self.build.push(Link {
            target,
            local_to_parent: IDENTITY,
            uuid: None,
            part_number: None,
            printable: true,
        });
        ensure!(
            self.placements()?.0 == original,
            "grouping changed mesh references or world placements"
        );
        Ok(())
    }

    fn object(&self, id: usize) -> Result<&Object> {
        let Some(Resource::Object(o)) = self.resources.get(id) else {
            bail!("unresolved mesh definition {id}")
        };
        Ok(o)
    }

    // Also produces a legal 3MF order in which every resource precedes all uses.
    fn order(&self) -> Result<Vec<usize>> {
        ensure!(
            !self.resources.is_empty()
                && self.resources.len() <= MAX_OBJECTS
                && !self.build.is_empty()
                && self.build.len() <= MAX_LINKS,
            "invalid resource or item count"
        );
        let mut total_faces = 0;
        let mut total_points = 0;
        let mut total_links = self.build.len();
        let palette = |group: usize, choice: usize| -> Result<()> {
            let n = match self.resources.get(group) {
                Some(Resource::BaseMaterials(values)) => values.len(),
                Some(Resource::ColorGroup(values)) => values.len(),
                _ => bail!("unresolved material group {group}"),
            };
            ensure!(choice < n, "material index out of range");
            Ok(())
        };
        let check_link = |link: &Link| -> Result<()> {
            determinant(link.local_to_parent)?;
            self.object(link.target)?;
            for value in [link.part_number.as_ref(), link.uuid.as_ref()]
                .into_iter()
                .flatten()
            {
                xml_text(value)?;
            }
            Ok(())
        };
        for link in &self.build {
            check_link(link)?;
        }
        // A postorder walk over *all* definitions, including unbuilt parts.
        let mut state = vec![0; self.resources.len()];
        let mut post = Vec::with_capacity(state.len());
        for (i, r) in self.resources.iter().enumerate() {
            match r {
                Resource::BaseMaterials(group) => {
                    ensure!(!group.is_empty(), "empty material group");
                    for (name, c) in group {
                        xml_text(name)?;
                        color(c)?;
                    }
                }
                Resource::ColorGroup(group) => {
                    ensure!(!group.is_empty(), "empty color group");
                    for c in group {
                        color(c)?;
                    }
                }
                Resource::Object(o) => {
                    total_faces += o.triangles.len();
                    total_points += o.vertices_mm.len();
                    total_links += o.components.len();
                    ensure!(
                        total_faces <= MAX_TRIANGLES
                            && total_points <= MAX_TRIANGLES * 3
                            && total_links <= MAX_LINKS,
                        "mesh exceeds budget"
                    );
                    ensure!(
                        o.triangles.is_empty() != o.components.is_empty()
                            && o.vertices_mm.is_empty() == o.triangles.is_empty(),
                        "empty or mixed mesh definition"
                    );
                    for value in [o.name.as_ref(), o.part_number.as_ref(), o.uuid.as_ref()]
                        .into_iter()
                        .flatten()
                    {
                        xml_text(value)?;
                    }
                    ensure!(
                        o.vertices_mm.iter().copied().all(valid_point),
                        "invalid mesh point"
                    );
                    ensure!(
                        o.triangles
                            .iter()
                            .flatten()
                            .all(|&v| (v as usize) < o.vertices_mm.len()),
                        "vertex index out of bounds"
                    );
                    if let Some([group, idx]) = o.material {
                        palette(group, idx)?;
                    }
                    for (&f, &[group, a, b, c]) in &o.paint {
                        ensure!(f < o.triangles.len(), "paint index out of bounds");
                        for idx in [a, b, c] {
                            palette(group, idx)?;
                        }
                    }
                    for link in &o.components {
                        check_link(link)?;
                        ensure!(
                            link.printable && link.part_number.is_none(),
                            "unsupported component settings"
                        );
                    }
                }
            }
            self.dependencies(i, 0, &mut state, &mut post)?;
        }
        Ok(post)
    }

    fn dependencies(
        &self,
        id: usize,
        depth: usize,
        state: &mut [u8],
        post: &mut Vec<usize>,
    ) -> Result<()> {
        ensure!(depth <= MAX_DEPTH, "mesh reference depth exceeded");
        match state.get(id) {
            Some(2) => return Ok(()),
            Some(0) => state[id] = 1,
            _ => bail!("cyclic or missing resource"),
        }
        if let Resource::Object(o) = &self.resources[id] {
            for link in &o.components {
                self.dependencies(link.target, depth + 1, state, post)?;
            }
            if let Some([group, _]) = o.material {
                self.dependencies(group, depth + 1, state, post)?;
            }
            for &[group, ..] in o.paint.values() {
                self.dependencies(group, depth + 1, state, post)?;
            }
        }
        state[id] = 2;
        post.push(id);
        Ok(())
    }

    /// Resolve one occurrence at a time. Never expand a mesh instance into a
    /// second in-memory copy of its triangles.
    fn placements(&self) -> Result<(Vec<PlacedMesh>, usize, usize)> {
        let mut queue = Vec::new();
        for item in self.build.iter().rev() {
            queue.push((item.target, item.local_to_parent, 1));
        }
        let mut seen = BTreeSet::new();
        let (mut count, mut visits) = (0, 0);
        let mut out = Vec::new();
        while let Some((id, t, depth)) = queue.pop() {
            visits += 1;
            ensure!(
                depth <= MAX_DEPTH && visits <= MAX_LINKS,
                "excessive instance expansion"
            );
            seen.insert(id);
            determinant(t)?;
            let o = self.object(id)?;
            ensure!(
                visits + queue.len() + o.components.len() <= MAX_LINKS,
                "excessive instance expansion"
            );
            for child in o.components.iter().rev() {
                queue.push((child.target, compose(t, child.local_to_parent), depth + 1));
            }
            if !o.triangles.is_empty() {
                count += o.triangles.len();
                ensure!(count <= MAX_TRIANGLES, "placed triangle budget exceeded");
                out.push((id, t));
            }
        }
        ensure!(count > 0, "empty mesh build");
        Ok((out, seen.len(), count))
    }

    fn placed(&self, mut visit: impl FnMut(Triangle) -> Result<()>) -> Result<()> {
        let (items, _, _) = self.placements()?;
        for (id, t) in items {
            let o = self.object(id)?;
            let mirror = determinant(t)? < 0.;
            for face in &o.triangles {
                let mut tri = face.map(|i| apply(t, o.vertices_mm[i as usize]));
                ensure!(
                    tri.iter().copied().all(valid_point),
                    "invalid transformed vertex"
                );
                // A mirrored instance changes the handedness of the placement.
                if mirror {
                    tri.swap(1, 2);
                }
                visit(tri)?;
            }
        }
        Ok(())
    }

    fn summary(&self, format: &str, sha256: String, info: Summary) -> Result<Source> {
        self.order()?;
        let (instances, used, triangles) = self.placements()?;
        let mut meshes = 0;
        let mut components = 0;
        for r in &self.resources {
            if let Resource::Object(o) = r {
                if o.components.is_empty() {
                    meshes += 1;
                } else {
                    components += 1;
                }
            }
        }
        Ok(Source {
            format: format.into(),
            source_sha256: sha256,
            assumed_mm: format == "stl",
            part_units: info.units,
            mesh_definitions: meshes,
            component_definitions: components,
            palette_count: self.resources.len() - meshes - components,
            build_items: self.build.len(),
            instances: instances.len(),
            unplaced_objects: meshes + components - used,
            placed_triangles: triangles,
            nonprintable_items: self.build.iter().filter(|l| !l.printable).count(),
            source_only: info.source_only,
            notes: info.notes,
            slicer_extruders: info.extruders,
            painted_faces: info.painted_faces,
        })
    }
}

/// Each resource ID is local to its own OPC part. Allocate slots in first-use
/// order, then sort by (part, numeric ID) to make the normalized scene stable.
#[derive(Default)]
struct Reader {
    index: BTreeMap<(String, u32), usize>,
    resources: BTreeMap<usize, Resource>,
    build: Vec<Link>,
    build_uuid: Option<String>,
    pending: BTreeSet<String>,
    info: Summary,
    triangles: usize,
    vertices: usize,
    links: usize,
}

fn xml(s: &str) -> Result<roxmltree::Document<'_>> {
    Ok(roxmltree::Document::parse_with_options(
        s,
        roxmltree::ParsingOptions {
            nodes_limit: 6_000_000,
            ..Default::default()
        },
    )?)
}
fn one<'a>(n: Node<'a, 'a>, tag: &str) -> Result<Node<'a, 'a>> {
    let mut nodes = n.children().filter(|c| c.has_tag_name((CORE, tag)));
    let first = nodes.next().with_context(|| format!("missing {tag}"))?;
    ensure!(nodes.next().is_none(), "duplicate {tag}");
    Ok(first)
}
fn uuid(n: Node<'_, '_>) -> Option<String> {
    n.attribute((PRODUCTION, "UUID")).map(str::to_owned)
}

impl Reader {
    fn slot(&mut self, part: &str, raw: &str) -> Result<usize> {
        let id = raw.parse::<u32>()?;
        ensure!(id > 0, "zero 3MF resource id");
        let len = self.index.len();
        let result = *self.index.entry((part.to_string(), id)).or_insert(len);
        ensure!(result < MAX_OBJECTS, "3MF resource budget exceeded");
        Ok(result)
    }

    fn attributes(&mut self, n: Node<'_, '_>, keys: &[&str]) {
        for a in n.attributes() {
            if !((a.namespace().is_none() && keys.contains(&a.name()))
                || (a.namespace() == Some(PRODUCTION)
                    && (a.name() == "UUID"
                        || (a.name() == "path"
                            && matches!(n.tag_name().name(), "component" | "item")))))
            {
                let name = a.name().chars().take(64).collect::<String>();
                if self.info.source_only.len() < 100 {
                    self.info
                        .source_only
                        .insert(format!("unmapped {} attribute {name}", n.tag_name().name()));
                }
            }
        }
    }

    fn link(&mut self, n: Node<'_, '_>, part: &str, mm: f64) -> Result<Link> {
        self.links += 1;
        ensure!(self.links <= MAX_LINKS, "component budget exceeded");
        self.attributes(n, &["objectid", "transform", "printable", "partnumber"]);
        let referenced = if let Some(path) = n.attribute((PRODUCTION, "path")) {
            let other = part_name(path, part)?;
            ensure!(other.len() <= 1024, "component path too long");
            if part != other && !self.info.units.contains_key(&other) {
                self.pending.insert(other.clone());
            }
            other
        } else {
            part.to_owned()
        };
        let printable = match n.attribute("printable") {
            None | Some("true" | "1") => true,
            Some("false" | "0") => false,
            _ => bail!("invalid printable flag"),
        };
        Ok(Link {
            target: self.slot(&referenced, at(n, "objectid")?)?,
            local_to_parent: parse_transform(n, mm)?,
            uuid: uuid(n),
            part_number: n.attribute("partnumber").map(str::to_owned),
            printable,
        })
    }

    fn object(&mut self, n: Node<'_, '_>, part: &str, mm: f64) -> Result<Object> {
        ensure!(
            n.attribute("type").unwrap_or("model") == "model",
            "cannot treat a support, surface or other special resource as a model"
        );
        self.attributes(n, &["id", "name", "partnumber", "type", "pid", "pindex"]);
        let material = match (n.attribute("pid"), n.attribute("pindex")) {
            (Some(g), Some(i)) => Some([self.slot(part, g)?, i.parse()?]),
            (None, None) => None,
            _ => bail!("incomplete object material binding"),
        };
        let mut obj = Object {
            name: n.attribute("name").map(str::to_owned),
            part_number: n.attribute("partnumber").map(str::to_owned),
            uuid: uuid(n),
            material,
            ..Object::default()
        };
        let mut groups = 0;
        for group in n.children().filter(Node::is_element) {
            if group.has_tag_name((CORE, "components")) {
                groups += 1;
                for component in group.children().filter(Node::is_element) {
                    ensure!(
                        component.has_tag_name((CORE, "component")),
                        "unexpected component node"
                    );
                    obj.components.push(self.link(component, part, mm)?);
                }
            } else if group.has_tag_name((CORE, "mesh")) {
                groups += 1;
                ensure!(
                    group.children().filter(Node::is_element).count() == 2,
                    "unsupported mesh extension"
                );
                for vertex in one(group, "vertices")?.children().filter(Node::is_element) {
                    ensure!(
                        vertex.has_tag_name((CORE, "vertex")) && self.vertices < MAX_TRIANGLES * 3,
                        "invalid or excessive vertex data"
                    );
                    self.vertices += 1;
                    self.attributes(vertex, &["x", "y", "z"]);
                    let coord = |a| Ok::<_, anyhow::Error>(at(vertex, a)?.parse::<f64>()? * mm);
                    obj.vertices_mm
                        .push([coord("x")?, coord("y")?, coord("z")?]);
                }
                for t in one(group, "triangles")?.children().filter(Node::is_element) {
                    ensure!(
                        t.has_tag_name((CORE, "triangle")) && self.triangles < MAX_TRIANGLES,
                        "invalid or excessive triangle data"
                    );
                    self.triangles += 1;
                    if t.attribute("paint_color").is_some() {
                        self.info.painted_faces += 1;
                    }
                    self.attributes(t, &["v1", "v2", "v3", "pid", "p1", "p2", "p3"]);
                    if let Some(idx) = t.attribute("p1") {
                        let p = match t.attribute("pid") {
                            Some(group) => self.slot(part, group)?,
                            None => material.context("unknown triangle palette")?[0],
                        };
                        let a = idx.parse()?;
                        let b = t.attribute("p2").unwrap_or(idx).parse()?;
                        let c = t.attribute("p3").unwrap_or(idx).parse()?;
                        obj.paint.insert(obj.triangles.len(), [p, a, b, c]);
                    } else {
                        ensure!(
                            t.attribute("pid").is_none()
                                && t.attribute("p2").is_none()
                                && t.attribute("p3").is_none(),
                            "incomplete triangle material"
                        );
                    }
                    obj.triangles.push([
                        at(t, "v1")?.parse()?,
                        at(t, "v2")?.parse()?,
                        at(t, "v3")?.parse()?,
                    ]);
                }
            } else {
                self.info
                    .source_only
                    .insert("object metadata/extensions".into());
            }
        }
        ensure!(groups == 1, "expected one representation per 3MF object");
        Ok(obj)
    }

    fn part(&mut self, part: &str, start: &str, bytes: &str) -> Result<()> {
        let tree = xml(bytes)?;
        let root = tree.root_element();
        ensure!(
            root.has_tag_name((CORE, "model")),
            "expected 3MF core model"
        );
        for prefix in root
            .attribute("requiredextensions")
            .unwrap_or_default()
            .split_whitespace()
        {
            ensure!(
                matches!(
                    root.lookup_namespace_uri(Some(prefix)),
                    Some(PRODUCTION | MATERIAL)
                ),
                "unsupported required extension {prefix}"
            );
        }
        let unit = root.attribute("unit").unwrap_or("millimeter");
        let mm = scale(unit)?;
        self.info.units.insert(part.into(), unit.into());
        if root.children().any(|n| n.has_tag_name((CORE, "metadata"))) {
            self.info
                .notes
                .insert("package metadata stays in the original".into());
        }
        for n in one(root, "resources")?.children().filter(Node::is_element) {
            let i = self.slot(part, at(n, "id")?)?;
            let res = if n.has_tag_name((CORE, "object")) {
                Resource::Object(Box::new(self.object(n, part, mm)?))
            } else if n.has_tag_name((CORE, "basematerials")) {
                let mut values = Vec::new();
                for entry in n.children().filter(Node::is_element) {
                    ensure!(entry.has_tag_name((CORE, "base")), "unknown material");
                    self.attributes(entry, &["name", "displaycolor"]);
                    values.push((at(entry, "name")?.into(), at(entry, "displaycolor")?.into()));
                }
                Resource::BaseMaterials(values)
            } else if n.has_tag_name((MATERIAL, "colorgroup")) {
                let mut colors = Vec::new();
                for c in n.children().filter(Node::is_element) {
                    ensure!(c.has_tag_name((MATERIAL, "color")), "unknown color");
                    self.attributes(c, &["color"]);
                    colors.push(at(c, "color")?.into());
                }
                Resource::ColorGroup(colors)
            } else {
                bail!("unsupported 3MF resource {}", n.tag_name().name())
            };
            ensure!(
                self.resources.insert(i, res).is_none(),
                "duplicate 3MF resource"
            );
        }
        let build = one(root, "build")?;
        if part == start {
            self.build_uuid = uuid(build);
            for item in build.children().filter(Node::is_element) {
                ensure!(item.has_tag_name((CORE, "item")), "unsupported build item");
                let link = self.link(item, part, mm)?;
                self.build.push(link);
            }
        } else {
            ensure!(
                !build.children().any(|n| n.is_element()),
                "ambiguous secondary build"
            );
        }
        Ok(())
    }

    fn finish(mut self) -> Result<(Scene, Vec<String>, Summary)> {
        let mut remap = vec![0; self.index.len()];
        let mut keys = Vec::new();
        let mut resources = Vec::new();
        for ((part, id), i) in self.index {
            remap[i] = resources.len();
            keys.push(format!("{part}#{id}"));
            resources.push(self.resources.remove(&i).context("missing 3MF resource")?);
        }
        for r in &mut resources {
            if let Resource::Object(o) = r {
                if let Some(ref mut m) = o.material {
                    m[0] = remap[m[0]];
                }
                for p in o.paint.values_mut() {
                    p[0] = remap[p[0]];
                }
                for link in &mut o.components {
                    link.target = remap[link.target];
                }
            }
        }
        for item in &mut self.build {
            item.target = remap[item.target];
        }
        Ok((
            Scene {
                resources,
                build: self.build,
                build_uuid: self.build_uuid,
            },
            keys,
            self.info,
        ))
    }
}

fn from_3mf(bytes: &[u8]) -> Result<(Scene, Vec<String>, Summary)> {
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(!zip.has_duplicate_names(), "duplicate 3MF archive member");
    ensure!(zip.len() <= 10_000, "too many package members");
    let mut reader = Reader::default();
    let mut other_parts = BTreeSet::new();
    let mut vendor_config = None;
    for name in zip.file_names() {
        let name = name?.into_owned();
        let lower = name.to_ascii_lowercase();
        if lower == "metadata/model_settings.config" {
            ensure!(
                vendor_config.replace(name.clone()).is_none(),
                "ambiguous slicer settings"
            );
        }
        if lower.ends_with(".model") {
            other_parts.insert(name.to_owned());
        } else if lower == "[content_types].xml" || lower.ends_with(".rels") || lower.ends_with('/')
        {
            continue;
        } else if lower.ends_with(".png") || lower.ends_with(".jpg") {
            reader
                .info
                .notes
                .insert("thumbnails stay in the original".into());
        } else {
            reader
                .info
                .source_only
                .insert("slicer settings or other private package resources".into());
        }
    }
    let mut remaining = XML_LIMIT;
    let mut read = |name: &str| -> Result<String> {
        let f = zip.by_name(name)?;
        ensure!(f.size() <= remaining as u64, "3MF XML budget exceeded");
        let mut text = String::new();
        f.take(remaining as u64 + 1).read_to_string(&mut text)?;
        remaining = remaining
            .checked_sub(text.len())
            .context("3MF XML budget exceeded")?;
        Ok(text)
    };
    let rels = read("_rels/.rels")?;
    let tree = xml(&rels)?;
    let mut matches = tree
        .descendants()
        .filter(|n| n.attribute("Type").is_some_and(|s| s.ends_with("/3dmodel")));
    let main = matches.next().context("missing 3MF entry point")?;
    ensure!(
        matches.next().is_none()
            && main.attribute("TargetMode").unwrap_or("Internal") == "Internal",
        "ambiguous 3MF entry point"
    );
    let start = part_name(at(main, "Target")?, "")?;
    ensure!(start.len() <= 1024, "root path too long");
    if let Some(settings) = vendor_config {
        let text = read(&settings)?;
        let doc = xml(&text)?;
        // Slicer-only volumes may look identical to regular placed meshes.
        // Never promote a support blocker or boolean modifier to a solid.
        for part in doc.descendants().filter(|n| n.has_tag_name("part")) {
            let kind = part
                .attribute("subtype")
                .context("unrecognized slicer component role")?;
            ensure!(
                kind == "normal_part",
                "cannot flatten a slicer modifier ({kind})"
            );
        }
        for obj in doc.descendants().filter(|n| n.has_tag_name("object")) {
            let id = at(obj, "id")?;
            for binding in obj
                .descendants()
                .filter(|n| n.attribute("key") == Some("extruder"))
            {
                let mut key = format!("{start}#{id}");
                if let Some(part) = binding.ancestors().find(|n| n.has_tag_name("part")) {
                    write!(key, "/part#{}", at(part, "id")?)?;
                }
                ensure!(
                    reader.info.extruders.len() < MAX_LINKS,
                    "too many slicer assignments"
                );
                ensure!(
                    reader
                        .info
                        .extruders
                        .insert(key, at(binding, "value")?.into())
                        .is_none(),
                    "duplicate extruder assignment"
                );
            }
        }
    }
    reader.pending.insert(start.clone());
    while let Some(part) = reader.pending.pop_first() {
        ensure!(reader.info.units.len() < 512, "model part limit exceeded");
        other_parts.remove(&part);
        reader.part(&part, &start, &read(&part)?)?;
    }
    if !other_parts.is_empty() {
        reader
            .info
            .source_only
            .insert("unreferenced package models".into());
    }
    reader.finish()
}

fn from_stl(bytes: &[u8], assume_mm: bool) -> Result<(Scene, Vec<String>, Summary)> {
    ensure!(assume_mm, "STL is unitless. Supply --assume-mm explicitly");
    let mut scene = Scene::default();
    let mut info = Summary::default();
    let mut keys = Vec::new();
    let mut count = 0;
    let mut add = |name: Option<String>, part: &[u8]| -> Result<()> {
        let id = scene.resources.len();
        ensure!(id < MAX_OBJECTS, "too many STL solids");
        let mut o = Object {
            name,
            ..Object::default()
        };
        let mut by_point = HashMap::new();
        for tri in stl_triangles(part)? {
            count += 1;
            ensure!(count <= MAX_TRIANGLES, "STL triangle budget exceeded");
            let face = tri.map(|p| {
                *by_point.entry(key(p)).or_insert_with(|| {
                    let index = o.vertices_mm.len() as u32;
                    o.vertices_mm.push(p);
                    index
                })
            });
            o.triangles.push(face);
        }
        scene.resources.push(Resource::Object(Box::new(o)));
        scene.build.push(Link {
            target: id,
            local_to_parent: IDENTITY,
            printable: true,
            uuid: None,
            part_number: None,
        });
        keys.push(format!("stl#{id}"));
        Ok(())
    };
    let is_binary = bytes.get(80..84).is_some_and(|b| {
        84 + 50 * u32::from_le_bytes(b.try_into().unwrap()) as u64 == bytes.len() as u64
    });
    if is_binary {
        if bytes[84..].chunks_exact(50).any(|f| f[48..] != [0, 0])
            || bytes[..80]
                .windows(6)
                .any(|s| s.eq_ignore_ascii_case(b"COLOR="))
        {
            info.source_only
                .insert("STL attribute words or header color".into());
        }
        add(None, bytes)?;
    } else {
        // Preserve the boundaries and names of multiple ASCII solid blocks.
        let mut begin = None;
        let mut cursor = 0;
        for s in std::str::from_utf8(bytes)?.split_inclusive('\n') {
            let text = s.trim();
            let word = text.split_whitespace().next();
            match word {
                Some("solid") if begin.is_none() => {
                    let name = text["solid".len()..].trim();
                    begin = Some((cursor, (!name.is_empty()).then(|| name.to_owned())));
                }
                Some("endsolid") => {
                    let (start, name) = begin.take().context("missing solid")?;
                    add(name, &bytes[start..cursor + s.len()])?;
                }
                None => {}
                _ => ensure!(begin.is_some(), "record outside STL solid"),
            }
            cursor += s.len();
        }
        ensure!(begin.is_none(), "truncated STL");
    }
    info.notes.insert(
        "millimetre scale supplied by caller, STL header and stored normals remain in source only"
            .into(),
    );
    Ok((scene, keys, info))
}

fn escape(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('"', "&quot;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
}
fn field(s: &mut String, key: &str, value: Option<&str>) -> Result<()> {
    if let Some(value) = value {
        xml_text(value)?;
        write!(s, " {key}=\"{}\"", escape(value))?;
    }
    Ok(())
}

fn put_link(s: &mut String, kind: &str, l: &Link) -> Result<()> {
    write!(s, "<{kind} objectid=\"{}\"", l.target + 1)?;
    field(s, "p:UUID", l.uuid.as_deref())?;
    field(s, "partnumber", l.part_number.as_deref())?;
    if !l.printable {
        s.push_str(" printable=\"0\"");
    }
    if l.local_to_parent != IDENTITY {
        s.push_str(" transform=\"");
        for i in 0..12 {
            if i > 0 {
                s.push(' ');
            }
            write!(s, "{}", l.local_to_parent[i % 3][i / 3])?;
        }
        s.push('"');
    }
    s.push_str("/>");
    Ok(())
}
fn put_object(s: &mut String, id: usize, o: &Object) -> Result<()> {
    write!(s, "<object id=\"{id}\" type=\"model\"")?;
    field(s, "name", o.name.as_deref())?;
    field(s, "p:UUID", o.uuid.as_deref())?;
    field(s, "partnumber", o.part_number.as_deref())?;
    if let Some([g, i]) = o.material {
        write!(s, " pid=\"{}\" pindex=\"{i}\"", g + 1)?;
    }
    s.push('>');
    if o.components.is_empty() {
        s.push_str("<mesh><vertices>");
        for [x, y, z] in &o.vertices_mm {
            write!(s, "<vertex x=\"{x}\" y=\"{y}\" z=\"{z}\"/>")?;
            ensure!(s.len() <= XML_LIMIT, "model exceeds XML budget");
        }
        s.push_str("</vertices><triangles>");
        for (i, [a, b, c]) in o.triangles.iter().enumerate() {
            write!(s, "<triangle v1=\"{a}\" v2=\"{b}\" v3=\"{c}\"")?;
            if let Some([g, x, y, z]) = o.paint.get(&i) {
                write!(s, " pid=\"{}\" p1=\"{x}\" p2=\"{y}\" p3=\"{z}\"", g + 1)?;
            }
            s.push_str("/>");
            ensure!(s.len() <= XML_LIMIT, "model exceeds XML budget");
        }
        s.push_str("</triangles></mesh>");
    } else {
        s.push_str("<components>");
        for link in &o.components {
            put_link(s, "component", link)?;
        }
        s.push_str("</components>");
    }
    s.push_str("</object>");
    Ok(())
}

fn to_3mf(scene: &Scene) -> Result<Vec<u8>> {
    let mut s = format!(
        r#"<?xml version="1.0" encoding="UTF-8"?><model xmlns="{CORE}" xmlns:m="{MATERIAL}" xmlns:p="{PRODUCTION}" unit="millimeter" xml:lang="en-US"><resources>"#
    );
    for index in scene.order()? {
        let n = index + 1;
        match &scene.resources[index] {
            Resource::Object(o) => put_object(&mut s, n, o)?,
            Resource::BaseMaterials(group) => {
                write!(s, "<basematerials id=\"{n}\">")?;
                for (name, c) in group {
                    write!(s, "<base name=\"{}\" displaycolor=\"{c}\"/>", escape(name))?;
                }
                s.push_str("</basematerials>");
            }
            Resource::ColorGroup(group) => {
                write!(s, "<m:colorgroup id=\"{n}\">")?;
                for c in group {
                    write!(s, "<m:color color=\"{c}\"/>")?;
                }
                s.push_str("</m:colorgroup>");
            }
        }
    }
    s.push_str("</resources><build");
    field(&mut s, "p:UUID", scene.build_uuid.as_deref())?;
    s.push('>');
    for l in &scene.build {
        put_link(&mut s, "item", l)?;
    }
    s.push_str("</build></model>");
    ensure!(s.len() + 2048 <= XML_LIMIT, "3MF model too large");
    let types = r#"<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>"#;
    let rels = r#"<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Id="main" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel" Target="/3D/3dmodel.model"/></Relationships>"#;
    let mut zip = ZipWriter::new(Cursor::new(Vec::new()));
    let options = SimpleFileOptions::default()
        .compression_method(zip::CompressionMethod::Deflated)
        .last_modified_time(zip::DateTime::default());
    for (name, content) in [
        ("[Content_Types].xml", types),
        ("_rels/.rels", rels),
        (MODEL_PATH, &s),
    ] {
        zip.start_file(name, options)?;
        zip.write_all(content.as_bytes())?;
    }
    Ok(zip.finish()?.into_inner())
}

fn normal([a, b, c]: Triangle) -> Point {
    cross(sub(b, a), sub(c, a))
}
fn to_stl(scene: &Scene, triangles: usize) -> Result<(Vec<u8>, f64)> {
    let mut bytes = Vec::with_capacity(84 + 50 * triangles);
    bytes.extend_from_slice(b"Redwood mesh. Coordinates in mm.");
    bytes.resize(80, 0);
    bytes.extend_from_slice(&(triangles as u32).to_le_bytes());
    scene.placed(|tri| {
        let rounded = tri.map(|v| v.map(|x| x as f32 as f64));
        let n = normal(rounded);
        let old = normal(tri);
        let len = dot(n, n).sqrt();
        ensure!(
            dot(n, old) > 0. || (len == 0. && dot(old, old) == 0.),
            "binary STL rounding would collapse or flip a face"
        );
        let unit = if len == 0. {
            [0.; 3]
        } else {
            n.map(|x| x / len)
        };
        for v in unit.into_iter().chain(rounded.into_iter().flatten()) {
            bytes.extend_from_slice(&(v as f32).to_le_bytes());
        }
        bytes.extend_from_slice(&[0u8; 2]);
        Ok(())
    })?;
    let mut decoded = stl_triangles(&bytes)?;
    let mut max = 0_f64;
    scene.placed(|a| {
        let b = decoded.next().context("truncated STL")?;
        for (p, q) in a.into_iter().zip(b) {
            let d = sub(p, q);
            max = max.max(dot(d, d).sqrt());
        }
        Ok(())
    })?;
    ensure!(
        decoded.next().is_none() && max <= STL_TOLERANCE_MM,
        "binary STL exceeds vertex error tolerance, measured {max} mm"
    );
    drop(decoded);
    Ok((bytes, max))
}

fn format_name(s: &str) -> Result<&'static str> {
    if s.eq_ignore_ascii_case("stl") {
        Ok("stl")
    } else if s.eq_ignore_ascii_case("3mf") {
        Ok("3mf")
    } else {
        bail!("expected stl or 3mf")
    }
}

/// Import geometry without ever inferring a length unit from STL coordinates.
pub fn encode(source: &Path, bytes: &[u8], assume_mm: bool) -> Result<(Vec<u8>, Source)> {
    ensure!(bytes.len() as u64 <= FILE_LIMIT, "mesh input too large");
    let extension = source
        .extension()
        .and_then(|x| x.to_str())
        .context("missing mesh format")?;
    let format = format_name(extension)?;
    let (scene, origin_keys, info) = match format {
        "stl" => from_stl(bytes, assume_mm)?,
        _ => from_3mf(bytes)?,
    };
    let source = scene.summary(format, digest(bytes), info)?;
    let value = Payload {
        schema: VERSION.into(),
        source,
        origin_keys,
        scene,
    };
    let payload = serde_json::to_vec(&value)?;
    ensure!(
        payload.len() <= PAYLOAD_LIMIT,
        "portable mesh payload too large"
    );
    Ok((payload, value.source))
}

fn decode(payload: &[u8]) -> Result<Payload> {
    ensure!(
        payload.len() <= PAYLOAD_LIMIT,
        "portable mesh payload too large"
    );
    let data: Payload = serde_json::from_slice(payload)?;
    let src = &data.source;
    ensure!(
        data.schema == VERSION && data.origin_keys.len() == data.scene.resources.len(),
        "unexpected mesh schema or inventory"
    );
    ensure!(
        src.source_sha256.len() == 64 && src.source_sha256.bytes().all(|b| b.is_ascii_hexdigit()),
        "invalid mesh source hash"
    );
    let facts = data.scene.summary(
        format_name(&src.format)?,
        src.source_sha256.clone(),
        Summary {
            units: src.part_units.clone(),
            source_only: src.source_only.clone(),
            notes: src.notes.clone(),
            extruders: src.slicer_extruders.clone(),
            painted_faces: src.painted_faces,
        },
    )?;
    ensure!(&facts == src, "inconsistent mesh inventory");
    Ok(data)
}

/// Conversions check placed vertices and face ordering. They cannot certify
/// manifoldness, material strength, enclosed volume or printability.
pub fn emit(payload: &[u8], target: &str, allow_lossy: bool) -> Result<(Vec<u8>, Check)> {
    let as_assembly = target.eq_ignore_ascii_case("3mf-assembly");
    let target = if as_assembly {
        "3mf"
    } else {
        format_name(target)?
    };
    let mut data = decode(payload)?;
    let src = &data.source;
    let mut losses = src.source_only.clone();
    let mut notices = src.notes.clone();
    if as_assembly {
        data.scene.group_build_items()?;
        losses.insert(format!(
            "{} separate build items become components of one assembly",
            src.build_items
        ));
        notices.insert("relative placements preserved. Importers may move the entire assembly onto the build plate".into());
    }
    let scene = &data.scene;
    if !src.slicer_extruders.is_empty() {
        losses.insert("slicer extruder assignments".into());
    }
    if src.painted_faces != 0 {
        losses.insert(format!("vendor paint on {} triangles", src.painted_faces));
    }
    if target == "stl" {
        ensure!(
            src.nonprintable_items == 0,
            "refusing to turn nonprintable build items into STL geometry"
        );
        notices.insert("STL has no unit field. Interpret all coordinates as millimetres".into());
        notices.insert(
            "triangle coordinates are rounded to binary32 and normals are recomputed".into(),
        );
        if src.instances != 1
            || src.component_definitions != 0
            || scene.build.iter().any(|l| l.local_to_parent != IDENTITY)
        {
            losses.insert(
                "occurrence identities and placements are baked into triangle coordinates".into(),
            );
        }
        if src.unplaced_objects > 0 {
            losses.insert("unplaced resource definitions".into());
        }
        if src.palette_count > 0 {
            losses.insert("material and color assignments".into());
        }
        if scene.resources.iter().any(|r|matches!(r,Resource::Object(o) if o.uuid.is_some()||o.name.is_some()||o.part_number.is_some())) ||
            scene.build.iter().any(|l|l.uuid.is_some() || l.part_number.is_some()) || scene.build_uuid.is_some() {
            losses.insert("object names, part numbers or UUIDs".into());
        }
        if src.format == "3mf" {
            notices.insert("STL has no index table. Vertices are repeated per triangle".into());
        }
    }
    ensure!(
        allow_lossy || losses.is_empty(),
        "explicit --allow-lossy required for {target}: {losses:?}"
    );
    notices.insert("surface transfer only. No solid volume or manufacturing certification".into());
    let (bytes, max_vertex_error_mm, tolerance_mm) = if target == "3mf" {
        let bytes = to_3mf(scene)?;
        // Reparse every emitted member and compare the normalized graph, including
        // face indices, colors, names, printability, links and placements.
        let (decoded, _, readback) = from_3mf(&bytes)?;
        ensure!(
            readback.source_only.is_empty() && decoded == *scene,
            "3MF readback disagrees with the mesh payload"
        );
        scene.placed(|_| Ok(()))?;
        notices.insert("resource IDs are local to the new 3MF package".into());
        (bytes, 0., 0.)
    } else {
        let (bytes, error) = to_stl(scene, src.placed_triangles)?;
        (bytes, error, STL_TOLERANCE_MM)
    };
    let check = Check {
        format: target.into(),
        as_assembly,
        output_sha256: digest(&bytes),
        units: "mm".into(),
        triangles: src.placed_triangles,
        max_vertex_error_mm,
        tolerance_mm,
        graph_preserved: target == "3mf" && !as_assembly,
        losses,
        notices,
    };
    Ok((bytes, check))
}
