//! A closed subset of Assembly4's placement equations. Identifiers resolve
//! through actual XLink bindings, never through labels or filename similarity.
use super::*;
use roxmltree::{Document, Node};
use std::ops::Range;

type Item<'a> = Node<'a, 'a>;
type Span = Range<usize>;
pub(super) type Patches = Vec<(Span, String)>;
pub(super) struct Spans {
    offset: Fields,
    placement: [Fields; 2],
}
struct Fields {
    values: BTreeMap<String, Span>,
}

fn one<'a>(mut nodes: impl Iterator<Item = Item<'a>>, label: &str) -> Result<Item<'a>> {
    let found = nodes.next().with_context(|| format!("missing {label}"))?;
    ensure!(nodes.next().is_none(), "duplicate {label}");
    Ok(found)
}
pub(super) fn child<'a>(n: Item<'a>, tag: &str) -> Result<Item<'a>> {
    one(n.children().filter(|x| x.has_tag_name(tag)), tag)
}
pub(super) fn attr<'a>(n: Item<'a>, key: &str) -> Result<&'a str> {
    n.attribute(key)
        .with_context(|| format!("missing {key} on {}", n.tag_name().name()))
}
pub(super) fn number(n: Item<'_>, key: &str) -> Result<f64> {
    let x = attr(n, key)?.parse::<f64>()?;
    ensure!(x.is_finite(), "non-finite {key}");
    Ok(x)
}
pub(super) fn property<'a>(object: Item<'a>, key: &str) -> Result<Item<'a>> {
    one(
        child(object, "Properties")?
            .children()
            .filter(|x| x.has_tag_name("Property") && x.attribute("name") == Some(key)),
        key,
    )
}
fn data<'a>(object: Item<'a>, key: &str, tag: &str) -> Result<Item<'a>> {
    child(property(object, key)?, tag)
}
fn value<'a>(object: Item<'a>, key: &str, tag: &str) -> Result<&'a str> {
    attr(data(object, key, tag)?, "value")
}
fn string<'a>(object: Item<'a>, key: &str) -> Result<&'a str> {
    value(object, key, "String")
}
pub(super) fn identifier(name: &str) -> Result<&str> {
    ensure!(
        !name.is_empty() && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'),
        "expected an internal name, got {name:?}"
    );
    Ok(name)
}

fn pose(obj: Item<'_>, name: &str) -> Result<(Pose, Vector, f64, Fields)> {
    let p = property(obj, name)?;
    ensure!(
        attr(p, "type")? == "App::PropertyPlacement",
        "unexpected type for {name}"
    );
    let n = child(p, "PropertyPlacement")?;
    let [x, y, z, a, b, c, d, ang, ox, oy, oz] = [
        "Px", "Py", "Pz", "Q0", "Q1", "Q2", "Q3", "A", "Ox", "Oy", "Oz",
    ]
    .map(|k| number(n, k));
    let axis = [ox?, oy?, oz?];
    let radians = ang?;
    let v = Pose {
        mm: [x?, y?, z?],
        xyzw: [a?, b?, c?, d?],
    }
    .checked(axis, radians)?;
    let fields = Fields {
        values: n
            .attributes()
            .map(|a| (a.name().to_owned(), a.range_value()))
            .collect(),
    };
    Ok((v, axis, radians.to_degrees(), fields))
}

impl Fields {
    fn write(&self, before: Pose, after: Pose, axis: Option<(Vector, f64)>, patches: &mut Patches) {
        let mut write = |key: &str, v: f64| patches.push((self.values[key].clone(), v.to_string()));
        for (i, key) in ["Px", "Py", "Pz"].iter().enumerate() {
            if before.mm[i] != after.mm[i]
                && (axis.is_some() || (before.mm[i] - after.mm[i]).abs() > 1e-12)
            {
                write(key, after.mm[i]);
            }
        }
        if before.error(after).1 > 1e-12 {
            let (axis, radians) = axis.unwrap_or_else(|| after.to_axis());
            for (key, v) in ["Q0", "Q1", "Q2", "Q3"].into_iter().zip(after.xyzw) {
                write(key, v);
            }
            write("A", radians);
            for (key, v) in ["Ox", "Oy", "Oz"].into_iter().zip(axis) {
                write(key, v);
            }
        }
    }
}

impl Spans {
    pub(super) fn apply(&self, before: &Occurrence, after: &Occurrence, patches: &mut Patches) {
        self.offset.write(
            before.offset,
            after.offset,
            Some((after.axis, after.angle_deg.to_radians())),
            patches,
        );
        for fields in &self.placement {
            fields.write(before.saved, after.evaluated, None, patches);
        }
    }
}

#[derive(Default)]
pub(super) struct File {
    label: String,
    modified: String,
    objects: BTreeMap<String, String>,
    groups: BTreeMap<String, BTreeSet<String>>,
    transformed: BTreeSet<String>,
    frames: BTreeMap<String, Frame>,
    aliases: BTreeMap<String, (String, f64)>,
    sheets: BTreeMap<String, String>,
    pub scripted: BTreeSet<String>,
    pub touched: usize,
    pub opaque: Vec<OpaqueReference>,
}

fn objects<'a>(root: Item<'a>) -> Result<BTreeMap<&'a str, Item<'a>>> {
    let mut out = BTreeMap::new();
    for n in child(root, "ObjectData")?
        .children()
        .filter(|x| x.has_tag_name("Object"))
    {
        ensure!(
            out.insert(attr(n, "name")?, n).is_none(),
            "duplicate object data"
        );
    }
    Ok(out)
}
pub(super) fn file(path: &str, xml: &str) -> Result<File> {
    let doc = Document::parse(xml)?;
    let root = doc.root_element();
    ensure!(
        root.has_tag_name("Document") && attr(root, "SchemaVersion")? == "4",
        "unsupported FreeCAD document schema"
    );
    let rows = objects(root)?;
    let mut file = File {
        label: string(root, "Label")?.into(),
        modified: string(root, "LastModifiedDate")?.into(),
        ..Default::default()
    };
    for n in child(root, "Objects")?
        .children()
        .filter(|x| x.has_tag_name("Object"))
    {
        let name = attr(n, "name")?;
        let kind = attr(n, "type")?;
        ensure!(
            n.attribute("Invalid").is_none_or(|s| s == "0"),
            "invalid native object {name}"
        );
        file.touched += usize::from(n.attribute("Touched") == Some("1"));
        ensure!(
            file.objects.insert(name.into(), kind.into()).is_none(),
            "duplicate object name"
        );
        let item = *rows.get(name).context("missing object data")?;
        if kind.contains("Python")
            || item
                .descendants()
                .any(|x| x.attribute("type") == Some("App::PropertyPythonObject"))
        {
            file.scripted.insert(name.into());
            for link in item.descendants().filter(|x| {
                x.has_tag_name("XLink") && x.attribute("file").is_some_and(|s| !s.is_empty())
            }) {
                let field = link
                    .ancestors()
                    .find(|x| x.has_tag_name("Property"))
                    .context("unowned scripted link")?;
                let raw = attr(link, "file")?;
                let Some(target_file) = dependencies::normalize(path, raw, 0).ok() else {
                    continue;
                };
                file.opaque.push(OpaqueReference {
                    owner: name.into(),
                    property: attr(field, "name")?.into(),
                    target_file,
                    target_object: attr(link, "name")?.into(),
                    subelement: link.attribute("sub").unwrap_or_default().into(),
                });
            }
        }
        match kind {
            "App::Part" => {
                if !pose(item, "Placement")?.0.agrees(Pose::IDENTITY) {
                    file.transformed.insert(name.into());
                }
                let mut members = BTreeSet::new();
                for link in data(item, "Group", "LinkList")?
                    .children()
                    .filter(|x| x.has_tag_name("Link"))
                {
                    ensure!(
                        members.insert(attr(link, "value")?.into()),
                        "repeated group member"
                    );
                }
                file.groups.insert(name.into(), members);
            }
            "PartDesign::CoordinateSystem" => {
                let support = property(item, "Support")?
                    .descendants()
                    .filter(|x| x.has_tag_name("Link"))
                    .map(|x| Ok((attr(x, "obj")?.to_owned(), attr(x, "sub")?.to_owned())))
                    .collect::<Result<Vec<_>>>()?;
                let frame = Frame {
                    file: path.into(),
                    name: name.into(),
                    label: string(item, "Label")?.into(),
                    placement: pose(item, "Placement")?.0,
                    support,
                };
                file.frames.insert(name.into(), frame);
            }
            "Spreadsheet::Sheet" => {
                let mut aliases = BTreeSet::new();
                let mut addresses = BTreeSet::new();
                file.sheets
                    .insert(name.into(), string(item, "Label")?.into());
                for c in item.descendants().filter(|x| x.has_tag_name("Cell")) {
                    ensure!(
                        addresses.insert(attr(c, "address")?.to_ascii_uppercase()),
                        "duplicate cell address"
                    );
                    let Some(key) = c.attribute("alias").filter(|s| !s.is_empty()) else {
                        continue;
                    };
                    ensure!(
                        aliases.insert(key.to_ascii_lowercase()),
                        "duplicate cell alias"
                    );
                    let content = attr(c, "content")?.trim();
                    let Some(literal) = content
                        .strip_prefix('=')
                        .unwrap_or(content)
                        .strip_suffix("mm")
                    else {
                        continue;
                    };
                    let Ok(value) = literal.trim().parse::<f64>() else {
                        continue;
                    };
                    ensure!(
                        value.is_finite() && c.attribute("displayUnit").is_none_or(str::is_empty),
                        "unsupported sheet unit or number"
                    );
                    let id = format!("{name}.{key}");
                    ensure!(
                        file.aliases
                            .insert(id, (attr(c, "address")?.into(), value))
                            .is_none(),
                        "duplicate alias {key}"
                    );
                }
            }
            _ => {}
        }
    }
    ensure!(
        file.objects.len() == rows.len(),
        "inconsistent FreeCAD inventory"
    );
    Ok(file)
}

struct Binding<'a> {
    docs: BTreeMap<&'a str, String>,
    objects: BTreeSet<(String, String)>,
    expressions: BTreeMap<&'a str, &'a str>,
}

fn reference(
    source: &str,
    n: Item<'_>,
    files: &BTreeMap<String, File>,
    warnings: &mut BTreeSet<String>,
) -> Result<String> {
    ensure!(
        n.attributes()
            .all(|a| matches!(a.name(), "file" | "name" | "stamp"))
            && n.children().all(|c| !c.is_element()),
        "unsupported external object modifier"
    );
    let raw = attr(n, "file")?;
    let path = dependencies::normalize(source, raw, 0)
        .map_err(|s| anyhow::anyhow!("{s:?} link to {raw}"))?;
    let file = files
        .get(&path)
        .with_context(|| format!("unresolved exact document {path}"))?;
    let stamp = attr(n, "stamp")?;
    if stamp != file.modified {
        warnings.insert(format!("{path} has saved revision {0}, referenced stamp {stamp}. Using the currently recorded frames.",file.modified));
    }
    ensure!(
        file.objects.contains_key(attr(n, "name")?),
        "missing referenced object in {path}"
    );
    Ok(path)
}

fn bindings<'a>(
    source: &str,
    link: Item<'a>,
    files: &BTreeMap<String, File>,
    warnings: &mut BTreeSet<String>,
) -> Result<Binding<'a>> {
    let engine = data(link, "ExpressionEngine", "ExpressionEngine")?;
    let refs = child(engine, "XLinks")?;
    let mut objects = BTreeSet::new();
    let mut paths = Vec::new();
    for x in refs.children().filter(|x| x.has_tag_name("XLink")) {
        let path = reference(source, x, files, warnings)?;
        ensure!(
            objects.insert((path.clone(), attr(x, "name")?.into())),
            "duplicate XLink"
        );
        paths.push(path);
    }
    let mut docs = BTreeMap::new();
    for binding in refs.children().filter(|x| x.has_tag_name("DocMap")) {
        let name = identifier(attr(binding, "name")?)?;
        let path = paths
            .get(attr(binding, "index")?.parse::<usize>()?)
            .context("bad DocMap index")?;
        ensure!(
            files[path].label == attr(binding, "label")?,
            "label changed on {path}"
        );
        ensure!(
            docs.insert(name, path.clone()).is_none(),
            "duplicate DocMap key"
        );
    }
    let mut expressions = BTreeMap::new();
    for x in engine.children().filter(|x| x.has_tag_name("Expression")) {
        ensure!(
            expressions
                .insert(attr(x, "path")?, attr(x, "expression")?)
                .is_none(),
            "duplicate expression"
        );
    }
    ensure!(
        objects.len() == attr(refs, "count")?.parse::<usize>()?
            && docs.len() == attr(refs, "docs")?.parse::<usize>()?
            && docs.values().collect::<BTreeSet<_>>() == paths.iter().collect::<BTreeSet<_>>()
            && docs.values().collect::<BTreeSet<_>>().len() == docs.len()
            && expressions.len() == attr(engine, "count")?.parse::<usize>()?,
        "inconsistent expression inventory"
    );
    Ok(Binding {
        docs,
        objects,
        expressions,
    })
}
fn named_frame(file: &File, component: &str, frame: &str) -> Result<Frame> {
    ensure!(
        !file.transformed.contains(component),
        "transformed owner of {frame}"
    );
    ensure!(
        file.groups
            .get(component)
            .is_some_and(|s| s.contains(frame)),
        "frame {frame} not owned by {component}"
    );
    let result = file
        .frames
        .get(frame)
        .with_context(|| format!("unknown coordinate system {frame}"))?;
    ensure!(
        result
            .support
            .iter()
            .all(|(obj, _)| file.objects.contains_key(obj)),
        "missing support object of {frame}"
    );
    Ok(result.clone())
}
fn term(text: &str) -> Result<&str> {
    text.strip_suffix(".Placement")
        .context("expected a Placement operand")
}
impl Binding<'_> {
    fn external(&self, text: &str) -> Result<(String, String)> {
        let (doc, frame) = term(text)?
            .split_once('#')
            .context("expected document#frame")?;
        let path = self
            .docs
            .get(doc)
            .context("unbound document identifier")?
            .clone();
        let item = (path, identifier(frame)?.into());
        ensure!(self.objects.contains(&item), "unbound coordinate system");
        Ok(item)
    }
    fn sheet(&self, expr: &str, files: &BTreeMap<String, File>) -> Result<Driven> {
        let (owner, alias) = expr.rsplit_once('.').context("expected sheet alias")?;
        identifier(alias)?;
        let (file, object) = one_match(self.objects.iter().filter(|(path, obj)| {
            let doc = &files[path];
            doc.sheets
                .get(obj)
                .is_some_and(|label| owner == format!("<<{}>>#<<{label}>>", doc.label))
        }))?;
        let key = format!("{object}.{alias}");
        let (address, mm) = files[file]
            .aliases
            .get(&key)
            .with_context(|| format!("expected literal mm alias {alias}"))?;
        Ok(Driven {
            file: file.clone(),
            object: object.clone(),
            alias: alias.into(),
            address: address.clone(),
            mm: *mm,
            expression: expr.into(),
        })
    }
}
fn one_match<T>(mut values: impl Iterator<Item = T>) -> Result<T> {
    let value = values.next().context("missing exact binding")?;
    ensure!(values.next().is_none(), "ambiguous binding");
    Ok(value)
}

pub(super) fn graph(
    source: &str,
    xml: &str,
    files: &BTreeMap<String, File>,
    warnings: &mut BTreeSet<String>,
) -> Result<(BTreeMap<String, Occurrence>, BTreeMap<String, Spans>)> {
    let doc = Document::parse(xml)?;
    let root = doc.root_element();
    let native = objects(root)?;
    let assembly = &files[source];
    let mut out = BTreeMap::new();
    let mut spans = BTreeMap::new();
    let mut components = BTreeMap::new();
    for (name, kind) in &assembly.objects {
        if kind == "App::Link" {
            let target = data(native[name.as_str()], "LinkedObject", "XLink")?;
            let file = reference(source, target, files, warnings)?;
            let object = attr(target, "name")?.to_owned();
            ensure!(
                files[&file].groups.contains_key(&object),
                "link is not to a named App::Part"
            );
            components.insert(name.clone(), (file, object));
        }
    }
    ensure!(
        !components.is_empty() && components.len() <= 4096,
        "expected an Assembly4 link graph"
    );
    let (owner, _) = one_match(
        assembly
            .groups
            .iter()
            .filter(|(_, members)| components.keys().all(|key| members.contains(key))),
    )?;
    ensure!(
        pose(native[owner.as_str()], "Placement")?
            .0
            .agrees(Pose::IDENTITY),
        "only root-local assemblies are supported"
    );
    for (name, (path, target)) in &components {
        let link = native[name.as_str()];
        identifier(name)?;
        ensure!(
            !assembly.scripted.contains(name),
            "scripted placement for {name}"
        );
        ensure!(
            string(link, "LinkExecute")?.is_empty()
                && value(link, "LinkTransform", "Bool")? == "false"
                && value(link, "ElementCount", "Integer")? == "0"
                && number(data(link, "Scale", "Float")?, "value")? == 1.,
            "unsupported link transform in {name}"
        );
        let scale = data(link, "ScaleVector", "PropertyVector")?;
        for key in ["valueX", "valueY", "valueZ"] {
            ensure!(number(scale, key)? == 1., "scaled link");
        }
        let assembly_type = string(link, "AssemblyType")?;
        ensure!(
            assembly_type == "Asm4EE"
                || (assembly_type.is_empty()
                    && string(link, "SolverId")? == "Placement::ExpressionEngine"),
            "unsupported solver for {name}"
        );
        let binding = bindings(source, link, files, warnings)?;
        let expr = *binding
            .expressions
            .get("Placement")
            .context("missing placement expression")?;
        let factors = expr.split('*').map(str::trim).collect::<Vec<_>>();
        let (parent, from, offset, inverse) = match factors.as_slice() {
            [reference, offset, inverse] => (
                None,
                named_frame(assembly, owner, identifier(term(reference)?)?)?,
                *offset,
                *inverse,
            ),
            [prefix, reference, offset, inverse] => {
                let parent = identifier(term(prefix)?)?;
                let (a, b) = components.get(parent).context("unbound parent link")?;
                let (file, frame) = binding.external(reference)?;
                ensure!(file == *a, "parent frame belongs to another document");
                (
                    Some(parent.to_owned()),
                    named_frame(&files[a], b, &frame)?,
                    *offset,
                    *inverse,
                )
            }
            _ => bail!("unexpected number of placement operands"),
        };
        ensure!(
            offset == "AttachmentOffset",
            "unsupported attachment driver"
        );
        let (base, exponent) = inverse
            .split_once('^')
            .context("missing child-frame inverse")?;
        ensure!(exponent.trim() == "-1", "invalid inverse");
        let (file, frame) = binding.external(base.trim())?;
        ensure!(file == *path, "child frame belongs to another document");
        let to = named_frame(&files[&file], target, &frame)?;
        let attached_to = format!(
            "{}#{}",
            parent.as_deref().unwrap_or("Parent Assembly"),
            from.name
        );
        ensure!(
            string(link, "AttachedTo")? == attached_to
                && string(link, "AttachedBy")? == format!("#{}", to.name),
            "stale attachment metadata on {name}"
        );
        let (offset, axis, angle_deg, offset_span) = pose(link, "AttachmentOffset")?;
        let (saved, _, _, placement) = pose(link, "Placement")?;
        let (linked, _, _, link_placement) = pose(link, "LinkPlacement")?;
        ensure!(
            saved.agrees(linked),
            "two saved placement properties disagree on {name}"
        );
        let driven_z = binding
            .expressions
            .get(".AttachmentOffset.Base.z")
            .map(|expr| binding.sheet(expr, files))
            .transpose()?;
        ensure!(
            binding.expressions.len() == 1 + usize::from(driven_z.is_some()),
            "unknown attachment expression in {name}"
        );
        let mut expected = BTreeSet::from([(to.file.clone(), to.name.clone())]);
        if parent.is_some() {
            expected.insert((from.file.clone(), from.name.clone()));
        }
        if let Some(driver) = &driven_z {
            expected.insert((driver.file.clone(), driver.object.clone()));
        }
        ensure!(
            binding.objects == expected,
            "unexpected expression references for {name}"
        );
        let occurrence = Occurrence {
            name: name.clone(),
            label: string(link, "Label")?.into(),
            component: target.clone(),
            parent,
            expression: expr.into(),
            from,
            to,
            driven_z,
            offset,
            axis,
            angle_deg,
            saved,
            evaluated: saved,
            residual_mm: 0.,
            residual_rad: 0.,
        };
        spans.insert(
            name.clone(),
            Spans {
                offset: offset_span,
                placement: [placement, link_placement],
            },
        );
        out.insert(name.clone(), occurrence);
    }
    Ok((out, spans))
}
