//! Rigid, document-local FreeCAD assembly instances. Read only the document
//! and, when present, the GUI visibility map. Shape files are identified by
//! archive member name and remain unopened here.
use anyhow::{Context, Result, ensure};
use roxmltree::{Document, Node, ParsingOptions};
use std::{
    collections::{BTreeMap, BTreeSet},
    io::{Cursor, Read},
};
use zip::ZipArchive;

type Pose = [[f64; 4]; 3];
type N<'a> = Node<'a, 'a>;
type Map<'a> = BTreeMap<&'a str, N<'a>>;
const ID: Pose = [[1., 0., 0., 0.], [0., 1., 0., 0.], [0., 0., 1., 0.]];
const BODY: &str = "PartDesign::Body";
const PART: &str = "App::Part";
const LINK: &str = "App::Link";

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Item {
    /// Name of the originating Body, including when reached through a link.
    pub object: String,
    /// Part containers followed by the instance's own object name.
    pub path: Vec<String>,
    /// Left multiply points from the saved BREP in homogeneous coordinates.
    pub placement: Pose,
    /// Expected native BREP root placement, applied before placement.
    pub shape_placement: Pose,
    pub shape: String,
}

fn one<T>(mut it: impl Iterator<Item = T>) -> Result<T> {
    let v = it.next().context("missing layout entry")?;
    ensure!(it.next().is_none(), "ambiguous layout entry");
    Ok(v)
}
fn child<'a>(n: N<'a>, tag: &str) -> Result<N<'a>> {
    one(n.children().filter(|c| c.has_tag_name(tag))).with_context(|| format!("expected one {tag}"))
}
fn attr<'a>(n: N<'a>, key: &str) -> Result<&'a str> {
    n.attribute(key)
        .with_context(|| format!("missing attribute {key}"))
}
fn prop<'a>(obj: N<'a>, key: &str, kind: &str) -> Result<N<'a>> {
    let p = one(child(obj, "Properties")?
        .children()
        .filter(|c| c.has_tag_name("Property") && c.attribute("name") == Some(key)))
    .with_context(|| format!("expected one {key}"))?;
    ensure!(attr(p, "type")? == kind, "unexpected {key} property type");
    Ok(p)
}
fn field<'a>(obj: N<'a>, key: &str, kind: &str, tag: &str) -> Result<N<'a>> {
    let p = one(prop(obj, key, kind)?.children().filter(Node::is_element))?;
    ensure!(p.has_tag_name(tag), "incorrect value for {key}");
    Ok(p)
}
fn boolean(n: N<'_>, key: &str) -> Result<bool> {
    Ok(attr(field(n, key, "App::PropertyBool", "Bool")?, "value")?.parse()?)
}
fn link<'a>(n: N<'a>, key: &str) -> Result<&'a str> {
    attr(field(n, key, "App::PropertyLink", "Link")?, "value")
}
fn links<'a>(n: N<'a>, key: &str) -> Result<Vec<&'a str>> {
    let l = field(n, key, "App::PropertyLinkList", "LinkList")?;
    let mut result = Vec::new();
    for entry in l.children().filter(Node::is_element) {
        ensure!(entry.has_tag_name("Link"), "unexpected link list element");
        result.push(attr(entry, "value")?);
    }
    ensure!(
        result.len() == attr(l, "count")?.parse::<usize>()?,
        "link count changed"
    );
    Ok(result)
}
fn records<'a>(doc: &'a Document<'_>, list: &str, tag: &str) -> Result<Map<'a>> {
    let all = child(doc.root_element(), list)?;
    let mut out = BTreeMap::new();
    for n in all.children().filter(Node::is_element) {
        if list == "Objects" && n.has_tag_name("ObjectDeps") {
            continue;
        }
        ensure!(n.has_tag_name(tag), "unexpected {list} member");
        let name = attr(n, "name")?;
        ensure!(
            (1..=128).contains(&name.len())
                && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
                && out.insert(name, n).is_none(),
            "invalid or repeated object in {list}"
        );
    }
    ensure!(
        (1..=4096).contains(&out.len()) && out.len() == attr(all, "Count")?.parse::<usize>()?,
        "{list} count mismatch"
    );
    Ok(out)
}
fn num(n: N<'_>, key: &str) -> Result<f64> {
    let value = attr(n, key)?.parse::<f64>()?;
    ensure!(value.abs() < 1e9, "invalid placement number");
    Ok(value)
}
fn pose(obj: N<'_>, key: &str) -> Result<Pose> {
    let n = field(obj, key, "App::PropertyPlacement", "PropertyPlacement")?;
    let [x, y, z, w] = [num(n, "Q0")?, num(n, "Q1")?, num(n, "Q2")?, num(n, "Q3")?];
    ensure!(
        (x * x + y * y + z * z + w * w - 1.).abs() < 1e-12,
        "non-unit placement quaternion"
    );
    let (s, c) = (num(n, "A")? / 2.).sin_cos();
    let sign = if w * c + s * (x * num(n, "Ox")? + y * num(n, "Oy")? + z * num(n, "Oz")?) < 0. {
        -1.
    } else {
        1.
    };
    ensure!(
        (w - sign * c).abs() < 1e-8
            && (x - sign * s * num(n, "Ox")?).abs() < 1e-8
            && (y - sign * s * num(n, "Oy")?).abs() < 1e-8
            && (z - sign * s * num(n, "Oz")?).abs() < 1e-8,
        "inconsistent placement encodings"
    );
    Ok([
        [
            1. - 2. * (y * y + z * z),
            2. * (x * y - z * w),
            2. * (x * z + y * w),
            num(n, "Px")?,
        ],
        [
            2. * (x * y + z * w),
            1. - 2. * (x * x + z * z),
            2. * (y * z - x * w),
            num(n, "Py")?,
        ],
        [
            2. * (x * z - y * w),
            2. * (y * z + x * w),
            1. - 2. * (x * x + y * y),
            num(n, "Pz")?,
        ],
    ])
}
fn mul(a: Pose, b: Pose) -> Pose {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let r = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
            if j == 3 { r + a[i][3] } else { r }
        })
    })
}
fn inverse(a: Pose) -> Pose {
    std::array::from_fn(|i| {
        [
            a[0][i],
            a[1][i],
            a[2][i],
            -(a[0][i] * a[0][3] + a[1][i] * a[1][3] + a[2][i] * a[2][3]),
        ]
    })
}
fn same(a: Pose, b: Pose) -> bool {
    a.iter()
        .flatten()
        .zip(b.iter().flatten())
        .all(|(x, y)| (x - y).abs() < 1e-12)
}
fn reference<'a>(o: N<'a>, key: &str) -> Result<&'a str> {
    let n = field(o, key, "App::PropertyXLink", "XLink")?;
    ensure!(
        n.attributes().len() == 3
            && attr(n, "file")?.is_empty()
            && attr(n, "stamp")?.is_empty()
            && !n.children().any(|c| c.is_element()),
        "external or partial link"
    );
    attr(n, "name")
}
fn instance<'a>(o: N<'a>) -> Result<(&'a str, Pose)> {
    let scale = field(o, "ScaleVector", "App::PropertyVector", "PropertyVector")?;
    ensure!(
        num(field(o, "Scale", "App::PropertyFloat", "Float")?, "value")? == 1.
            && num(scale, "valueX")? == 1.
            && num(scale, "valueY")? == 1.
            && num(scale, "valueZ")? == 1.,
        "scaled link"
    );
    let p = pose(o, "LinkPlacement")?;
    ensure!(
        same(p, pose(o, "Placement")?)
            && !boolean(o, "LinkTransform")?
            && !boolean(o, "LinkClaimChild")?
            && boolean(o, "ShowElement")?,
        "unsupported link placement or ownership"
    );
    ensure!(
        attr(
            field(
                o,
                "ElementCount",
                "App::PropertyIntegerConstraint",
                "Integer"
            )?,
            "value"
        )? == "0"
            && links(o, "ElementList")?.is_empty()
            && attr(
                field(o, "VisibilityList", "App::PropertyBoolList", "BoolList")?,
                "value"
            )?
            .is_empty(),
        "link arrays are unsupported"
    );
    ensure!(
        attr(
            field(o, "LinkCopyOnChange", "App::PropertyEnumeration", "Integer")?,
            "value"
        )? == "0"
            && !boolean(o, "LinkCopyOnChangeTouched")?
            && link(o, "LinkCopyOnChangeGroup")?.is_empty()
            && reference(o, "LinkCopyOnChangeSource")?.is_empty()
            && attr(
                field(o, "LinkExecute", "App::PropertyString", "String")?,
                "value"
            )?
            .is_empty(),
        "active link overrides"
    );
    Ok((reference(o, "LinkedObject")?, p))
}
fn geometry(kind: &str) -> bool {
    matches!(
        kind,
        "PartDesign::Hole"
            | "PartDesign::Pocket"
            | "PartDesign::Pad"
            | "PartDesign::PolarPattern"
            | "PartDesign::Fillet"
            | "PartDesign::Revolution"
            | "PartDesign::Groove"
            | "Sketcher::SketchObject"
    )
}
fn read(zip: &mut ZipArchive<Cursor<&[u8]>>, name: &str) -> Result<String> {
    let mut s = String::new();
    let f = zip.by_name(name)?;
    let bound = 16 << 20;
    ensure!(f.size() <= bound, "oversized layout metadata");
    f.take(bound + 1).read_to_string(&mut s)?;
    ensure!(s.len() <= bound as usize, "oversized inflated metadata");
    Ok(s)
}
fn xml(s: &str) -> Result<Document<'_>> {
    let doc = Document::parse_with_options(
        s,
        ParsingOptions {
            nodes_limit: 250_000,
            ..Default::default()
        },
    )?;
    ensure!(
        doc.root_element().has_tag_name("Document"),
        "unexpected XML root"
    );
    Ok(doc)
}

pub(super) fn layout(bytes: &[u8], target: &str, stock_feature: &str) -> Result<Vec<Item>> {
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    ensure!(
        !zip.has_duplicate_names() && zip.len() <= 8192,
        "invalid FreeCAD inventory"
    );
    let source = read(&mut zip, "Document.xml")?;
    let doc = xml(&source)?;
    let classes = records(&doc, "Objects", "Object")?;
    let data = records(&doc, "ObjectData", "Object")?;
    ensure!(classes.keys().eq(data.keys()), "object records disagree");
    let kinds = classes
        .iter()
        .map(|(&name, &n)| Ok((name, attr(n, "type")?)))
        .collect::<Result<BTreeMap<_, _>>>()?;
    ensure!(kinds.get(target) == Some(&BODY), "missing target Body");
    let mut visible = BTreeMap::new();
    for (&name, &obj) in &data {
        visible.insert(name, boolean(obj, "Visibility")?);
    }
    if zip.index_for_name("GuiDocument.xml").is_some() {
        let s = read(&mut zip, "GuiDocument.xml")?;
        let gui = xml(&s)?;
        let providers = records(&gui, "ViewProviderData", "ViewProvider")?;
        ensure!(providers.keys().eq(data.keys()), "incomplete GUI map");
        for (name, n) in providers {
            ensure!(
                visible[name] == boolean(n, "Visibility")?,
                "conflicting visibility for {name}"
            );
            if kinds[name] == BODY {
                ensure!(
                    attr(
                        field(n, "DisplayModeBody", "App::PropertyEnumeration", "Integer")?,
                        "value"
                    )? == "0",
                    "unsupported Body display mode"
                );
            }
        }
    }
    let mut parents = BTreeMap::new();
    let mut features = BTreeSet::new();
    let mut bodies = BTreeMap::new();
    let mut links_by_name = BTreeMap::new();
    let mut parts = BTreeMap::new();
    let shape = |name: &str| -> Result<String> {
        let obj = *data.get(name).context("missing shape owner")?;
        let n = child(prop(obj, "Shape", "Part::PropertyPartShape")?, "Part")?;
        let f = attr(n, "file")?;
        ensure!(
            f == format!("{name}.Shape.brp") && zip.index_for_name(f).is_some(),
            "missing or unowned stock shape"
        );
        Ok(f.to_owned())
    };
    for (&name, &obj) in &data {
        match kinds[name] {
            PART => {
                parts.insert(name, pose(obj, "Placement")?);
                for member in links(obj, "Group")? {
                    let kind = *kinds.get(member).context("missing Part member")?;
                    ensure!(
                        matches!(kind, PART | BODY | LINK | "Spreadsheet::Sheet")
                            && parents.insert(member, name).is_none(),
                        "invalid or multiply placed Part member"
                    );
                }
            }
            BODY => {
                let members = links(obj, "Group")?;
                for &member in &members {
                    ensure!(
                        kinds.get(member).is_some_and(|k| geometry(k)) && features.insert(member),
                        "unowned or multiply used Body feature"
                    );
                }
                let tip = link(obj, "Tip")?;
                ensure!(
                    members.last() == Some(&tip)
                        && link(obj, "BaseFeature")?.is_empty()
                        && !boolean(obj, "AllowCompound")?,
                    "unsupported Body representation"
                );
                let mut file = shape(name)?;
                let intrinsic = pose(obj, "Placement")?;
                if name == target {
                    ensure!(
                        members.contains(&stock_feature)
                            && stock_feature != tip
                            && link(data[tip], "BaseFeature")? == stock_feature,
                        "expected tip's immediate stock"
                    );
                    let stock = data[stock_feature];
                    ensure!(
                        same(pose(stock, "Placement")?, ID)
                            && !boolean(stock, "Suppressed")?
                            && !boolean(data[tip], "Suppressed")?,
                        "misplaced or suppressed target stock"
                    );
                    file = shape(stock_feature)?;
                }
                bodies.insert(name, (file, intrinsic));
            }
            LINK => {
                links_by_name.insert(name, instance(obj)?);
            }
            k if geometry(k)
                || matches!(
                    k,
                    "App::Origin"
                        | "App::Point"
                        | "App::Line"
                        | "App::Plane"
                        | "Spreadsheet::Sheet"
                        | "TechDraw::DrawPage"
                        | "TechDraw::DrawProjGroup"
                        | "TechDraw::DrawProjGroupItem"
                        | "TechDraw::DrawSVGTemplate"
                        | "TechDraw::DrawViewAnnotation"
                        | "TechDraw::DrawViewDimension"
                        | "TechDraw::DrawViewImage"
                ) => {}
            _ => anyhow::bail!("unsupported assembly object class"),
        }
    }
    ensure!(
        kinds
            .iter()
            .all(|(&name, &k)| !geometry(k) || features.contains(name)),
        "unassigned geometric feature"
    );
    let context = |name: &str| -> Result<(Vec<String>, Pose, bool)> {
        let mut path = vec![name.to_owned()];
        let mut m = ID;
        let mut shown = visible[name];
        let mut next = parents.get(name);
        while let Some(&part) = next {
            ensure!(path.len() <= 64, "cyclic or excessive Part nesting");
            shown &= visible[part];
            path.push(part.to_owned());
            m = mul(parts[part], m);
            next = parents.get(part);
        }
        path.reverse();
        Ok((path, m, shown))
    };
    for name in parts.keys() {
        context(name)?;
    }
    let mut out = Vec::new();
    for (&name, (shape, own)) in &bodies {
        let (path, outer, shown) = context(name)?;
        ensure!(shown || name != target, "hidden target Body");
        if shown {
            // A Body cache includes its own Placement. A local feature
            // cache instead needs its Body's placement applied once.
            let placement = if name == target {
                mul(outer, *own)
            } else {
                outer
            };
            out.push(Item {
                object: name.to_owned(),
                path,
                placement,
                shape_placement: if name == target { ID } else { *own },
                shape: shape.clone(),
            });
        }
    }
    for (name, (body, place)) in links_by_name {
        let (shape, own) = bodies.get(body).context("link must name a local Body")?;
        ensure!(
            body != target && context(body)?.2,
            "unsupported linked target or hidden source"
        );
        let (path, outer, shown) = context(name)?;
        if shown {
            // LinkTransform=false replaces the source Body's Placement.
            out.push(Item {
                object: body.to_owned(),
                path,
                placement: mul(mul(outer, place), inverse(*own)),
                shape_placement: *own,
                shape: shape.clone(),
            });
        }
    }
    out.sort_by(|a, b| a.path.cmp(&b.path));
    Ok(out)
}
