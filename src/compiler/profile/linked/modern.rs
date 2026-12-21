//! FreeCAD 26.3 stores persistent topological names and additional pad options.
//! A thickness-only edit keeps the names and maps intact. Check the attached
//! face against the maps *before* reusing them.
use super::*;

pub(super) const STRINGS: &str = "StringHasher.Table.txt";

pub(super) fn custom_enum(obj: Item<'_>, key: &str, expected: &str) -> Result<()> {
    let property = property(obj, key)?;
    let index = child(property, "Integer")?;
    let list = child(property, "CustomEnumList")?;
    let options = list
        .children()
        .filter(|v| v.has_tag_name("Enum"))
        .collect::<Vec<_>>();
    let selected = attr(index, "value")?.parse::<usize>()?;
    ensure!(
        attr(index, "CustomEnum")? == "true"
            && options.len() == attr(list, "count")?.parse::<usize>()?
            && selected == usize::from(expected == "Engine Plane")
            && options.len() == if key == "Operation" { 1 } else { 4 }
            && options.get(selected).and_then(|n| n.attribute("value")) == Some(expected),
        "unsupported {key}"
    );
    Ok(())
}

fn empty(list: Item<'_>) -> Result<bool> {
    Ok(attr(list, "count")? == "0" && !list.children().any(|n| n.is_element()))
}

/// Additional fields introduced since 0.19. The caller requires exactly the
/// 20 common FreeCAD fields and these 19 additions, with no duplicates.
pub(super) fn pad_option(pad: Item<'_>, key: &str) -> Result<bool> {
    Ok(match key {
        "AlongSketchNormal" => {
            let dir = prop(pad, "Direction", "PropertyVector")?;
            value(pad, key, "Bool")? == "true"
                && number(dir, "valueX")? == 0.
                && number(dir, "valueY")? == 0.
                && number(dir, "valueZ")? == 1.
        }
        "FuzzyTolerance" | "Offset2" | "StartOffset" | "TaperAngle" | "TaperAngle2" => {
            number(prop(pad, key, "Float")?, "value")? == 0.
        }
        "Operation" => {
            custom_enum(pad, key, "Union")?;
            empty(prop(pad, "Profile", "LinkSub")?)? && empty(prop(pad, "UpToFace", "LinkSub")?)?
        }
        "ReferenceAxis" | "StartReference" | "UpToFace2" => {
            let link = prop(pad, key, "LinkSub")?;
            attr(link, "value")?.is_empty() && empty(link)?
        }
        "ShapeMaterial" => prop(pad, key, "PropertyMaterial")?.has_attribute("uuid"),
        "SideType" | "StartType" | "Type2" => value(pad, key, "Integer")? == "0",
        "Suppressed" | "UseLegacyTaperDirection" => value(pad, key, "Bool")? == "false",
        "SuppressedShape" => true, // Checked as an empty BREP member.
        "UpToShape" | "UpToShape2" => empty(prop(pad, key, "LinkSubList")?)?,
        _ => false,
    })
}

pub(super) fn check_document<'a>(
    root: Item<'a>,
    types: &BTreeMap<&str, &str>,
    by_name: impl Fn(&str) -> Result<Item<'a>>,
    part: Item<'a>,
    body: Item<'a>,
    sketch: Item<'a>,
    plane: &str,
) -> Result<()> {
    ensure!(
        attr(root, "ProgramVersion")?.starts_with("26.3R")
            && attr(root, "StringHasher")? == "1"
            && attr(child(root, "StringHasher")?, "new")? == "1"
            && attr(child(root, "StringHasher2")?, "file")? == STRINGS
            && !root
                .descendants()
                .any(|n| n.attribute("name") == Some("Support")),
        "unsupported FreeCAD layer dialect"
    );
    let external = prop(sketch, "ExternalTypes", "IntegerList")?;
    ensure!(
        empty(prop(sketch, "ExternalGeometry", "LinkSubList")?)?
            && empty(prop(sketch, "Exports", "LinkList")?)?
            && attr(external, "count")? == "1"
            && attr(child(external, "I")?, "v")? == "0"
            && value(sketch, "MakeInternals", "Bool")? == "false"
            && number(prop(sketch, "ArcFitTolerance", "Float")?, "value")? == 0.,
        "unsupported linked sketch geometry"
    );
    // Each part/body origin now owns a distinct point in addition to axes and
    // planes. Both added origins and points have their own placement caches.
    let mut seen = BTreeSet::new();
    for owner in [part, body] {
        let name = value(owner, "Origin", "Link")?;
        let origin = by_name(name)?;
        ensure!(
            types.get(name) == Some(&"App::Origin") && seen.insert(name),
            "invalid origin"
        );
        placement(origin, "Placement", 0.)?;
        let features = prop(origin, "OriginFeatures", "LinkList")?;
        let refs = features
            .children()
            .filter(|n| n.has_tag_name("Link"))
            .map(|n| attr(n, "value"))
            .collect::<Result<Vec<_>>>()?;
        ensure!(
            attr(features, "count")? == "7"
                && refs.len() == 7
                && (owner != body || refs.contains(&plane)),
            "unexpected origin features"
        );
        let mut points = 0;
        for name in refs {
            ensure!(seen.insert(name), "duplicate origin feature");
            match types.get(name).copied() {
                Some("App::Line" | "App::Plane") => (),
                Some("App::Point") => {
                    let point = by_name(name)?;
                    placement(point, "Placement", 0.)?;
                    ensure!(
                        value(point, "Role", "String")? == "Origin",
                        "unsupported point role"
                    );
                    points += 1;
                }
                _ => anyhow::bail!("unknown origin feature"),
            }
        }
        ensure!(points == 1, "expected one origin point");
    }
    Ok(())
}

pub(super) fn cache<'a>(
    obj: Item<'a>,
    name: &str,
    mapped: bool,
    maps: &mut Vec<String>,
) -> Result<&'a str> {
    let property = property(obj, name)?;
    let part = child(property, "Part")?;
    let stem = format!("{}.{name}", attr(obj, "name")?);
    let file = attr(part, "file")?;
    let map = child(property, "ElementMap")?;
    ensure!(
        file == format!("{stem}.brp")
            && attr(part, "ElementMap")? == "15.70200.5"
            && attr(property, "type")? == "Part::PropertyPartShape",
        "unexpected mapped shape cache"
    );
    if mapped {
        let path = attr(child(property, "ElementMap2")?, "file")?;
        ensure!(
            path == format!("{stem}.Map.txt")
                && attr(part, "HasherIndex")? == "0"
                && attr(map, "new")? == "1"
                && attr(map, "count")? == "1"
                && attr(child(map, "Element")?, "key")? == "Dummy"
                && attr(child(map, "Element")?, "value")? == "Dummy",
            "unexpected topological name map"
        );
        maps.push(path.into());
    } else {
        ensure!(
            !part.has_attribute("HasherIndex")
                && !map.children().any(|n| n.is_element())
                && !property.children().any(|n| n.has_tag_name("ElementMap2")),
            "unexpected name map"
        );
    }
    Ok(file)
}

#[derive(PartialEq, Debug)]
pub(super) struct FaceName {
    key: String,
    sketch_id: u64,
    pad_id: u64,
    face: usize,
    string_id: usize,
}

impl FaceName {
    pub(super) fn read(
        objects: Item<'_>,
        sketch: &str,
        link: Item<'_>,
        face: usize,
    ) -> Result<Self> {
        let mut ids = BTreeSet::new();
        let mut declarations = BTreeMap::new();
        for obj in objects.children().filter(|n| n.has_tag_name("Object")) {
            let id = attr(obj, "id")?.parse::<u64>()?;
            ensure!(id != 0 && ids.insert(id), "invalid object identifier");
            declarations.insert(attr(obj, "name")?, id);
        }
        let sketch_id = *declarations
            .get(sketch)
            .context("missing sketch identifier")?;
        let pad_id = *declarations
            .get(attr(link, "obj")?)
            .context("missing pad identifier")?;
        let postfix = format!(";:G0;XTR;:H{sketch_id:x}:8,F");
        let key = attr(link, "shadow")?
            .strip_prefix(";#")
            .and_then(|s| s.strip_suffix(&format!("{postfix}.Face{face}")))
            .context("mismatched top face shadow name")?;
        let (index, component) = key.split_once(':').context("invalid top face key")?;
        let string_id = usize::from_str_radix(index, 16)?;
        ensure!(
            string_id > 0 && u64::from_str_radix(component, 16)? > 0,
            "invalid top face key"
        );
        Ok(Self {
            key: key.into(),
            sketch_id,
            pad_id,
            face,
            string_id,
        })
    }

    fn solid_map(&self, text: &str, body: bool) -> Result<()> {
        let mut rows = text.lines().filter(|s| !s.is_empty());
        let (owner, count) = if body { (1, 2) } else { (2, 1) };
        let id = self.sketch_id;
        // A single pad with n unrefined perimeter segments has 2n vertices,
        // 3n edges and n + 2 faces, including the bottom and attached top.
        let n = self.face - 2;
        let topology = [("Edge", 3 * n), ("Face", self.face), ("Vertex", 2 * n)];
        expect(&mut rows, "BeginElementMap v1")?;
        expect(&mut rows, &format!("{owner} PostfixCount 11"))?;
        for (kind, _) in topology {
            expect(&mut rows, kind)?;
        }
        // The top-face key references postfix 9, an extrusion of this sketch.
        for (prefix, suffix) in [
            ("", ",V"),
            ("", ",E"),
            (";:G;XTR", ":7,F"),
            (";FAC", ":4,F"),
            (";:G;XTR", ":7,E"),
            (";:G0;XTR", ":8,F"),
            (";:U;XTR", ":7,E"),
            (";:U;XTR", ":7,V"),
        ] {
            expect(&mut rows, &format!("{prefix};:H{id:x}{suffix}"))?;
        }
        expect(&mut rows, &format!("MapCount {count}"))?;
        expect(&mut rows, "ElementMap 1 2 3")?;
        for (kind, total) in topology {
            expect(&mut rows, kind)?;
            expect(&mut rows, "ChildCount 0")?;
            expect(&mut rows, &format!("NameCount {}", total + 1))?;
            expect(&mut rows, "0")?;
            for index in 1..=total {
                let line = rows.next().context("truncated name map")?;
                ensure!(
                    line.starts_with("$#") && line.ends_with(" 0"),
                    "unexpected shape name"
                );
                if kind == "Face" && index == self.face {
                    ensure!(line == format!("$#{}.9 0", self.key), "stale top face name");
                }
            }
        }
        expect(&mut rows, "EndMap")?;
        if body {
            // Body inherits its topology from this pad. A valid pad map alone
            // lacks this second mapping and cannot replace the body's map.
            let pad = self.pad_id;
            expect(&mut rows, "ElementMap 2 1 3")?;
            for (kind, total) in topology {
                expect(&mut rows, kind)?;
                expect(&mut rows, "ChildCount 1")?;
                expect(
                    &mut rows,
                    &format!("1 0 {total} {pad} 1 ;:H{pad:x},{} 0", &kind[..1]),
                )?;
                expect(&mut rows, "NameCount 0")?;
            }
            expect(&mut rows, "EndMap")?;
        }
        ensure!(rows.next().is_none(), "unexpected extra map data");
        Ok(())
    }
}

fn expect<'a>(rows: &mut impl Iterator<Item = &'a str>, expected: &str) -> Result<()> {
    ensure!(
        rows.next() == Some(expected),
        "expected name map row {expected}"
    );
    Ok(())
}

impl Layer {
    pub fn verify_map(&self, name: &str, bytes: &[u8]) -> Result<()> {
        let shadow = self
            .shadow
            .as_ref()
            .context("unexpected topological name map")?;
        ensure!(
            self.mapped_caches.iter().any(|s| s == name),
            "unknown topological name cache"
        );
        let text = std::str::from_utf8(bytes)?;
        let mut lines = text.lines();
        if name == STRINGS {
            let count = lines
                .next()
                .and_then(|v| v.strip_prefix("StringTableStart v1 "))
                .context("unsupported string table")?
                .parse::<usize>()?;
            let owner = format!("-1.0 0:;FAC;:H{:x}:4,F", shadow.sketch_id);
            ensure!(
                count == lines.clone().count()
                    && shadow.string_id <= count
                    && lines.any(|v| v == owner),
                "missing topological name strings"
            );
            return Ok(());
        }
        if name == format!("{}.Shape.Map.txt", self.sketch) {
            ensure!(
                lines.next() == Some("BeginElementMap v1")
                    && lines.next_back() == Some("EndMap")
                    && lines.next() == Some("3 PostfixCount 5")
                    && lines.by_ref().any(|s| s == ";SKT")
                    && lines.by_ref().any(|s| s == "ElementMap 2 3 2")
                    && lines.find(|s| s.starts_with("NameCount "))
                        == Some(format!("NameCount {}", shadow.face - 1).as_str()),
                "unexpected sketch name map"
            );
            return Ok(());
        }
        shadow
            .solid_map(text, self.mapped_caches.first().is_some_and(|m| m == name))
            .with_context(|| format!("invalid shape map {name}"))
    }
}
