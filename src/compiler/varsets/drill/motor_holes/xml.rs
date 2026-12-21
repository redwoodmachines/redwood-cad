use super::*;
pub(super) fn one<T>(mut i: impl Iterator<Item = T>, what: &str) -> Result<T> {
    let result = i.next().with_context(|| format!("missing {what}"))?;
    ensure!(i.next().is_none(), "ambiguous {what}");
    Ok(result)
}
pub(super) fn attr<'a>(n: N<'a>, name: &str) -> Result<&'a str> {
    n.attribute(name).with_context(|| format!("missing {name}"))
}
pub(super) fn child<'a>(n: N<'a>, tag: &str) -> Result<N<'a>> {
    one(n.children().filter(|c| c.has_tag_name(tag)), tag)
}
pub(super) fn prop<'a>(obj: N<'a>, name: &str) -> Result<N<'a>> {
    one(
        child(obj, "Properties")?
            .children()
            .filter(|c| c.has_tag_name("Property") && c.attribute("name") == Some(name)),
        name,
    )
}
pub(super) fn node<'a>(obj: N<'a>, name: &str, tag: &str) -> Result<N<'a>> {
    child(prop(obj, name)?, tag)
}
pub(super) fn value<'a>(obj: N<'a>, name: &str, tag: &str) -> Result<&'a str> {
    attr(node(obj, name, tag)?, "value")
}
pub(super) fn list<'a>(n: N<'a>, tag: &str) -> Result<Vec<N<'a>>> {
    let items: Vec<_> = n.children().filter(Node::is_element).collect();
    ensure!(
        items.len() == attr(n, "count")?.parse::<usize>()?
            && items.iter().all(|c| c.has_tag_name(tag)),
        "inconsistent {tag} list"
    );
    Ok(items)
}
pub(super) fn expressions(obj: N<'_>) -> Result<Vec<N<'_>>> {
    list(
        node(obj, "ExpressionEngine", "ExpressionEngine")?,
        "Expression",
    )
}
pub(super) fn number(n: N<'_>, name: &str) -> Result<f64> {
    let v = attr(n, name)?.parse::<f64>()?;
    ensure!(v.is_finite() && v.abs() <= 1e7, "invalid {name}");
    Ok(v)
}
pub(super) fn xyz(n: N<'_>, names: [&str; 3]) -> Result<P> {
    Ok([
        number(n, names[0])?,
        number(n, names[1])?,
        number(n, names[2])?,
    ])
}
pub(super) fn close(a: f64, b: f64) -> bool {
    (a - b).abs() < EPS
}
pub(super) fn same(a: P, b: P) -> bool {
    (0..3).all(|i| close(a[i], b[i]))
}
pub(super) fn identity(obj: N<'_>) -> Result<()> {
    identity_placement(obj, "Placement")
}
pub(super) fn identity_placement(obj: N<'_>, name: &str) -> Result<()> {
    let n = node(obj, name, "PropertyPlacement")?;
    ensure!(
        same(xyz(n, ["Px", "Py", "Pz"])?, [0.; 3])
            && same(xyz(n, ["Q0", "Q1", "Q2"])?, [0.; 3])
            && close(number(n, "Q3")?.abs(), 1.),
        "nonidentity object placement"
    );
    Ok(())
}
pub(super) fn read(zip: &mut Zip<'_>, name: &str) -> Result<Vec<u8>> {
    let f = zip.by_name(name)?;
    ensure!(
        f.is_file() && !f.is_symlink() && f.size() <= 64 << 20,
        "invalid hole member"
    );
    let mut raw = vec![];
    f.take((64 << 20) + 1).read_to_end(&mut raw)?;
    ensure!(raw.len() <= 64 << 20, "oversized hole member");
    Ok(raw)
}

pub(super) struct Graph<'a> {
    pub(super) decl: BTreeMap<&'a str, N<'a>>,
    pub(super) data: BTreeMap<&'a str, N<'a>>,
    labels: BTreeMap<&'a str, Vec<&'a str>>,
    objects: N<'a>,
}
impl<'a> Graph<'a> {
    pub(super) fn new(doc: N<'a>) -> Result<Self> {
        let mut decl = BTreeMap::new();
        let mut ids = BTreeSet::new();
        let mut data = BTreeMap::new();
        let objects = child(doc, "Objects")?;
        let saved = child(doc, "ObjectData")?;
        for obj in objects.children().filter(|c| c.has_tag_name("Object")) {
            let name = attr(obj, "name")?;
            let id = attr(obj, "id")?.parse::<u64>()?;
            ensure!(
                id != 0
                    && ids.insert(id)
                    && !name.is_empty()
                    && name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
                    && decl.insert(name, obj).is_none(),
                "ambiguous FreeCAD object"
            );
        }
        for obj in saved.children().filter(|c| c.has_tag_name("Object")) {
            ensure!(
                data.insert(attr(obj, "name")?, obj).is_none(),
                "duplicate object data"
            );
        }
        ensure!(
            decl.len() <= 1024
                && decl.keys().eq(data.keys())
                && attr(objects, "Count")?.parse::<usize>()? == decl.len()
                && attr(saved, "Count")?.parse::<usize>()? == data.len(),
            "invalid object inventory"
        );
        let mut labels = BTreeMap::<&str, Vec<&str>>::new();
        for (&name, &item) in &data {
            if let Ok(label) = value(item, "Label", "String") {
                labels.entry(label).or_default().push(name);
            }
        }
        Ok(Self {
            labels,
            decl,
            data,
            objects,
        })
    }
    pub(super) fn depends(&self, name: &str, expected: &[&str]) -> Result<()> {
        let row = one(
            self.objects
                .children()
                .filter(|n| n.has_tag_name("ObjectDeps") && n.attribute("Name") == Some(name)),
            "dependency owner",
        )?;
        let deps = row
            .children()
            .filter(Node::is_element)
            .map(|n| {
                ensure!(n.has_tag_name("Dep"), "unknown dependency");
                attr(n, "Name")
            })
            .collect::<Result<Vec<_>>>()?;
        ensure!(
            attr(row, "Count")?.parse::<usize>()? == deps.len()
                && deps.into_iter().collect::<BTreeSet<_>>() == expected.iter().copied().collect(),
            "unexpected dependencies for {name}"
        );
        Ok(())
    }
    pub(super) fn get(&self, name: &str, kind: &str) -> Result<N<'a>> {
        ensure!(
            attr(*self.decl.get(name).context("unresolved feature")?, "type")? == kind,
            "wrong feature type for {name}"
        );
        let obj = self.decl[name];
        ensure!(
            ["Invalid", "Touched"]
                .into_iter()
                .all(|flag| matches!(obj.attribute(flag), None | Some("0" | "false"))),
            "unrecomputed active object {name}"
        );
        Ok(self.data[name])
    }
    pub(super) fn id(&self, name: &str) -> Result<u64> {
        Ok(attr(*self.decl.get(name).context("undeclared object")?, "id")?.parse()?)
    }
    pub(super) fn kind(&self, name: &str) -> Option<&str> {
        self.decl.get(name)?.attribute("type")
    }
    fn binding<'e>(&self, expr: &'e str) -> Result<(&'a str, &'e str)> {
        let (prefix, key) = expr
            .split_once('.')
            .context("expected direct sheet lookup")?;
        ensure!(
            key.bytes()
                .next()
                .is_some_and(|c| c.is_ascii_alphabetic() || c == b'_')
                && key.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_'),
            "expected a literal cell alias"
        );
        let owner =
            if let Some(label) = prefix.strip_prefix("<<").and_then(|s| s.strip_suffix(">>")) {
                one(
                    self.labels
                        .get(label)
                        .context("missing sheet label")?
                        .iter()
                        .copied(),
                    "sheet label",
                )?
            } else {
                prefix
            };
        self.get(owner, "Spreadsheet::Sheet")?;
        Ok((
            *self
                .data
                .get_key_value(owner)
                .context("unresolved sheet")?
                .0,
            key,
        ))
    }
    // Only accept arithmetic over direct sheet cells and numeric literals.
    // This rules out an indirect consumer of the tip, sketch or a formula
    // built from a coordinate, range or computed property name.
    fn uses(&self, formula: &str, owner: &str, key: &str, address: &str) -> Result<usize> {
        let mut count = 0;
        for term in formula
            .strip_prefix('-')
            .unwrap_or(formula)
            .split(['+', '-', '*', '/'])
            .map(str::trim)
        {
            if term.bytes().next().is_some_and(|c| c.is_ascii_digit()) {
                let value = term
                    .strip_suffix("mm")
                    .or_else(|| term.strip_suffix("deg"))
                    .unwrap_or(term)
                    .trim();
                ensure!(
                    value.bytes().all(|c| c.is_ascii_digit() || c == b'.')
                        && value.parse::<f64>()?.is_finite(),
                    "indirect numeric formula"
                );
                continue;
            }
            let (sheet, alias) = self.binding(term)?;
            if sheet == owner {
                ensure!(
                    !alias.eq_ignore_ascii_case(address),
                    "coordinate-based secondary consumer"
                );
                count += usize::from(alias.eq_ignore_ascii_case(key));
            }
        }
        Ok(count)
    }
    pub(super) fn driver(
        &self,
        expr: &str,
        expected: f64,
        unit: &str,
        exclusive: bool,
    ) -> Result<Driver> {
        let (owner, key) = self.binding(expr)?;
        let sheet = self.get(owner, "Spreadsheet::Sheet")?;
        let cells = node(sheet, "cells", "Cells")?;
        ensure!(
            attr(prop(sheet, "cells")?, "type")? == "Spreadsheet::PropertySheet"
                && expressions(sheet)?.is_empty()
                && attr(child(cells, "XLinks")?, "count")? == "0"
                && !child(cells, "XLinks")?.children().any(|n| n.is_element()),
            "unsupported sheet links"
        );
        let rows = cells
            .children()
            .filter(|n| n.has_tag_name("Cell"))
            .collect::<Vec<_>>();
        ensure!(
            rows.len() <= 4096 && rows.len() == attr(cells, "Count")?.parse::<usize>()?,
            "ambiguous sheet inventory"
        );
        let row = one(
            rows.iter().copied().filter(|r| {
                r.attribute("alias")
                    .is_some_and(|a| a.eq_ignore_ascii_case(key))
            }),
            "cell alias",
        )?;
        ensure!(attr(row, "alias")? == key, "ambiguous case in sheet lookup");
        let cell = attr(row, "address")?;
        let column = cell.bytes().take_while(u8::is_ascii_uppercase).count();
        ensure!(
            column > 0 && column <= 3 && cell[column..].parse::<u32>().is_ok_and(|v| v > 0),
            "invalid cell address"
        );
        ensure!(
            rows.iter()
                .filter(|r| r.attribute("address") == Some(cell))
                .count()
                == 1,
            "duplicate source cell"
        );
        let declared = literal(attr(row, "content")?, unit)?;
        ensure!(
            close(declared, expected),
            "sheet and solved feature disagree"
        );
        if exclusive {
            let mut uses = 0;
            for obj in self.data.values() {
                for n in obj.descendants().filter(Node::is_element) {
                    if n.has_tag_name("Cell") {
                        let content = attr(n, "content")?;
                        if content.starts_with('=') {
                            ensure!(
                                literal(content, "mm").is_ok() || literal(content, "deg").is_ok(),
                                "indirect spreadsheet formula"
                            );
                        }
                    }
                    if n.has_tag_name("Expression") {
                        uses += self.uses(attr(n, "expression")?, owner, key, cell)?;
                    }
                }
            }
            ensure!(uses == 1, "sheet control is shared");
        }
        Ok(Driver {
            sheet: owner.into(),
            sheet_id: self.id(owner)?,
            cell: cell.into(),
            alias: key.into(),
        })
    }
}

fn literal(content: &str, unit: &str) -> Result<f64> {
    let source = content
        .strip_prefix('=')
        .and_then(|s| s.strip_suffix(unit))
        .context("expected direct quantity")?
        .trim();
    ensure!(
        !source.is_empty() && source.bytes().all(|b| b.is_ascii_digit() || b == b'.'),
        "not a positive decimal"
    );
    let number = source.parse::<f64>()?;
    ensure!(
        number.is_finite() && number > EPS && number < 1e6,
        "invalid quantity"
    );
    Ok(number)
}
pub(super) fn circle(g: N<'_>, origin: P, diameter: f64) -> Result<P> {
    ensure!(
        attr(g, "type")? == "Part::GeomCircle",
        "profile contains noncircular edges"
    );
    let c = child(g, "Circle")?;
    let local = xyz(c, ["CenterX", "CenterY", "CenterZ"])?;
    ensure!(
        close(local[2], 0.)
            && same(xyz(c, ["NormalX", "NormalY", "NormalZ"])?, [0., 0., 1.])
            && close(2. * number(c, "Radius")?, diameter),
        "stored circle disagrees with diameter"
    );
    // The admitted plane is a translated XY plane with local Y reversed.
    Ok([origin[0] + local[0], origin[1] - local[1], origin[2]])
}
pub(super) fn mode(g: N<'_>) -> Result<bool> {
    let c = attr(child(g, "Construction")?, "value")?;
    let x = one(
        child(g, "GeoExtensions")?
            .children()
            .filter(|x| x.attribute("type") == Some("Sketcher::SketchGeometryExtension")),
        "geometry flags",
    )?;
    let flags = u32::from_str_radix(attr(x, "geometryModeFlags")?, 2)?;
    ensure!(
        matches!((c, flags), ("1", 2) | ("0", 0))
            && attr(x, "internalGeometryType")? == "0"
            && attr(x, "id")? == attr(g, "id")?,
        "inconsistent construction flags"
    );
    Ok(c == "0")
}

pub(super) fn endpoints(g: N<'_>, origin: P) -> Result<[P; 2]> {
    ensure!(
        attr(g, "type")? == "Part::GeomLineSegment" && !mode(g)?,
        "unsupported center anchor"
    );
    let line = child(g, "LineSegment")?;
    let point = |keys| -> Result<P> {
        let [x, y, z] = xyz(line, keys)?;
        ensure!(close(z, 0.), "nonplanar construction line");
        Ok([origin[0] + x, origin[1] - y, origin[2]])
    };
    let pair = [
        point(["StartX", "StartY", "StartZ"])?,
        point(["EndX", "EndY", "EndZ"])?,
    ];
    ensure!(!same(pair[0], pair[1]), "zero length guide");
    Ok(pair)
}
