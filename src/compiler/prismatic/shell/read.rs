//! Reconstruct a chain from links and local sketch equations. Names, lengths,
//! topology indices and constraint order come from the native document.
use super::*;
use graph::{child, field, flag, indexed_ref, links, placement, property, text};
use roxmltree::Node;
const PAD: &str = "PartDesign::Pad";
const SHELL: &str = "PartDesign::Thickness";
const POCKET: &str = "PartDesign::Pocket";
const BODY: &str = "PartDesign::Body";
const SKETCH: &str = "Sketcher::SketchObject";
const ID: [f64; 4] = [0., 0., 0., 1.];

fn eq<const N: usize>(a: [f64; N], b: [f64; N]) -> bool {
    a.into_iter().zip(b).all(|(p, q)| near(p, q))
}
fn oriented(obj: Item<'_>, origin: [f64; 3], q: [f64; 4]) -> Result<()> {
    let pose = placement(obj)?;
    ensure!(
        eq(pose.translation_mm, origin)
            && (eq(pose.orientation_xyzw, q) || eq(pose.orientation_xyzw, q.map(|v| -v))),
        "unexpected placement on {}",
        attr(obj, "name")?
    );
    let p = field(obj, "Placement", "PropertyPlacement")?;
    if let Some(angle) = p.attribute("A") {
        let a = angle.parse::<f64>()?;
        let axis = [value(p, "Ox")?, value(p, "Oy")?, value(p, "Oz")?];
        ensure!(
            if q == ID {
                near(a, 0.)
            } else {
                near(a, std::f64::consts::FRAC_PI_2) && eq(axis, [1., 0., 0.])
            },
            "conflicting placement axis"
        );
    }
    Ok(())
}
fn own_placement(obj: Item<'_>) -> Result<()> {
    oriented(obj, [0.; 3], ID)
}
fn point(node: Item<'_>, prefix: &str) -> Result<[f64; 2]> {
    ensure!(
        near(value(node, &format!("{prefix}Z"))?, 0.),
        "non-planar geometry"
    );
    Ok([
        value(node, &format!("{prefix}X"))?,
        value(node, &format!("{prefix}Y"))?,
    ])
}
fn parse_geometry(g: Item<'_>, external: bool) -> Result<(Cached, bool)> {
    ensure!(g.has_tag_name("Geometry"), "expected sketch geometry");
    let ext = child(g, "GeoExtensions")?;
    let records: Vec<_> = ext.children().filter(Node::is_element).collect();
    let mode = records.first().context("missing sketch extension")?;
    ensure!(
        records.len() == (if external { 2 } else { 1 })
            && attr(ext, "count")?.parse::<usize>()? == records.len()
            && attr(*mode, "type")? == "Sketcher::SketchGeometryExtension"
            && attr(*mode, "id")? == attr(g, "id")?
            && attr(*mode, "internalGeometryType")? == "0",
        "unknown geometry extension"
    );
    let flags = u32::from_str_radix(attr(*mode, "geometryModeFlags")?, 2)?;
    ensure!(matches!(flags, 0 | 2), "unsupported sketch flags");
    let constructed = flags == 2;
    if g.children().any(|n| n.has_tag_name("Construction")) {
        ensure!(
            attr(child(g, "Construction")?, "value")? == if constructed { "1" } else { "0" },
            "conflicting construction geometry"
        );
    }
    if external {
        ensure!(
            constructed
                && attr(records[1], "type")? == "Sketcher::ExternalGeometryExtension"
                && attr(records[1], "Flags")? == "0"
                && attr(records[1], "Ref")? == g.attribute("ref").unwrap_or(""),
            "invalid external projection"
        );
    }
    let geom = match attr(g, "type")? {
        "Part::GeomPoint" if constructed => Cached::Point(point(child(g, "GeomPoint")?, "")?),
        "Part::GeomLineSegment" => {
            let l = child(g, "LineSegment")?;
            Cached::Line(point(l, "Start")?, point(l, "End")?)
        }
        "Part::GeomCircle" if !constructed => {
            let l = child(g, "Circle")?;
            ensure!(
                eq(
                    [
                        value(l, "NormalX")?,
                        value(l, "NormalY")?,
                        value(l, "NormalZ")?
                    ],
                    [0., 0., 1.]
                ),
                "tilted bore"
            );
            Cached::Circle(point(l, "Center")?, value(l, "Radius")?)
        }
        _ => bail!("unsupported primitive in shell sketch"),
    };
    Ok((geom, constructed))
}

enum Projection<'a> {
    Base,
    Top(&'a Model),
    Wall(&'a Model),
}

impl Projection<'_> {
    fn reference(&self, cached: Cached, dims: &Edits) -> Result<Primitive> {
        let (m, top) = match self {
            Self::Base => bail!("unbound base reference"),
            Self::Top(m) => (*m, true),
            Self::Wall(m) => (*m, false),
        };
        let [x, y] = m.inner_half.clone();
        let t = m.thickness.clone();
        let a = x.clone() + t.clone();
        let b = y.clone() + t;
        let mut candidates = Vec::new();
        for sx in [-1, 1] {
            for sy in [-1, 1] {
                if top {
                    candidates.push([a.clone().scaled(sx), b.clone().scaled(sy)]);
                    candidates.push([x.clone().scaled(sx), y.clone().scaled(sy)]);
                } else {
                    candidates.push([
                        a.clone().scaled(sx),
                        m.height.clone() + m.rim_height.clone(),
                    ]);
                    break;
                }
            }
        }
        let locate = |p: [f64; 2]| -> Result<Xy> {
            let mut found = None;
            for candidate in &candidates {
                if eq([candidate[0].get(dims)?, candidate[1].get(dims)?], p) {
                    ensure!(found.is_none(), "ambiguous support vertex");
                    found = Some(candidate.clone());
                }
            }
            found.context("unsupported projection or stale external point")
        };
        Ok(match cached {
            Cached::Point(p) => Primitive::Point { p: locate(p)? },
            Cached::Line(a, b) => {
                let a = locate(a)?;
                let b = locate(b)?;
                ensure!(
                    (a[0] == b[0]) ^ (a[1] == b[1]),
                    "external line is not a contour edge"
                );
                Primitive::Line { a, b }
            }
            _ => bail!("unsupported external geometry"),
        })
    }
}

impl Program {
    fn sketch(
        &mut self,
        o: Item<'_>,
        owner: &str,
        projection: Projection<'_>,
    ) -> Result<Vec<Primitive>> {
        let name = attr(o, "name")?;
        ensure!(
            text(o, "MapMode", "Integer")? == "5"
                && !flag(o, "MapReversed")?
                && text(o, "AttacherType", "String")? == "Attacher::AttachEnginePlane",
            "non-planar attachment"
        );
        let offset = field(o, "AttachmentOffset", "PropertyPlacement")?;
        for k in ["Px", "Py", "Pz", "Q0", "Q1", "Q2", "A"] {
            ensure!(near(value(offset, k)?, 0.), "attachment offset")
        }
        ensure!(near(value(offset, "Q3")?, 1.), "attachment rotation");
        let supports = links(o, "AttachmentSupport")?;
        let [support] = supports.as_slice() else {
            bail!("ambiguous support")
        };
        ensure!(
            support.object == owner
                && if matches!(projection, Projection::Base) {
                    support.subelement.is_empty()
                } else {
                    indexed_ref(&support.subelement, "Face")
                },
            "incorrect support"
        );
        let external = links(o, "ExternalGeometry")?;
        let list = field(o, "ExternalGeo", "GeometryList")?;
        let raw_external: Vec<_> = list.children().filter(Node::is_element).collect();
        ensure!(
            raw_external.len() == external.len() + 2
                && raw_external.len() == attr(list, "count")?.parse::<usize>()?,
            "wrong projection count"
        );
        for (i, g) in raw_external.iter().take(2).enumerate() {
            let (Cached::Line(a, b), true) = parse_geometry(*g, true)? else {
                bail!("missing axes")
            };
            ensure!(
                attr(*g, "id")?.parse::<i32>()? == -(i as i32) - 1
                    && a == [0.; 2]
                    && b == [[1., 0.], [0., 1.]][i],
                "unexpected sketch axis"
            );
        }
        let refs = field(o, "ExternalGeometry", "LinkSubList")?;
        let mut projections = Vec::new();
        for ((g, reference), n) in raw_external
            .iter()
            .skip(2)
            .zip(&external)
            .zip(refs.children().filter(Node::is_element))
        {
            let shadow = attr(n, "shadow")?
                .rsplit_once('.')
                .context("unknown topology binding")?
                .0;
            ensure!(
                reference.object == owner && attr(*g, "ref")? == format!("{owner}.{shadow}"),
                "foreign, stale or detached sketch projection"
            );
            let (cached, _) = parse_geometry(*g, true)?;
            let kind = if matches!(cached, Cached::Point(_)) {
                "Vertex"
            } else {
                "Edge"
            };
            ensure!(
                indexed_ref(&reference.subelement, kind),
                "projection targets the wrong kind"
            );
            projections.push(projection.reference(cached, &self.drivers_mm)?);
        }
        let mut ids = BTreeSet::new();
        let mut raw = vec![];
        let mut metadata = vec![];
        let list = field(o, "Geometry", "GeometryList")?;
        for g in list.children().filter(Node::is_element) {
            let id = attr(g, "id")?.parse::<u64>()?;
            ensure!(id > 0 && ids.insert(id), "duplicate geometry identifier");
            let (cache, construction) = parse_geometry(g, false)?;
            raw.push(cache);
            metadata.push((id, construction));
        }
        ensure!(
            raw.len() == attr(list, "count")?.parse::<usize>()?,
            "incomplete geometry"
        );
        let constraints = graph::read_constraints(o, raw.len(), external.len())?;
        let mut inputs = BTreeMap::new();
        for (index, c) in constraints.iter().enumerate() {
            if matches!(c.kind, 6..=8 | 18) {
                let key = format!("{name}_c{index}");
                self.bind(
                    key.clone(),
                    Binding::Dimension {
                        sketch: name.into(),
                        index,
                    },
                    c.value,
                )?;
                inputs.insert(index, key);
            } else {
                ensure!(c.value == 0., "nonzero geometric constraint");
            }
        }
        let solved = solve::derive(&raw, &constraints, &inputs, &projections, &self.drivers_mm)
            .with_context(|| format!("linear solve failed on {name}"))?;
        let geometry: Vec<_> = metadata
            .into_iter()
            .zip(solved)
            .map(|((id, construction), primitive)| Element {
                id,
                construction,
                primitive,
            })
            .collect();
        let contour = geometry
            .iter()
            .filter(|g| !g.construction)
            .map(|g| g.primitive.clone())
            .collect();
        self.sketches.insert(
            name.into(),
            Sketch {
                support: support.clone(),
                external,
                projections,
                constraints,
                geometry,
            },
        );
        Ok(contour)
    }
}

fn rectangle(contour: &[Primitive], dims: &Edits) -> Result<[Xy; 2]> {
    ensure!(contour.len() == 4, "non-rectangular contour");
    let mut x = vec![];
    let mut y = vec![];
    for e in contour {
        let Primitive::Line { a, b } = e else {
            bail!("non-linear box edge")
        };
        let (coords, k) = if a[0] == b[0] && a[1] != b[1] {
            (&mut x, 0)
        } else if a[1] == b[1] && a[0] != b[0] {
            (&mut y, 1)
        } else {
            bail!("non-axis-aligned edge")
        };
        coords.push((a[k].get(dims)?, a[k].clone()));
    }
    let sort = |mut v: Vec<(f64, Affine)>| -> Result<Xy> {
        v.sort_by(|a, b| a.0.total_cmp(&b.0));
        ensure!(
            v.len() == 2 && v[1].0 - v[0].0 > MARGIN,
            "degenerate edge pair"
        );
        Ok([v[0].1.clone(), v[1].1.clone()])
    };
    let x = sort(x)?;
    let y = sort(y)?;
    let corners = [
        [x[0].clone(), y[0].clone()],
        [x[0].clone(), y[1].clone()],
        [x[1].clone(), y[0].clone()],
        [x[1].clone(), y[1].clone()],
    ];
    for p in &corners {
        ensure!(
            contour
                .iter()
                .filter(|g| matches!(g,Primitive::Line{a,b} if a==p||b==p))
                .count()
                == 2,
            "open rectangular contour"
        )
    }
    Ok([x, y])
}

fn operation(o: Item<'_>, base: &str, kind: &str) -> Result<()> {
    own_placement(o)?;
    ensure!(
        text(o, "BaseFeature", "Link")? == base
            && flag(o, "Refine")?
            && !flag(o, "Suppressed")?
            && !flag(o, "Reversed")?,
        "unexpected feature mode or missing owner"
    );
    if kind == SHELL {
        ensure!(
            !flag(o, "Intersection")?
                && !flag(o, "SupportTransform")?
                && text(o, "Join", "Integer")? == "1"
                && text(o, "Mode", "Integer")? == "0",
            "only outward intersection-join shells"
        );
    } else {
        graph::validate_mode(o)?;
        ensure!(
            flag(o, "AlongSketchNormal")?
                && !flag(o, "Midplane")?
                && text(o, "Type", "Integer")? == if kind == PAD { "0" } else { "1" },
            "expected positive pad or through-pocket"
        );
        ensure!(
            links(o, "UpToFace")?.is_empty() && links(o, "UpToShape")?.is_empty(),
            "nonlocal stop condition"
        );
    }
    Ok(())
}

pub(super) fn recover(
    id: &str,
    doc: Item<'_>,
    bytes: &[u8],
) -> Result<(Program, BTreeMap<String, Metrics>)> {
    let mut objects = BTreeMap::new();
    let mut ids = BTreeSet::new();
    let mut records = BTreeMap::new();
    let declarations = child(doc, "Objects")?;
    let data = child(doc, "ObjectData")?;
    for n in data.children().filter(Node::is_element) {
        let name = attr(n, "name")?;
        ensure!(
            n.has_tag_name("Object") && records.insert(name, n).is_none(),
            "duplicate object data"
        );
    }
    for n in declarations.children().filter(|n| n.has_tag_name("Object")) {
        let name = attr(n, "name")?;
        let kind = attr(n, "type")?;
        let id = attr(n, "id")?.parse::<u32>()?;
        let label = graph::label(*records.get(name).context("missing object data")?)?;
        ensure!(
            matches!(
                kind,
                PAD | SHELL
                    | POCKET
                    | SKETCH
                    | BODY
                    | "App::Origin"
                    | "App::Plane"
                    | "App::Line"
                    | "App::Point"
            ) && identifier(name)
                && id > 0
                && ids.insert(id)
                && objects
                    .insert(
                        name.to_string(),
                        Native {
                            kind: kind.into(),
                            id,
                            label
                        }
                    )
                    .is_none(),
            "unsupported shell object or duplicate id"
        );
    }
    ensure!(
        objects.len() == records.len()
            && objects.len() == attr(declarations, "Count")?.parse::<usize>()?
            && objects.len() == attr(data, "Count")?.parse::<usize>()?
            && objects.len() <= 64
            && !doc.descendants().any(|n| n.has_tag_name("Expression")),
        "invalid shell graph or external formula"
    );
    let mut bodies = objects.iter().filter(|(_, v)| v.kind == BODY);
    let body = bodies.next().context("no body")?.0.clone();
    ensure!(bodies.next().is_none(), "multiple bodies");
    let container = records[body.as_str()];
    // FreeCAD materializes an explicit origin point on the first modern
    // save. No other point, placement or extra consumer is admissible.
    let origin = text(container, "Origin", "Link")?;
    ensure!(
        objects.get(origin).is_some_and(|o| o.kind == "App::Origin"),
        "missing body origin"
    );
    let datum = field(records[origin], "OriginFeatures", "LinkList")?;
    let mut roles = BTreeSet::new();
    let mut refs = BTreeSet::new();
    for entry in datum.children().filter(Node::is_element) {
        let target = attr(entry, "value")?;
        let object = objects.get(target).context("unknown origin reference")?;
        let role = text(records[target], "Role", "String")?;
        ensure!(
            entry.has_tag_name("Link") && refs.insert(target) && roles.insert(role),
            "duplicate origin feature"
        );
        match (object.kind.as_str(), role) {
            ("App::Line", "X_Axis" | "Y_Axis" | "Z_Axis")
            | ("App::Plane", "XY_Plane" | "XZ_Plane" | "YZ_Plane") => {}
            ("App::Point", "Origin") => {
                own_placement(records[target])?;
                ensure!(
                    doc.descendants()
                        .filter(|n| n.has_tag_name("Link")
                            && (n.attribute("value") == Some(target)
                                || n.attribute("obj") == Some(target)))
                        .count()
                        == 1,
                    "unexpected dependency on origin point"
                );
            }
            _ => bail!("unrecognized origin role"),
        }
    }
    ensure!(
        refs.len() == attr(datum, "count")?.parse::<usize>()?
            && refs.len() == 6 + usize::from(roles.contains("Origin"))
            && objects.iter().all(|(name, obj)| match obj.kind.as_str() {
                "App::Line" | "App::Plane" | "App::Point" => refs.contains(name.as_str()),
                "App::Origin" => name == origin,
                _ => true,
            }),
        "untracked datum"
    );
    own_placement(container)?;
    ensure!(
        flag(container, "Visibility")? && text(container, "BaseFeature", "Link")?.is_empty(),
        "unsupported body"
    );
    let group = field(container, "Group", "LinkList")?;
    let names = group
        .children()
        .filter(Node::is_element)
        .map(|n| attr(n, "value"))
        .collect::<Result<Vec<_>>>()?;
    let [outline, pad, thickness, lip, extension, cuts, pocket] = names[..] else {
        bail!("expected a shell, raised rim and through-pocket")
    };
    ensure!(
        attr(group, "count")?.parse::<usize>()? == names.len()
            && text(container, "Tip", "Link")? == pocket,
        "wrong terminal feature"
    );
    let owned: BTreeSet<_> = objects
        .iter()
        .filter(|(_, o)| matches!(o.kind.as_str(), PAD | SHELL | POCKET | SKETCH))
        .map(|(k, _)| k.as_str())
        .collect();
    ensure!(
        owned.len() == names.len() && owned == names.iter().copied().collect(),
        "unbound shell features"
    );
    for (&name, kind) in names
        .iter()
        .zip([SKETCH, PAD, SHELL, SKETCH, PAD, SKETCH, POCKET])
    {
        ensure!(
            objects[name].kind == kind && flag(records[name], "Visibility")? == (name == pocket),
            "wrong feature order or visible intermediate"
        );
    }
    for (feature, profile, base, kind) in [
        (pad, outline, "", PAD),
        (extension, lip, thickness, PAD),
        (pocket, cuts, extension, POCKET),
    ] {
        operation(records[feature], base, kind)?;
        ensure!(
            graph::sketch_name(records[feature])? == profile,
            "unexpected sketch link"
        );
    }
    operation(records[thickness], pad, SHELL)?;
    let port = links(records[thickness], "Base")?;
    let [opening] = port.as_slice() else {
        bail!("expected one opening")
    };
    ensure!(
        opening.object == pad && indexed_ref(&opening.subelement, "Face"),
        "invalid shell opening"
    );
    let plane = links(records[outline], "AttachmentSupport")?;
    let [xy] = plane.as_slice() else {
        bail!("unattached profile")
    };
    ensure!(
        objects
            .get(&xy.object)
            .is_some_and(|v| v.kind == "App::Plane"),
        "expected an origin plane"
    );
    own_placement(records[xy.object.as_str()])?;
    own_placement(records[outline])?;
    let mut p = Program {
        schema: "mcad.shell/1".into(),
        id: id.into(),
        source_sha256: digest(bytes),
        body,
        terminal: pocket.into(),
        uid: graph::uid(text(doc, "Uid", "Uuid")?)?,
        objects,
        order: names.iter().map(|s| (*s).into()).collect(),
        opening: opening.clone(),
        sketches: BTreeMap::new(),
        drivers_mm: Edits::new(),
        bindings: BTreeMap::new(),
        model: Model {
            inner_half: Default::default(),
            height: Affine::default(),
            thickness: Affine::default(),
            rim_height: Affine::default(),
            bores: vec![],
        },
    };
    let outline = p.sketch(records[outline], &xy.object, Projection::Base)?;
    let [[x0, x1], [y0, y1]] = rectangle(&outline, &p.drivers_mm)?;
    ensure!(
        x0 == -x1.clone() && y0 == -y1.clone(),
        "box must stay centered under edits"
    );
    let mut depth = |owner: &str, field: &str, slot: Binding| -> Result<Affine> {
        let o = records[owner];
        ensure!(
            attr(property(o, field)?.context("missing dimension")?, "type")?
                == "App::PropertyLength",
            "unknown length field"
        );
        p.bind(
            format!("{owner}_{}", field.to_ascii_lowercase()),
            slot,
            text(o, field, "Float")?.parse()?,
        )
    };
    let height = depth(pad, "Length", Binding::Length { object: pad.into() })?;
    let t = depth(
        thickness,
        "Value",
        Binding::Thickness {
            object: thickness.into(),
        },
    )?;
    let rim = depth(
        extension,
        "Length",
        Binding::Length {
            object: extension.into(),
        },
    )?;
    let mut shape = Model {
        inner_half: [x1.clone(), y1.clone()],
        height,
        thickness: t.clone(),
        rim_height: rim,
        bores: vec![],
    };
    oriented(records[lip], [0., 0., shape.height.get(&p.drivers_mm)?], ID)?;
    let lip = p.sketch(records[lip], thickness, Projection::Top(&shape))?;
    let [[left, right], [back, front]] = rectangle(&lip, &p.drivers_mm)?;
    ensure!(
        right == x1 + t.clone() && left == -right && back == y1.clone() && front == y1.clone() + t,
        "rim does not follow shell"
    );
    let q = std::f64::consts::FRAC_1_SQRT_2;
    oriented(
        records[cuts],
        [0., y1.get(&p.drivers_mm)?, 0.],
        [q, 0., 0., q],
    )?;
    let bores = p.sketch(records[cuts], extension, Projection::Wall(&shape))?;
    for curve in bores {
        let Primitive::Circle { center, radius } = curve else {
            bail!("unsupported through profile")
        };
        shape.bores.push(Bore {
            center_xz: center,
            radius,
        });
    }
    p.model = shape;
    let expected = p.model.measured(&p.drivers_mm)?;
    super::topology::check(&p, bytes, &records)?;
    let mut metrics = BTreeMap::new();
    let mut evidence = Evidence::new(doc, bytes)?;
    for (name, expected) in [pad, thickness, extension, pocket, p.body.as_str()]
        .into_iter()
        .zip(expected.iter().chain([&expected[3]]))
    {
        let (m, c) = evidence
            .result_metrics(records[name])
            .with_context(|| format!("invalid cache {name}"))?;
        expected
            .verify(&m, c)
            .with_context(|| format!("wrong material at {name}"))?;
        metrics.insert(name.to_string(), m);
    }
    Ok((p, metrics))
}
