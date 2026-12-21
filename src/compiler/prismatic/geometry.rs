//! Geometric evidence for an accepted FreeCAD recomputation. Read each
//! feature's own OCCT member, including intermediate features hidden by a tip.
mod maps;

use super::super::{
    fcstd,
    pad::{attr, only, value},
    profile::{self, Curve, Profile},
};
use crate::interpret;
use anyhow::{Context, Result, bail, ensure};
use roxmltree::Node;
use std::{collections::BTreeMap, io::Cursor, path::Path};
use zip::ZipArchive;

type Item<'a> = Node<'a, 'a>;

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Metrics {
    pub volume_mm3: f64,
    pub area_mm2: f64,
    pub bounds_mm: [[f64; 3]; 2],
    pub faces: usize,
}

fn near(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6_f64.max(b.abs() * 1e-8)
}

#[derive(Clone)]
struct Sample {
    m: Metrics,
    center: [f64; 3],
    covariance: [f64; 6],
    solids: usize,
}

impl Sample {
    fn matches(&self, other: &Self) -> bool {
        let (a, b) = (&self.m, &other.m);
        a.faces == b.faces
            && self.solids == other.solids
            && near(a.volume_mm3, b.volume_mm3)
            && near(a.area_mm2, b.area_mm2)
            && a.bounds_mm
                .iter()
                .flatten()
                .zip(b.bounds_mm.iter().flatten())
                .all(|(&u, &v)| near(u, v))
            && self
                .center
                .iter()
                .zip(other.center)
                .all(|(&u, v)| near(u, v))
            && self
                .covariance
                .iter()
                .zip(other.covariance)
                .all(|(&u, v)| near(u, v))
    }
}

// Verify that the amount and location of changed material are compatible
// with the tool. The Boolean is still executed and checked by FreeCAD.
fn material(
    base: Option<&Sample>,
    result: &Sample,
    tool: &Sample,
    add: bool,
    axis: Option<usize>,
) -> Result<()> {
    let Some(base) = base else {
        ensure!(add && result.matches(tool), "first pad and tool disagree");
        return Ok(());
    };
    let (a, b, t) = (&base.m, &result.m, &tool.m);
    let dv = b.volume_mm3 - a.volume_mm3;
    ensure!(
        (if add { dv } else { -dv }) > 0.
            && (dv.abs() <= t.volume_mm3 || near(dv.abs(), t.volume_mm3)),
        "material change disagrees with tool"
    );
    let full = near(dv.abs(), t.volume_mm3);
    for k in 0..3 {
        let [a0, a1] = a.bounds_mm.map(|p| p[k]);
        let [b0, b1] = b.bounds_mm.map(|p| p[k]);
        let [t0, t1] = t.bounds_mm.map(|p| p[k]);
        if add {
            ensure!(
                near(b0, a0.min(t0)) && near(b1, a1.max(t1)),
                "pad envelope disagrees with tool"
            );
            if near(t0, a1) || near(t1, a0) {
                ensure!(full, "exterior pad volume disagrees with tool");
            }
        } else {
            ensure!(
                b0 >= a0 - 1e-6 && b1 <= a1 + 1e-6,
                "pocket grew beyond its base"
            );
        }
        // Subtract mass moments, translating the variances into the
        // changed material's frame using the parallel-axis theorem.
        let c = (b.volume_mm3 * result.center[k] - a.volume_mm3 * base.center[k]) / dv;
        let moment = |s: &Sample| s.m.volume_mm3 * (s.covariance[k] + (s.center[k] - c).powi(2));
        let variance = (moment(result) - moment(base)) / dv;
        let (lo, hi) = if add {
            (t0, t1)
        } else {
            (a0.max(t0), a1.min(t1))
        };
        ensure!(
            lo < hi
                && c >= lo - 1e-6
                && c <= hi + 1e-6
                && variance >= -1e-6
                && variance <= (hi - c) * (c - lo) + 1e-6,
            "material outside cutting or joining volume"
        );
        if full {
            ensure!(
                near(c, tool.center[k]) && near(variance, tool.covariance[k]),
                "changed material and tool disagree along axis {k}"
            );
        } else if axis == Some(k) {
            // A pocket cut into a single parallel extrusion removes
            // a uniform section across their common axial interval.
            let limit = t.volume_mm3 * (hi - lo) / (t1 - t0);
            ensure!(
                (dv.abs() <= limit || near(dv.abs(), limit))
                    && near(c, (lo + hi) / 2.)
                    && near(variance, (hi - lo).powi(2) / 12.),
                "cut depth disagrees with resulting shape"
            );
        }
    }
    Ok(())
}

fn named<'a>(parent: Item<'a>, tag: &str, name: &str) -> Result<Item<'a>> {
    let mut items = parent
        .children()
        .filter(|n| n.has_tag_name(tag) && n.attribute("name") == Some(name));
    let first = items
        .next()
        .with_context(|| format!("missing {tag} {name}"))?;
    ensure!(items.next().is_none(), "duplicate {tag} {name}");
    Ok(first)
}

fn property<'a>(node: Item<'a>, key: &str) -> Result<Item<'a>> {
    named(only(node, "Properties")?, "Property", key)
}

fn one_of<'a>(object: Item<'a>, fields: &[&str]) -> Result<Item<'a>> {
    let props = only(object, "Properties")?;
    let mut items = props.children().filter(|n| {
        n.has_tag_name("Property") && n.attribute("name").is_some_and(|s| fields.contains(&s))
    });
    let found = items
        .next()
        .with_context(|| format!("missing {fields:?}"))?;
    ensure!(items.next().is_none(), "ambiguous {fields:?}");
    Ok(found)
}

pub(super) struct Evidence<'a> {
    root: Item<'a>,
    zip: ZipArchive<Cursor<&'a [u8]>>,
    samples: BTreeMap<&'a str, Sample>,
}

enum Extent<'a> {
    Distance(f64),
    Through(&'a Sample),
}

impl<'a> Evidence<'a> {
    pub(super) fn new(root: Item<'a>, bytes: &'a [u8]) -> Result<Self> {
        let zip = ZipArchive::new(Cursor::new(bytes))?;
        ensure!(!zip.has_duplicate_names(), "duplicate archive member");
        ensure!(
            root.has_tag_name("Document") && attr(root, "SchemaVersion")? == "4",
            "unsupported native shape document"
        );
        Ok(Self {
            root,
            zip,
            samples: BTreeMap::new(),
        })
    }

    fn object(&self, name: &str, kinds: &[&str]) -> Result<Item<'a>> {
        ensure!(!name.is_empty(), "empty object name");
        let entry = named(only(self.root, "Objects")?, "Object", name)?;
        ensure!(
            kinds.contains(&attr(entry, "type")?)
                && entry.attribute("Invalid") != Some("1")
                && entry.attribute("Touched") != Some("1"),
            "unexpected or pending feature {name}"
        );
        named(only(self.root, "ObjectData")?, "Object", name)
    }

    fn cache(&mut self, node: Item<'a>, prop: Item<'a>) -> Result<Vec<u8>> {
        ensure!(
            attr(prop, "type")? == "Part::PropertyPartShape",
            "wrong shape property class"
        );
        let part = only(prop, "Part")?;
        let name = attr(part, "file")?;
        ensure!(
            self.root
                .descendants()
                .filter(|n| n.attribute("file") == Some(name))
                .count()
                == 1,
            "ambiguous cache owner {name}"
        );
        if part.has_attribute("ElementMap") {
            ensure!(
                name == format!("{}.{}.brp", attr(node, "name")?, attr(prop, "name")?),
                "mistargeted shape cache"
            );
        }
        let data = fcstd::cache(&mut self.zip, name)?;
        ensure!(!data.is_empty(), "empty shape cache {name}");
        Ok(data)
    }

    /// The original OCCT edge traversal order is required for EdgeN references.
    pub(super) fn solid_cache(&mut self, name: &str) -> Result<Vec<u8>> {
        let node = self.object(name, &["PartDesign::Pad", "PartDesign::Pocket"])?;
        self.cache(node, property(node, "Shape")?)
    }

    fn map(&mut self, prop: Item<'a>, faces: Option<usize>) -> Result<()> {
        let part = only(prop, "Part")?;
        let name = attr(part, "file")?;
        if !part.has_attribute("ElementMap") {
            ensure!(
                !prop.descendants().any(|n| n.has_tag_name("ElementMap2"))
                    && !self.root.has_attribute("StringHasher"),
                "missing shape map owner"
            );
            return Ok(());
        }
        let map = attr(only(prop, "ElementMap2")?, "file")?;
        let table = attr(only(self.root, "StringHasher2")?, "file")?;
        ensure!(
            map == format!(
                "{}.Map.txt",
                name.strip_suffix(".brp").context("missing cache suffix")?
            ) && table == "StringHasher.Table.txt"
                && self
                    .root
                    .descendants()
                    .filter(|n| n.attribute("file") == Some(map))
                    .count()
                    == 1,
            "misbound topology map"
        );
        maps::validate(
            name,
            &fcstd::topology_map(&mut self.zip, map)?,
            &fcstd::topology_map(&mut self.zip, table)?,
            faces,
        )
    }

    fn shape(&mut self, node: Item<'a>, prop: Item<'a>, result: bool) -> Result<Sample> {
        let member = attr(only(prop, "Part")?, "file")?;
        if let Some(sample) = self.samples.get(member) {
            return Ok(sample.clone());
        }
        let bytes = self.cache(node, prop)?;
        let text = std::str::from_utf8(&bytes)?;
        let solids = text.lines().filter(|line| line.trim() == "So").count();
        // A subtractive tool may contain several disjoint cylinders. Only
        // the resulting feature must be exactly one solid.
        ensure!(
            solids > 0 && (!result || solids == 1),
            "unexpected solid count in shape cache"
        );
        let doc = interpret(Path::new("feature.brp"), &bytes, true)?;
        let [body] = doc.bodies.as_slice() else {
            bail!("expected one measured shape")
        };
        ensure!(
            body.kind == "solid" && body.visible != Some(false),
            "unsupported cached body"
        );
        let shape = &body.shape;
        ensure!(
            shape.volume_issue.is_none() && shape.bounds_kind.as_deref() == Some("Tight"),
            "incomplete cached shape"
        );
        let m = Metrics {
            volume_mm3: shape.volume_mm3.context("missing volume")?,
            area_mm2: shape.area_mm2.context("missing area")?,
            bounds_mm: shape.bounds_mm.context("missing bounds")?,
            faces: shape.faces.context("missing face count")?,
        };
        let [low, high] = m.bounds_mm;
        ensure!(
            m.faces >= 3
                && m.volume_mm3.is_finite()
                && m.volume_mm3 > 0.
                && m.area_mm2.is_finite()
                && m.area_mm2 > 0.
                && (0..3).all(|k| low[k].is_finite() && high[k].is_finite() && low[k] < high[k]),
            "degenerate cached shape"
        );
        self.map(prop, Some(m.faces))?;
        let center = shape.centroid_mm.context("missing centroid")?;
        let covariance = shape.covariance_mm2.context("missing covariance")?;
        ensure!(
            center.iter().chain(&covariance).all(|x| x.is_finite()),
            "invalid moments"
        );
        let sample = Sample {
            m,
            center,
            covariance,
            solids,
        };
        self.samples.insert(member, sample.clone());
        Ok(sample)
    }

    /// Inspect a complete single solid, including its native topology map.
    pub(super) fn result_metrics(&mut self, node: Item<'a>) -> Result<(Metrics, [f64; 3])> {
        let sample = self.shape(node, property(node, "Shape")?, true)?;
        Ok((sample.m, sample.center))
    }

    fn sketch(&self, node: Item<'a>) -> Result<Item<'a>> {
        let profile = one_of(node, &["Sketch", "Profile"])?;
        let tag = match attr(profile, "type")? {
            "App::PropertyLink" => "Link",
            "App::PropertyLinkSub" => "LinkSub",
            _ => bail!("unsupported sketch reference"),
        };
        self.object(
            attr(only(profile, tag)?, "value")?,
            &["Sketcher::SketchObject"],
        )
    }

    fn tool(&mut self, node: Item<'a>, kind: &str) -> Result<Sample> {
        let key = match kind {
            "PartDesign::Pad" => "AddShape",
            "PartDesign::Pocket" => "SubShape",
            _ => bail!("unsupported tool"),
        };
        let tool = self.shape(node, one_of(node, &[key, "AddSubShape"])?, false)?;
        Ok(Frame::read(node)?.place(tool))
    }

    pub(super) fn check_tool(&mut self, feature: &str, kind: &str, length: f64) -> Result<()> {
        let node = self.object(feature, &[kind])?;
        ensure!(
            length.is_finite()
                && length > 0.
                && value(only(property(node, "Length")?, "Float")?, "value")? == length
                && attr(only(property(node, "Type")?, "Integer")?, "value")? == "0",
            "inactive or stale dimension"
        );
        let tool = self.tool(node, kind)?;
        self.profile(node, kind, &tool, Extent::Distance(length))
    }

    fn profile(
        &mut self,
        node: Item<'a>,
        kind: &str,
        tool: &Sample,
        extent: Extent<'_>,
    ) -> Result<()> {
        let sketch = self.sketch(node)?;
        let wire = property(sketch, "Shape")?;
        let bytes = self.cache(sketch, wire)?;
        self.map(wire, None)?;
        let reversed = attr(only(property(node, "Reversed")?, "Bool")?, "value")? == "true";
        let midplane = attr(only(property(node, "Midplane")?, "Bool")?, "value")? == "true";
        let side = only(node, "Properties")?
            .children()
            .find(|n| n.has_tag_name("Property") && n.attribute("name") == Some("SideType"));
        let symmetric = if let Some(p) = side {
            match attr(only(p, "Integer")?, "value")? {
                "0" if !midplane => false,
                "2" => true,
                _ => bail!("unsupported extrusion sides"),
            }
        } else {
            midplane
        };
        let sign = if (kind == "PartDesign::Pad") != reversed {
            1.
        } else {
            -1.
        };
        // A through pocket has no active distance. The tool must span
        // the base in the specified direction and match the same sketch.
        let height = match extent {
            Extent::Distance(h) => h,
            Extent::Through(base) => {
                let frame = Frame::read(sketch)?;
                let i = frame.axis()?;
                let [a, b] = tool.m.bounds_mm.map(|p| p[i]);
                let [lo, hi] = base.m.bounds_mm.map(|p| p[i]);
                let positive = frame.axes[i].1 * sign > 0.;
                ensure!(
                    (!symmetric && positive || a <= lo + 1e-6)
                        && (!symmetric && !positive || b >= hi - 1e-6),
                    "through pocket ends inside base"
                );
                b - a
            }
        };
        check_profile(sketch, &bytes, tool, sign * height, symmetric)
    }

    pub(super) fn measure(
        &mut self,
        feature: &str,
        kind: &str,
        base: Option<&str>,
    ) -> Result<Metrics> {
        let node = self.object(feature, &[kind])?;
        let result = self.shape(node, property(node, "Shape")?, true)?;
        let tool = self.tool(node, kind)?;
        let mut axis = None;
        let prior = if let Some(name) = base {
            let parent = self.object(name, &["PartDesign::Pad", "PartDesign::Pocket"])?;
            let prior = self.shape(parent, property(parent, "Shape")?, true)?;
            if kind == "PartDesign::Pocket"
                && attr(named(only(self.root, "Objects")?, "Object", name)?, "type")?
                    == "PartDesign::Pad"
                && prior.matches(&self.tool(parent, "PartDesign::Pad")?)
            {
                let pad = self.sketch(parent)?;
                let cut = self.sketch(node)?;
                let (a, b) = (Frame::read(pad)?, Frame::read(cut)?);
                let current = b.axis()?;
                if current == a.axis()? {
                    axis = Some(current);
                    if a.axes == b.axes
                        && (0..3).all(|i| i == current || (a.origin[i] - b.origin[i]).abs() < 1e-8)
                    {
                        enclosed_cut(pad, cut, current, &prior.m, &tool.m, &result.m)?;
                    }
                }
            }
            Some(prior)
        } else {
            None
        };
        if attr(only(property(node, "Type")?, "Integer")?, "value")? == "1" {
            self.profile(
                node,
                kind,
                &tool,
                Extent::Through(prior.as_ref().context("through pocket needs a base")?),
            )?;
        }
        material(
            prior.as_ref(),
            &result,
            &tool,
            kind == "PartDesign::Pad",
            axis,
        )?;
        for entry in only(self.root, "Objects")?
            .children()
            .filter(|e| e.has_tag_name("Object") && e.attribute("type") == Some("PartDesign::Body"))
        {
            let body = self.object(attr(entry, "name")?, &["PartDesign::Body"])?;
            if attr(only(property(body, "Tip")?, "Link")?, "value")? == feature {
                let visible = self.shape(body, property(body, "Shape")?, true)?;
                ensure!(visible.matches(&result), "Body.Shape disagrees with Tip");
            }
        }
        Ok(result.m)
    }
}

struct Frame {
    origin: [f64; 3],
    // For each world axis, the corresponding signed sketch axis.
    axes: [(usize, f64); 3],
}

impl Frame {
    fn axis(&self) -> Result<usize> {
        self.axes
            .iter()
            .position(|(k, _)| *k == 2)
            .context("missing extrusion axis")
    }

    fn read(sketch: Item<'_>) -> Result<Self> {
        let p = only(property(sketch, "Placement")?, "PropertyPlacement")?;
        let origin = [value(p, "Px")?, value(p, "Py")?, value(p, "Pz")?];
        let [x, y, z, w] = [
            value(p, "Q0")?,
            value(p, "Q1")?,
            value(p, "Q2")?,
            value(p, "Q3")?,
        ];
        ensure!(
            (x * x + y * y + z * z + w * w - 1.).abs() < 1e-9,
            "invalid sketch rotation"
        );
        let rotation = [
            [
                1. - 2. * (y * y + z * z),
                2. * (x * y - w * z),
                2. * (x * z + w * y),
            ],
            [
                2. * (x * y + w * z),
                1. - 2. * (x * x + z * z),
                2. * (y * z - w * x),
            ],
            [
                2. * (x * z - w * y),
                2. * (y * z + w * x),
                1. - 2. * (x * x + y * y),
            ],
        ];
        // A rotated bounding box is exact here only for signed axis
        // permutations. Never certify a tilted extrusion by its world AABB.
        let mut axes = [(0, 0.); 3];
        for (i, row) in rotation.iter().enumerate() {
            let k = row
                .iter()
                .position(|q| (q.abs() - 1.).abs() < 1e-9)
                .context("non-axial sketch")?;
            ensure!(
                row.iter()
                    .enumerate()
                    .all(|(j, q)| j == k || q.abs() < 1e-9),
                "tilted sketch"
            );
            axes[i] = (k, row[k].signum());
        }
        Ok(Self { origin, axes })
    }

    // AddSubShape lives in feature coordinates. Shape and the sketch
    // wire are already in document coordinates. Apply R Cov R^T using
    // the same signed axis permutation as for points and extents.
    fn place(&self, mut sample: Sample) -> Sample {
        let center = sample.center;
        let bounds = sample.m.bounds_mm;
        let cov = sample.covariance;
        let index = [[0, 3, 5], [3, 1, 4], [5, 4, 2]];
        for (i, (k, sign)) in self.axes.into_iter().enumerate() {
            sample.center[i] = self.origin[i] + sign * center[k];
            let [a, b] = bounds.map(|p| self.origin[i] + sign * p[k]);
            sample.m.bounds_mm[0][i] = a.min(b);
            sample.m.bounds_mm[1][i] = a.max(b);
            for (j, (l, s)) in self.axes.into_iter().enumerate().take(i + 1) {
                sample.covariance[index[i][j]] = sign * s * cov[index[k][l]];
            }
        }
        sample
    }
}

// Most tools extrude a single connected section with optional holes. A
// sketch can also cut several holes at once or grow two separate ribs. In
// that case independently prove the contours closed and disjoint.
fn sections(profile: Profile) -> Result<Vec<profile::Metrics>> {
    if let Ok(one) = profile.check() {
        return Ok(vec![one]);
    }
    let mut parts = Vec::<profile::Metrics>::new();
    let mut disks = Vec::<Option<([f64; 2], f64)>>::new();
    for outer in std::iter::once(profile.outer).chain(profile.holes) {
        let disk = match outer.as_slice() {
            [Curve::Circle { center, radius }] => Some((*center, *radius)),
            _ => None,
        };
        let current = Profile {
            outer,
            holes: vec![],
        }
        .check()?;
        let [a, b] = current.bounds_mm;
        for (part, &other) in parts.iter().zip(&disks) {
            let [c, d] = part.bounds_mm;
            let separate = match (disk, other) {
                (Some(([x, y], r)), Some(([u, v], s))) => libm::hypot(x - u, y - v) > r + s + 1e-7,
                _ => (0..2).any(|i| b[i] < c[i] - 1e-7 || d[i] < a[i] - 1e-7),
            };
            ensure!(separate, "ambiguous compound section");
        }
        parts.push(current);
        disks.push(disk);
    }
    Ok(parts)
}

fn section(sketch: Item<'_>) -> Result<Profile> {
    let list = only(property(sketch, "Geometry")?, "GeometryList")?;
    let n = attr(list, "count")?.parse::<usize>()?;
    ensure!(
        n <= 4096 && list.children().filter(Node::is_element).count() == n,
        "unexpected tool sketch size"
    );
    let mut curves = Vec::new();
    for g in list.children().filter(Node::is_element) {
        ensure!(g.has_tag_name("Geometry"), "unexpected sketch entry");
        if let Some(c) = profile::geometry(g)? {
            curves.push(c);
        }
    }
    Profile::assemble(curves)
}

// In a common sketch frame, a connected remainder with all extra rings
// strictly inside the original section proves the entire cutter cross
// section passes through material. Size the bore and account for each
// opening. Crossing cuts still use the independent material checks.
fn enclosed_cut(
    pad: Item<'_>,
    cut: Item<'_>,
    axis: usize,
    base: &Metrics,
    tool: &Metrics,
    result: &Metrics,
) -> Result<()> {
    let mut remainder = section(pad)?;
    let before = remainder.check()?;
    let pockets = section(cut)?;
    remainder.holes.push(pockets.outer);
    remainder.holes.extend(pockets.holes);
    if let Ok(after) = remainder.check() {
        let [a, b] = base.bounds_mm.map(|p| p[axis]);
        let [c, d] = tool.bounds_mm.map(|p| p[axis]);
        let depth = b.min(d) - a.max(c);
        let area = before.area_mm2 - after.area_mm2;
        let walls = after.perimeter_mm - before.perimeter_mm;
        let openings = i32::from(c <= a + 1e-7) + i32::from(d >= b - 1e-7);
        ensure!(
            depth > 0.
                && near(base.volume_mm3 - result.volume_mm3, area * depth)
                && near(
                    result.area_mm2,
                    base.area_mm2 + walls * depth + f64::from(2 - 2 * openings) * area
                ),
            "enclosed pocket disagrees with resulting shape"
        );
    }
    Ok(())
}

fn check_profile(
    sketch: Item<'_>,
    wire: &[u8],
    sample: &Sample,
    depth: f64,
    symmetric: bool,
) -> Result<()> {
    let frame = Frame::read(sketch)?;
    let tool = &sample.m;
    let height = depth.abs();
    let section = section(sketch)?;
    let segments = section.outer.len() + section.holes.iter().map(Vec::len).sum::<usize>();
    let text = std::str::from_utf8(wire)?;
    let count = |tag: &str| text.lines().filter(|line| line.trim() == tag).count();
    ensure!(
        count("Ed") == segments
            && count("Ve") == segments
            && count("Wi") == section.holes.len() + 1,
        "sketch cache does not match the profile"
    );
    let doc = interpret(Path::new("sketch.brp"), wire, true)?;
    let [body] = doc.bodies.as_slice() else {
        bail!("expected a single sketch wire cache")
    };
    ensure!(
        body.kind == "wire" && body.shape.bounds_kind.as_deref() == Some("Tight"),
        "invalid sketch wire"
    );
    let wire_bounds = body.shape.bounds_mm.context("missing wire bounds")?;
    let parts = sections(section)?;
    let area = parts.iter().map(|part| part.area_mm2).sum::<f64>();
    let perimeter = parts.iter().map(|part| part.perimeter_mm).sum::<f64>();
    ensure!(
        near(tool.volume_mm3, area * height)
            && near(tool.area_mm2, 2. * area + height * perimeter)
            && tool.faces == segments + 2 * parts.len()
            && sample.solids == parts.len(),
        "profile extrusion and tool geometry disagree"
    );
    let center = sample.center;
    let variance = sample.covariance;
    for (i, (k, sign)) in frame.axes.into_iter().enumerate() {
        let origin = frame.origin[i];
        let ends = if k == 2 {
            let mid = if symmetric {
                origin
            } else {
                origin + sign * depth / 2.
            };
            ensure!(
                near(center[i], mid) && near(variance[i], height * height / 12.),
                "tool centroid or variance disagrees with length"
            );
            [mid - height / 2., mid + height / 2.]
        } else {
            let expected = parts
                .iter()
                .map(|part| part.centroid_mm[k] * part.area_mm2)
                .sum::<f64>()
                / area;
            ensure!(
                near(center[i], origin + sign * expected),
                "tool profile centroid disagrees along axis {i}"
            );
            let a = parts
                .iter()
                .map(|part| part.bounds_mm[0][k])
                .fold(f64::INFINITY, f64::min);
            let b = parts
                .iter()
                .map(|part| part.bounds_mm[1][k])
                .fold(f64::NEG_INFINITY, f64::max);
            [a, b].map(|v| origin + sign * v)
        };
        ensure!(
            near(tool.bounds_mm[0][i], ends[0].min(ends[1]))
                && near(tool.bounds_mm[1][i], ends[0].max(ends[1])),
            "profile and tool extent disagree along axis {i}"
        );
        for (actual, extent) in wire_bounds.iter().zip(tool.bounds_mm) {
            ensure!(
                near(actual[i], if k == 2 { origin } else { extent[i] }),
                "sketch wire and profile disagree along axis {i}"
            );
        }
    }
    Ok(())
}
