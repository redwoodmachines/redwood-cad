//! The two local motor snapshots supply the data. All controls remain
//! in memory. No external CAD host, shell or renderer is invoked.
use super::*;
use std::{fs, path::PathBuf};

const CASES: [(&str, usize, usize, usize); 2] = [
    ("motor-31cd107", 89, 19, 34),
    ("motor-de2210f", 114, 18, 43),
];

fn fixture(dir: &str) -> Result<Vec<u8>> {
    let input =
        PathBuf::from(std::env::var_os("MCAD_MOTOR_FIXTURES").context("set MCAD_MOTOR_FIXTURES")?);
    Ok(fs::read(input.join(dir).join("BE4108.FCStd"))?)
}

fn stream_names(source: &[u8]) -> Result<Vec<String>> {
    let mut z = zip::ZipArchive::new(Cursor::new(source))?;
    let mut order = Vec::with_capacity(z.len());
    let mut previous = None;
    for i in 0..z.len() {
        let m = z.by_index(i)?;
        ensure!(
            previous.is_none_or(|offset| offset < m.header_start()),
            "non-monotone fixture directory"
        );
        previous = Some(m.header_start());
        order.push(m.name()?.into_owned());
    }
    Ok(order)
}

fn ordered(entries: &Entries, names: &[String]) -> Result<Vec<u8>> {
    let mut zip = ZipWriter::new(Cursor::new(Vec::new()));
    let opts = SimpleFileOptions::default().compression_method(CompressionMethod::Stored);
    ensure!(names.len() == entries.len(), "incomplete fixture order");
    for name in names {
        let bytes = &entries[name];
        zip.start_file(name.as_str(), opts)?;
        zip.write_all(bytes)?;
    }
    Ok(zip.finish()?.into_inner())
}

fn packed(source: &[u8], entries: &Entries) -> Result<Vec<u8>> {
    let mut names = stream_names(source)?;
    let known = names.iter().cloned().collect::<Set<_>>();
    names.extend(entries.keys().filter(|n| !known.contains(*n)).cloned());
    ordered(entries, &names)
}

fn changed(source: &[u8], entries: &Entries, part: &str, from: &str, to: &str) -> Result<Vec<u8>> {
    let mut entries = entries.clone();
    let content = std::str::from_utf8(&entries[part])?;
    ensure!(
        content.contains(from),
        "expected a real mutation at {part}, {from}"
    );
    let replacement = content.replacen(from, to, 1);
    entries.insert(part.into(), replacement.into_bytes());
    let bytes = packed(source, &entries)?;
    ensure!(
        stream_names(source)? == stream_names(&bytes)?,
        "mutation changed fixture order"
    );
    Ok(bytes)
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to the two local snapshots"]
fn preserve_native_stream_sequence_and_reject_reordering() -> Result<()> {
    for (case, ..) in CASES {
        let source = fixture(case)?;
        let copy = isolate(&source)?;
        let entries = motor_guard::archive(&copy.bytes)?;
        let names = stream_names(&copy.bytes)?;
        let expected = stream_names(&source)?
            .into_iter()
            .filter(|name| entries.contains_key(name))
            .collect::<Vec<_>>();
        ensure!(
            names == expected && names[0] == "Document.xml" && names[1] == "StringHasher.Table.txt",
            "changed native sequence"
        );
        let normal = ordered(&entries, &names)?;
        motor_guard::inspect_archive(&normal, false)?;
        let mut alphabetical = names.clone();
        alphabetical[1..].sort();
        let mut late_table = names.clone();
        late_table[1..].rotate_left(1);
        let mut wrong_cache = names.clone();
        let first = names
            .windows(2)
            .position(|p| p[0].ends_with(".brp") && p[1].ends_with(".Map.txt"))
            .context("missing native shape and map")?;
        wrong_cache.swap(first, first + 1);
        for swapped in [alphabetical, late_table, wrong_cache] {
            ensure!(swapped != names, "mutation must change stream order");
            let data = ordered(&entries, &swapped)?;
            ensure!(
                motor_guard::archive(&data)? == entries,
                "mutated stream content"
            );
            let error = motor_guard::inspect_archive(&data, false).unwrap_err();
            ensure!(
                error.to_string().contains("native stream order mismatch"),
                "wrong refusal {error}"
            );
        }
    }
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to the two local snapshots"]
fn mechanical_derivation_accounts_for_every_member() -> Result<()> {
    for (case, names, omitted, expr) in CASES {
        let source = fixture(case)?;
        let copy = isolate(&source)?;
        let scope = &copy.scope;
        let s = motor_guard::archive(&source)?;
        let w = motor_guard::archive(&copy.bytes)?;
        let report = inspect_working_copy(&copy.bytes, scope)?;
        assert_eq!(report["generated_origin_points"]["count"], 0);
        assert!(matches!(
            semantic_view(&copy.bytes, scope)?,
            std::borrow::Cow::Borrowed(_)
        ));
        assert_eq!(copy.bytes, isolate(&source)?.bytes);
        assert_eq!(source, fixture(case)?);
        assert!(motor_guard::inspect_archive(&source, false).is_err());
        assert!(motor_guard::inspect_archive(&copy.bytes, true).is_err());
        assert_eq!(digest(&source), scope.source_sha256);
        assert_eq!(digest(&copy.bytes), scope.derivative_sha256);
        assert_eq!(digest(&s["Document.xml"]), scope.source_xml_sha256);
        assert_eq!(digest(&w["Document.xml"]), scope.derivative_xml_sha256);
        assert_eq!(scope.retained_objects.len(), names);
        assert_eq!(scope.excluded_objects.len(), omitted);
        assert_eq!(scope.links.len(), names + omitted);
        assert_eq!(scope.retained_members.len() + 1, w.len());
        assert_eq!(w.len() + scope.excluded_members.len(), s.len());
        for (key, sha) in &scope.retained_members {
            ensure!(
                s[key] == w[key] && *sha == digest(&s[key]),
                "retained member mismatch {key}"
            );
        }
        for (key, sha) in &scope.excluded_members {
            ensure!(
                !w.contains_key(key) && *sha == digest(&s[key]),
                "omitted member mismatch {key}"
            );
        }
        for name in scope.retained_objects.keys() {
            ensure!(
                scope.links[name]
                    .iter()
                    .all(|t| scope.retained_objects.contains_key(t)),
                "mechanical graph references excluded data"
            );
        }
        assert_eq!(report["expressions"], expr);
        assert_eq!(report["literal_cells"]["Spreadsheet"]["B25"]["unit"], "mm");
        assert_eq!(report["literal_cells"]["Spreadsheet"]["B25"]["value"], 7.);
        assert_eq!(
            report["literal_cells"]["Spreadsheet"]["B25"]["alias"],
            "HoleDepth"
        );
        assert_eq!(report["literal_cells"]["Spreadsheet"]["B26"]["unit"], "deg");
        assert!(report["literal_cells"]["Spreadsheet"].get("B6").is_none());
    }
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to the two local snapshots"]
fn reject_external_commands_and_unbound_quantities() -> Result<()> {
    let source = fixture(CASES[1].0)?;
    let copy = isolate(&source)?;
    let mut entries = motor_guard::archive(&copy.bytes)?;
    for (target, bad) in [
        ("saveall=\"0\"", "saveall=\"1\""),
        ("StringHasher=\"1\"", "StringHasher=\"2\""),
        (
            "name=\"Spreadsheet\" id=\"3834\" />",
            "name=\"Spreadsheet\" id=\"3834\"><Properties Count=\"0\" TransientCount=\"0\"/></Object>",
        ),
        (
            "<Cells Count=\"59\" xlink=\"1\">",
            "<Cells Count=\"0\" xlink=\"1\"><XLinks count=\"0\"/></Cells><Cells Count=\"59\" xlink=\"1\">",
        ),
        ("status=\"50331649\"", "status=\"unknown\""),
        (
            "name=\"License\" type=\"App::PropertyString\"",
            "name=\"License\" type=\"App::PropertyFloat\"",
        ),
        (
            "name=\"ShowHidden\" type=\"App::PropertyBool\"",
            "name=\"ShowHidden\" type=\"App::PropertyInteger\"",
        ),
        ("<Link value=\"Sketch001\"/>", "<Link value=\"Sketch002\"/>"),
        ("<Dep Name=\"Fillet001\"/>", "<Dep Name=\"Sketch001\"/>"),
        (
            "<Link obj=\"Pad003\" sub=\"Edge92\"",
            "<Link obj=\"Pad003\" sub=\"Edge93\"",
        ),
        (
            "Ref=\"Pad003.;#53c:6;:Hed3,E\"",
            "Ref=\"Pad003.;#53c:7;:Hed3,E\"",
        ),
        (
            "shadow=\";#53c:6;:Hed3,E.Edge92\"",
            "shadow=\";#53c:7;:Hed3,E.Edge92\"",
        ),
        (
            "name=\"_Body\" type=\"App::PropertyLinkHidden\"",
            "name=\"_Parent\" type=\"App::PropertyLinkHidden\"",
        ),
        ("Spreadsheet::Sheet", "App::FeaturePython"),
        ("App::LinkExtension", "App::LinkExtensionPython"),
        ("name=\"Body009\"/>", "name=\"Outside\"/>"),
        (
            "file=\"\" stamp=\"\" name=\"Body009\"",
            "file=\"foreign.FCStd\" stamp=\"\" name=\"Body009\"",
        ),
        ("<XLinks count=\"0\">", "<XLinks count=\"1\">"),
        ("=7 mm\" alias=\"HoleDepth", "=1 + 6 mm\" alias=\"HoleDepth"),
        ("=7 mm\" alias=\"HoleDepth", "=7 mm\" alias=\"Hole1D"),
        ("=7 mm\" alias=\"HoleDepth", "=7 inch\" alias=\"HoleDepth"),
        (
            "&lt;&lt;Params&gt;&gt;.HoleDepth",
            "&lt;&lt;Missing&gt;&gt;.HoleDepth",
        ),
        ("&lt;&lt;Params&gt;&gt;.HoleDepth", "foo(7)"),
        ("path=\"Depth\"", "path=\"Proxy\""),
        ("expression=\"21 mm / 2\"", "expression=\"21 mm / 0\""),
        (
            "name=\"LinkExecute\" type=\"App::PropertyString\" status=\"256\">\n                    <String value=\"\"",
            "name=\"LinkExecute\" type=\"App::PropertyString\" status=\"256\">\n                    <String value=\"execute\"",
        ),
        ("type=\"App::PropertyString\"", "type=\"App::PropertyFile\""),
        ("App::PropertyExpressionEngine", "App::PropertyPythonObject"),
        ("<Geometry type=", "<Geometry href=\"file\" type="),
        ("<Link value=\"Sketch001\"/>", "<Link value=\"Missing\"/>"),
        (
            "<Object type=\"PartDesign::Body\"",
            "<Object Invalid=\"1\" type=\"PartDesign::Body\"",
        ),
        (
            "<Object type=\"PartDesign::Body\"",
            "<Object Touched=\"1\" type=\"PartDesign::Body\"",
        ),
        ("file=\"Body.Shape.brp\"", "file=\"Body001.Shape.brp\""),
        ("file=\"Body.Shape.brp\"", "file=\"../Body.Shape.brp\""),
    ] {
        let bytes = changed(&copy.bytes, &entries, "Document.xml", target, bad)?;
        let err = motor_guard::inspect_archive(&bytes, false)
            .expect_err("accepted altered native derivative");
        ensure!(
            !err.to_string().contains("stream order"),
            "rejection unrelated to mutation {bad}"
        );
    }
    for name in [
        "new.FCMacro",
        "GuiDocument.xml",
        "Page.svg",
        "extra.brp",
        "../hidden",
        "document.xml",
    ] {
        entries.insert(name.into(), Vec::new());
        ensure!(
            motor_guard::inspect_archive(&packed(&copy.bytes, &entries)?, false).is_err(),
            "accepted {name}"
        );
        entries.remove(name);
    }
    let mut moved = copy.scope.clone();
    moved.working_identity["Body"]["id"] = 0.into();
    assert!(inspect_working_copy(&copy.bytes, &moved).is_err());
    let mut changed_links = copy.scope.clone();
    changed_links.links.get_mut("Body").unwrap().clear();
    assert!(inspect_working_copy(&copy.bytes, &changed_links).is_err());
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to the two local snapshots"]
fn reject_bad_cache_envelopes_without_running_a_native_parser() -> Result<()> {
    let copy = isolate(&fixture(CASES[0].0)?)?;
    let entries = motor_guard::archive(&copy.bytes)?;
    for (member, target, replacement) in [
        (
            "Body001.Shape.brp",
            "CASCADE Topology V1",
            "CASCADE Topology V8",
        ),
        ("Body001.Shape.brp", "TShapes ", "TShapes 10000000 "),
        ("Body001.Shape.brp", "Locations ", "Locations /path "),
        ("Body001.Shape.Map.txt", "EndMap", "EndMap/extra"),
        (
            "StringHasher.Table.txt",
            "StringTableStart v1 4597",
            "StringTableStart v1 4598",
        ),
        ("StringHasher.Table.txt", "0:g", "0:remote/path"),
    ] {
        let data = changed(&copy.bytes, &entries, member, target, replacement)?;
        let err = motor_guard::inspect_archive(&data, false).unwrap_err();
        ensure!(
            err.to_string().contains("cache envelope"),
            "unexpected rejection at {member}: {err}"
        );
    }
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to the two local snapshots"]
fn reject_cycle_even_when_links_agree_with_declared_dependencies() -> Result<()> {
    let copy = isolate(&fixture(CASES[1].0)?)?;
    let entries = motor_guard::archive(&copy.bytes)?;
    let cycle = changed(
        &copy.bytes,
        &entries,
        "Document.xml",
        "<ObjectDeps Name=\"Sketch001\" Count=\"3\">\n            <Dep Name=\"Spreadsheet\"/>\n            <Dep Name=\"XY_Plane078\"/>",
        "<ObjectDeps Name=\"Sketch001\" Count=\"3\">\n            <Dep Name=\"Spreadsheet\"/>\n            <Dep Name=\"Pad\"/>",
    )?;
    let mutated = changed(
        &cycle,
        &motor_guard::archive(&cycle)?,
        "Document.xml",
        "<Link obj=\"XY_Plane078\" sub=\"\"/>",
        "<Link obj=\"Pad\" sub=\"\"/>",
    )?;
    let err = motor_guard::inspect_archive(&mutated, false).unwrap_err();
    ensure!(
        err.to_string().contains("circular native dependency"),
        "unexpected rejection {err}"
    );
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to the two local snapshots"]
fn reject_unsafe_drawing_or_gui_metadata() -> Result<()> {
    let source = fixture(CASES[1].0)?;
    let mut entries = motor_guard::archive(&source)?;
    for (file, target, bad) in [
        (
            "Document.xml",
            "<Dep Name=\"Hole001\"/>",
            "<Dep Name=\"Page\"/>",
        ),
        (
            "Document.xml",
            "TechDraw::DrawViewAnnotation",
            "TechDraw::FeaturePython",
        ),
        ("GuiDocument.xml", "bnVsbA==", "e30="),
        ("GuiDocument.xml", "json=\"yes\"", "json=\"no\""),
        (
            "GuiDocument.xml",
            "imagePath=\"\"",
            "imagePath=\"foreign.png\"",
        ),
        (
            "GuiDocument.xml",
            "<PersistentObject>",
            "<PersistentObject type=\"unknown\">",
        ),
        (
            "GuiDocument.xml",
            "SketcherWorkbench",
            "UnreviewedWorkbench",
        ),
        ("GuiDocument.xml", "OrthographicCamera", "UnsupportedCamera"),
    ] {
        let bytes = changed(&source, &entries, file, target, bad)?;
        ensure!(isolate(&bytes).is_err(), "accepted unsafe record {bad}");
    }
    let member = entries
        .get_mut("ShapeAppearance")
        .context("missing appearance")?;
    member[28] = 1;
    assert!(isolate(&packed(&source, &entries)?).is_err());
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to the two local snapshots"]
fn validate_external_subelements_and_inherited_topology() -> Result<()> {
    for ((case, _, _, _), expected) in CASES.into_iter().zip([32, 37]) {
        let copy = isolate(&fixture(case)?)?;
        let report = inspect_working_copy(&copy.bytes, &copy.scope)?;
        assert_eq!(report["topology_references"]["verified_shadows"], expected);
        let entries = motor_guard::archive(&copy.bytes)?;
        for (file, a, b) in [
            ("Hole004.Shape.Map.txt", ";#1d45:7.7 0", ";#1d45:6.7 0"),
            ("Revolution.Shape.Map.txt", ";:H-ee4,F 0", ";:H-ee5,F 0"),
            (
                "PolarPattern.Shape.Map.txt",
                "1 0 118 3898 1",
                "1 1 118 3898 1",
            ),
            (
                "Document.xml",
                ";#24a:26;:G0;XTR;:Hee5:8,F.Face12",
                ";#24a:25;:G0;XTR;:Hee5:8,F.Face12",
            ),
        ] {
            let data = changed(&copy.bytes, &entries, file, a, b)?;
            let err = reference::inspect(&data, &copy.scope.working_identity).unwrap_err();
            ensure!(
                err.to_string().contains("element"),
                "unexpected selector rejection {err}"
            );
        }
    }
    Ok(())
}

#[test]
#[ignore = "Requires MCAD_MOTOR_FIXTURES pointing to the two local snapshots"]
fn metadata_preserves_roots_roles_and_topology_shadows() -> Result<()> {
    let copy = isolate(&fixture(CASES[0].0)?)?;
    let entries = motor_guard::archive(&copy.bytes)?;
    let before = retained_metadata(&copy.bytes)?;
    assert_eq!(before.len(), copy.scope.retained_objects.len() + 1);
    for (target, bad) in [
        (
            "https://en.wikipedia.org/wiki/All_rights_reserved",
            "https://example.org/changed",
        ),
        ("name=\"UnitSystem\"", "name=\"OtherSystem\""),
        ("status=\"134217728\"", "status=\"1\""),
        (
            "type=\"Part::AttachExtension\"",
            "type=\"Part::PreviewExtension\"",
        ),
        ("shadow=\";V_Axis.V_Axis\"", "shadow=\";H_Axis.V_Axis\""),
        ("<Link value=\"Sketch001\"/>", "<Link value=\"Sketch002\"/>"),
    ] {
        let data = changed(&copy.bytes, &entries, "Document.xml", target, bad)?;
        ensure!(
            before != retained_metadata(&data)?,
            "missed metadata drift at {target}"
        );
    }
    let data = changed(
        &copy.bytes,
        &entries,
        "Document.xml",
        "=7 mm\" alias=\"HoleDepth",
        "=7.1 mm\" alias=\"HoleDepth",
    )?;
    // Quantity values are protected by the typed expression graph. A
    // permitted value-only change must leave this independent record intact.
    assert_eq!(before, retained_metadata(&data)?);
    Ok(())
}
