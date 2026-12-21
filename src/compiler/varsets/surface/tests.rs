//! Offline tests of the disclosed real files. All modified inputs stay in
//! memory. None of these checks starts an authoring application.
use super::super::patterns::recover;
use super::*;
use std::{
    io::{Cursor, Write},
    path::PathBuf,
};
use zip::{ZipArchive, ZipWriter, write::SimpleFileOptions};

fn input(name: &str) -> Result<(Vec<u8>, Pattern)> {
    let dir =
        PathBuf::from(std::env::var_os("MCAD_PLATE_FIXTURES").context("set MCAD_PLATE_FIXTURES")?);
    let bytes = std::fs::read(dir.join(name))?;
    let p = one(recover(&bytes)?.into_iter())?;
    Ok((bytes, p))
}

fn repackage(bytes: &[u8], document: &str, gui: bool) -> Result<Vec<u8>> {
    let mut zip = ZipArchive::new(Cursor::new(bytes))?;
    let mut out = ZipWriter::new(Cursor::new(Vec::new()));
    for i in 0..zip.len() {
        let item = zip.by_index(i)?;
        match item.name()?.as_ref() {
            "GuiDocument.xml" if !gui => {}
            "Document.xml" => {
                out.start_file("Document.xml", SimpleFileOptions::default())?;
                out.write_all(document.as_bytes())?;
            }
            _ => out.raw_copy_file(item)?,
        }
    }
    Ok(out.finish()?.into_inner())
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn requires_explicit_consistent_visibility() -> Result<()> {
    for path in ["mount_plate.FCStd", "mount_plate_copy.FCStd"] {
        let (bytes, p) = input(path)?;
        let xml = crate::freecad::xml(&bytes)?;
        let with_gui = stock(&bytes, &p)?;
        let headless = stock(&repackage(&bytes, &xml, false)?, &p)?;
        assert_eq!(with_gui, headless);
        assert_eq!(with_gui.len(), 2);
        let key = r#"name="Visibility" type="App::PropertyBool""#;
        let (start, end) = xml.split_once(key).context("visibility")?;
        let missing = format!("{start}name=\"Missing\" type=\"App::PropertyBool\"{end}");
        assert!(stock(&repackage(&bytes, &missing, false)?, &p).is_err());
        let flipped = end.replacen(r#"<Bool value="true""#, r#"<Bool value="false""#, 1);
        assert_ne!(flipped, end);
        let inconsistent = format!("{start}{key}{flipped}");
        let e = stock(&repackage(&bytes, &inconsistent, true)?, &p).unwrap_err();
        assert!(
            format!("{e:#}").contains("visibility disagreement"),
            "{e:#}"
        );
    }
    Ok(())
}

// Subdivide an existing facet and displace its center normal to the plane.
// The 4 μm displacement stays well below the 1 ppm volume guard, exercising
// the independent closest-surface check rather than a metadata mismatch.
fn displace(m: &Mesh, d: f64) -> Result<Mesh> {
    let mut out = m.clone();
    for (i, t) in m.faces.iter().enumerate() {
        let [a, b, c] = t.map(|j| m.points[j]);
        let mid = scale(add(add(a, b), c), 1. / 3.);
        let normal = cross(sub(b, a), sub(c, a));
        let twice_area = dot(normal, normal).sqrt();
        if !(0.3..4.).contains(&twice_area)
            || !(0..3)
                .all(|k| mid[k] > m.bounds_mm[0][k] + 0.01 && mid[k] < m.bounds_mm[1][k] - 0.01)
        {
            continue;
        }
        let [a, b, c] = *t;
        let j = out.points.len();
        out.points.push(add(mid, scale(normal, d / twice_area)));
        out.faces[i] = [a, b, j];
        out.faces.extend([[b, c, j], [c, a, j]]);
        out.volume_mm3 += twice_area * d / 6.;
        return Ok(out);
    }
    bail!("no suitable interior facet")
}

#[test]
#[ignore = "Requires the local, unredistributed FreeCAD plate sources"]
fn bounded_recompute_requires_valid_bodies_and_symmetric_samples() -> Result<()> {
    let (bytes, p) = input("mount_plate.FCStd")?;
    let m = one(stock(&bytes, &p)?.into_iter().filter(|b| b.body != p.body))?;
    assert_eq!(authored_residual(&m, &m)?, 0.);
    let small = displace(&m, CHORD / 2.)?;
    let d = authored_residual(&m, &small)?;
    assert!((d - CHORD / 2.).abs() < 1e-8);
    assert_eq!(authored_residual(&small, &m)?, d);
    let large = displace(&m, CHORD * 2.)?;
    for (a, b) in [(&m, &large), (&large, &m)] {
        let e = authored_residual(a, b).unwrap_err();
        assert!(format!("{e:#}").contains("sample deviates"), "{e:#}");
    }
    let invalid = |edit: fn(&mut Mesh)| {
        let mut x = m.clone();
        edit(&mut x);
        assert!(authored_residual(&m, &x).is_err());
    };
    invalid(|x| x.bounds_mm[0][0] += 0.001);
    invalid(|x| x.volume_mm3 *= 1.000002);
    invalid(|x| x.points[0][0] = f64::NAN);
    invalid(|x| x.faces[0][0] = x.points.len());
    invalid(|x| x.faces[0][0] = x.faces[0][1]);
    invalid(|x| x.faces[0].swap(1, 2));
    invalid(|x| {
        x.faces.pop();
    });
    Ok(())
}

#[test]
#[ignore = "Requires the two local BE4108 model revisions in MCAD_MOTOR_FIXTURES"]
fn measured_motor_instances() -> Result<()> {
    let dir =
        PathBuf::from(std::env::var_os("MCAD_MOTOR_FIXTURES").context("set MCAD_MOTOR_FIXTURES")?);
    let mut target = None;
    for (project, count) in [("motor-31cd107", 4), ("motor-de2210f", 6)] {
        let bytes = std::fs::read(dir.join(project).join("BE4108.FCStd"))?;
        let instances = project_stock(&bytes, "Body001", "Hole")?;
        assert_eq!(instances.len(), count);
        let owner = one(instances.iter().filter(|o| o.object == "Body001"))?;
        if let Some(previous) = target.replace(owner.mesh.clone()) {
            assert_eq!(previous, owner.mesh);
        }
        for m in &instances {
            assert_eq!(frozen_residual(m, m)?, 0.);
            let mut shifted = m.clone();
            shifted.transform[2][3] += 0.001;
            assert!(frozen_residual(m, &shifted).is_err());
        }
        let aliases: Vec<_> = instances.iter().filter(|o| o.object == "Body009").collect();
        if count == 6 {
            assert_eq!(aliases.len(), 2);
            assert_eq!(aliases[0].mesh, aliases[1].mesh);
            assert_ne!(aliases[0].path, aliases[1].path);
            assert_ne!(aliases[0].transform, aliases[1].transform);
            assert!(frozen_residual(aliases[0], aliases[1]).is_err());
        }
    }
    Ok(())
}
