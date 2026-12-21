//! Binary payload of FreeCAD's App::PropertyVectorList in double precision.
//! Indexed vertices have a little-endian u32 count followed by XYZ f64 triples.
//! The caller checks polygon simplicity and ownership of the ZIP member.
use anyhow::{Result, ensure};

const HEADER_BYTES: usize = 4;
const POINT_BYTES: usize = 24;

fn size(points: &[[f64; 3]]) -> Result<usize> {
    ensure!(
        (3..=4096).contains(&points.len()),
        "unsupported profile node count"
    );
    ensure!(
        points
            .iter()
            .flatten()
            .all(|v| v.is_finite() && v.abs() < 1e9),
        "invalid profile coordinate"
    );
    Ok(HEADER_BYTES + POINT_BYTES * points.len())
}

pub fn bytes(points: &[[f64; 3]]) -> Result<Vec<u8>> {
    let mut raw = Vec::with_capacity(size(points)?);
    raw.extend_from_slice(&u32::try_from(points.len())?.to_le_bytes());
    for value in points.iter().flatten() {
        raw.extend_from_slice(&value.to_le_bytes());
    }
    Ok(raw)
}

/// Zero tolerance requires identical ordered binary coordinates. For native
/// formulas, bound each point's Euclidean error in millimetres after reload.
pub fn check(raw: &[u8], expected: &[[f64; 3]], tolerance_mm: f64) -> Result<()> {
    ensure!(
        tolerance_mm.is_finite() && tolerance_mm >= 0.,
        "invalid node tolerance"
    );
    ensure!(raw.len() == size(expected)?, "wrong node payload length");
    let (header, triples) = raw.split_at(HEADER_BYTES);
    ensure!(
        u32::from_le_bytes(header.try_into()?) as usize == expected.len(),
        "wrong profile node count"
    );
    for (index, (triple, target)) in triples.chunks_exact(POINT_BYTES).zip(expected).enumerate() {
        let mut distance = 0f64;
        for (encoded, &want) in triple.chunks_exact(8).zip(target) {
            if tolerance_mm == 0. {
                ensure!(
                    encoded == want.to_le_bytes(),
                    "changed binary profile node {index}"
                );
            } else {
                let got = f64::from_le_bytes(encoded.try_into()?);
                ensure!(
                    got.is_finite() && got.abs() < 1e9,
                    "invalid saved profile node {index}"
                );
                distance = libm::hypot(distance, got - want);
            }
        }
        ensure!(
            distance <= tolerance_mm,
            "stale or changed profile node {index}"
        );
    }
    Ok(())
}
