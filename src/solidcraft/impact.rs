//! Syntactic uses only. Body labels, coordinates and declaration names cannot
//! establish feature ancestry. Keep explicit sketch, topology and pattern links.
use serde_json::Value;
use std::collections::BTreeSet;

fn array(value: &Value) -> &[Value] {
    value.as_array().map_or(&[], Vec::as_slice)
}

fn word(c: char) -> bool {
    c.is_ascii_alphanumeric() || c == '_'
}

// A single generated edge can name several producers, including nested blends
// such as F32:+z|F38:blend(F37:+x|F37:+y).
fn topology(reference: &Value, ids: &mut BTreeSet<u64>) {
    for segment in reference.as_str().unwrap_or_default().split_inclusive(':') {
        if let Some(id) = segment
            .strip_suffix(':')
            .and_then(|s| s.rsplit(|c| !word(c)).next())
            .and_then(|name| name.strip_prefix('F'))
            .and_then(|n| n.parse().ok())
        {
            ids.insert(id);
        }
    }
}

pub(super) fn references(source: &Value, parameters: &BTreeSet<String>) -> (Vec<String>, Vec<u64>) {
    let mut names = BTreeSet::new();
    let mut ids = BTreeSet::new();
    let mut expression = |value: &Value| {
        let mut text = value.as_str().unwrap_or_default();
        while !text.is_empty() {
            text = text.trim_start_matches(|c| !word(c));
            let (name, rest) = text.split_at(text.find(|c| !word(c)).unwrap_or(text.len()));
            if parameters.contains(name) && !rest.trim_start().starts_with('(') {
                names.insert(name.to_owned());
            }
            text = rest;
        }
    };

    // Only quantity-bearing fields. param_names contains declarations.
    for field in [
        "/length",
        "/width",
        "/height",
        "/depth",
        "/radius",
        "/distance",
        "/diameter",
        "/angle",
        "/thickness",
        "/plane/distance",
        "/extent/distance",
        "/extent/taper",
        "/hole/cb_depth",
        "/hole/cb_diameter",
        "/hole/cs_angle",
        "/hole/cs_diameter",
        "/pattern/count1",
        "/pattern/count2",
        "/pattern/spacing1",
        "/pattern/spacing2",
    ] {
        if let Some(v) = source.pointer(field) {
            expression(v);
        }
    }
    for field in ["corner", "base", "position", "axis"] {
        for coordinate in array(&source[field]) {
            expression(coordinate);
        }
    }
    let sketch = &source["sketch"];
    for constraint in array(&sketch["constraints"]) {
        expression(&constraint["param"]);
    }
    for point in array(&sketch["points"]) {
        for axis in ["x", "y"] {
            expression(&point["exprs"][axis]);
        }
    }
    let plane = &source["plane"];
    let target = &plane["anchor"]["target"];
    let certificate = &target["certificate"];
    for id in [
        sketch,
        &source["points"]["sketch"],
        &target["origin_feature"],
        &certificate["sketch"],
        &certificate["source_producer"],
        &certificate["source"]["sketch"],
    ] {
        if let Some(id) = id.as_u64() {
            ids.insert(id);
        }
    }
    ids.extend(array(&source["features"]).iter().filter_map(Value::as_u64));
    for field in ["edge_names", "face_names"] {
        for name in array(&source[field]) {
            topology(name, &mut ids);
        }
    }
    if plane["type"] == "face" {
        topology(&plane["name"], &mut ids);
    }
    topology(&target["name"], &mut ids);
    for link in array(&sketch["links"]) {
        topology(&link["face_name"], &mut ids);
    }
    if let Some(id) = source["id"].as_u64() {
        ids.remove(&id);
    }
    (names.into_iter().collect(), ids.into_iter().collect())
}
