//! Comparison only. Never discard or rewrite the bytes of the actual save.
use super::{
    Context, Map, Node, Result, Scope, Value, attr, ensure, inspect_working_copy, motor_guard, one,
    zip_document,
};
use std::{borrow::Cow, ops::Range};

type Updates = Vec<(Range<usize>, String)>;
pub(super) fn patched(raw: &str, mut updates: Updates) -> Result<String> {
    updates.sort_by_key(|p| p.0.start);
    let mut xml = String::new();
    let mut offset = 0;
    for (range, s) in updates {
        ensure!(range.start >= offset, "overlapping projection ranges");
        xml.push_str(
            raw.get(offset..range.start)
                .context("invalid projection boundary")?,
        );
        xml.push_str(&s);
        offset = range.end;
    }
    xml.push_str(raw.get(offset..).context("invalid projection end")?);
    Ok(xml)
}

pub(super) fn points(result: &Value) -> Result<&serde_json::Map<String, Value>> {
    result["generated_origin_points"]["points"]
        .as_object()
        .context("missing point inventory")
}
fn adjust(n: Node<'_, '_>, key: &str, k: usize, updates: &mut Updates) -> Result<()> {
    let a = n.attribute_node(key).context("missing count")?;
    let revised = a
        .value()
        .parse::<usize>()?
        .checked_sub(k)
        .context("invalid point inventory")?;
    updates.push((a.range_value(), revised.to_string()));
    Ok(())
}

pub(in super::super) fn semantic_view<'a>(data: &'a [u8], scope: &Scope) -> Result<Cow<'a, [u8]>> {
    let report = inspect_working_copy(data, scope)?;
    let added = points(&report)?;
    if added.is_empty() {
        return Ok(Cow::Borrowed(data));
    }
    let entries = motor_guard::archive(data)?;
    let tree = motor_guard::model(&entries)?;
    let root = tree.root_element();
    let objects = one(root, "Objects")?;
    let records = one(root, "ObjectData")?;
    let mut updates = Updates::new();
    for n in [objects, records] {
        adjust(n, "Count", added.len(), &mut updates)?;
    }
    for n in objects.children().filter(Node::is_element) {
        if n.has_tag_name("Object") {
            if added.contains_key(attr(n, "name")?) {
                updates.push((n.range(), String::new()));
            }
        } else {
            let key = attr(n, "Name")?;
            if added.contains_key(key) {
                updates.push((n.range(), String::new()));
                continue;
            }
            for d in n.children().filter(Node::is_element) {
                if added.contains_key(attr(d, "Name")?) {
                    adjust(n, "Count", 1, &mut updates)?;
                    updates.push((d.range(), String::new()));
                }
            }
        }
    }
    for n in records.children().filter(Node::is_element) {
        let key = attr(n, "name")?;
        if added.contains_key(key) {
            updates.push((n.range(), String::new()));
            continue;
        }
        if scope.retained_objects.get(key).map(String::as_str) != Some("App::Origin") {
            continue;
        }
        let props = one(n, "Properties")?;
        let p = props
            .children()
            .find(|c| c.attribute("name") == Some("OriginFeatures"))
            .context("missing origin features")?;
        let members = one(p, "LinkList")?;
        let datum = members
            .children()
            .find(|c| c.attribute("value").is_some_and(|k| added.contains_key(k)))
            .context("missing origin point")?;
        ensure!(
            added[attr(datum, "value")?]["origin"] == key,
            "changed point ownership"
        );
        adjust(members, "count", 1, &mut updates)?;
        updates.push((datum.range(), String::new()));
    }
    let xml = patched(tree.input_text(), updates)?;
    let keep = entries
        .keys()
        .filter(|n| *n != "Document.xml")
        .map(|k| (k.clone(), String::new()))
        .collect::<Map<_, _>>();
    let view = zip_document(data, xml.as_bytes(), &entries, &keep)?;
    let checked = inspect_working_copy(&view, scope)?;
    ensure!(
        points(&checked)?.is_empty(),
        "unexpected point after projection"
    );
    Ok(Cow::Owned(view))
}
