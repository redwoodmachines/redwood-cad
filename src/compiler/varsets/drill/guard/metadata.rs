//! A second independent check on non-geometric data. Compare mechanical
//! saves produced by the same trusted host, after a no-op migration of the
//! archived source. No application-version remap is inferred here.
use super::{Map, Node, Result, attr, digest, ensure, motor_guard, one};
type Item<'a> = Node<'a, 'a>;
type Fields<'a> = Map<&'a str, &'a str>;

fn attrs(n: Item<'_>) -> Fields<'_> {
    n.attributes().map(|a| (a.name(), a.value())).collect()
}

fn fingerprint(owner: &str, object: Item<'_>, identity: Fields<'_>) -> Result<String> {
    let mut extensions = Map::new();
    let mut groups = object.children().filter(|x| x.has_tag_name("Extensions"));
    if let Some(group) = groups.next() {
        for extension in group.children().filter(Node::is_element) {
            ensure!(
                extension.has_tag_name("Extension")
                    && !extension.children().any(|x| x.is_element())
                    && extensions
                        .insert(attr(extension, "name")?, attrs(extension))
                        .is_none(),
                "unverified native extension on {owner}"
            );
        }
        ensure!(
            groups.next().is_none() && attr(group, "Count")?.parse::<usize>()? == extensions.len(),
            "inconsistent native extensions"
        );
    }
    let properties = one(object, "Properties")?;
    let mut fields = Map::new();
    for p in properties.children().filter(Node::is_element) {
        let name = attr(p, "name")?;
        let kind = attr(p, "type")?;
        let mut rows = Vec::new();
        let protect = owner == "$document"
            || kind.starts_with("App::PropertyLink")
            || kind.starts_with("App::PropertyXLink");
        if protect {
            // Keep actual subelement and persistent shadow. Attributes are
            // unordered, while repeated links preserve their native order.
            for n in p.descendants().skip(1).filter(Node::is_element) {
                rows.push((
                    n.tag_name().name(),
                    attrs(n),
                    n.children().filter(Node::is_element).count(),
                ));
            }
        }
        // Status belongs to the property, including future visibility,
        // mutability and transient roles. Capture every attribute literally.
        ensure!(
            fields
                .insert(name, (p.tag_name().name(), attrs(p), rows))
                .is_none(),
            "duplicate metadata on {owner}.{name}"
        );
    }
    let value = (
        identity,
        attrs(object),
        extensions,
        attrs(properties),
        fields,
    );
    Ok(digest(&serde_json::to_vec(&value)?))
}

pub(in super::super) fn retained_metadata(bytes: &[u8]) -> Result<Map<String, String>> {
    let entries = motor_guard::archive(bytes)?;
    let model = motor_guard::model(&entries)?;
    let root = model.root_element();
    let mut declaration = Map::new();
    for o in one(root, "Objects")?
        .children()
        .filter(|n| n.has_tag_name("Object"))
    {
        ensure!(
            declaration.insert(attr(o, "name")?, attrs(o)).is_none(),
            "duplicate native declaration"
        );
    }
    let mut owners = Map::new();
    owners.insert(
        "$document".to_owned(),
        fingerprint("$document", root, Fields::new())?,
    );
    for o in one(root, "ObjectData")?.children().filter(Node::is_element) {
        let name = attr(o, "name")?;
        let Some(identity) = declaration.remove(name) else {
            anyhow::bail!("unknown or duplicate native owner")
        };
        ensure!(
            owners
                .insert(name.to_owned(), fingerprint(name, o, identity)?)
                .is_none(),
            "ambiguous native owner"
        );
    }
    ensure!(declaration.is_empty(), "missing native metadata");
    Ok(owners)
}
