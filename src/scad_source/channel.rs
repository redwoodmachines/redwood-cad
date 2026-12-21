//! Exact, deliberately narrow check for concentric stepped bores. An open
//! through-channel can close or lose a whole wall while all dimensions and
//! the Boolean expression are still individually legal.
use super::Node;
use anyhow::{Result, ensure};

struct Sleeve {
    axis: [f64; 2],
    bottom: f64,
    top: f64,
    radius: f64,
    facets: usize,
}

impl Sleeve {
    fn from_node(node: &Node) -> Option<Self> {
        let mut at = [0.; 3];
        let mut leaf = node;
        loop {
            match leaf {
                Node::Translate { offset, child } => {
                    for (n, v) in at.iter_mut().zip(offset) {
                        *n += v.value;
                    }
                    leaf = child;
                }
                Node::Rotate { degrees, child } if degrees.iter().all(|d| d.value == 0.) => {
                    leaf = child
                }
                _ => break,
            }
        }
        let (h, r, center, n) = match leaf {
            Node::Cylinder {
                height,
                bottom_radius,
                top_radius,
                center,
                facets,
            } if bottom_radius.value == top_radius.value => {
                (height.value, bottom_radius.value, *center, *facets)
            }
            Node::AnalyticCylinder {
                height,
                radius,
                center,
            } => (height.value, radius.value, *center, 0),
            _ => return None,
        };
        let bottom = if center { at[2] - h / 2. } else { at[2] };
        Some(Self {
            axis: [at[0], at[1]],
            bottom,
            top: bottom + h,
            radius: r,
            facets: n,
        })
    }
    fn covered(&self, cutters: &[Self], whole_disk: bool) -> bool {
        let mut end = self.bottom;
        for tool in cutters {
            if tool.bottom > end {
                break;
            }
            if !whole_disk || tool.radius >= self.radius {
                end = end.max(tool.top);
            }
            if end >= self.top {
                return true;
            }
        }
        false
    }
}

fn open_through_bore(base: &Node, tools: &[Node]) -> Result<bool> {
    let Some(stock) = Sleeve::from_node(base) else {
        return Ok(false);
    };
    let mut cutters = vec![];
    for tool in tools {
        let Some(cut) = Sleeve::from_node(tool) else {
            return Ok(false);
        };
        if cut.axis != stock.axis || cut.facets != stock.facets {
            return Ok(false);
        }
        if cut.top > stock.bottom && cut.bottom < stock.top {
            cutters.push(cut);
        }
    }
    cutters.sort_by(|a, b| a.bottom.total_cmp(&b.bottom));
    // A single wider end cut is legitimate facing. Only removal of every
    // cross section is sufficient evidence of an empty Boolean here.
    ensure!(
        !stock.covered(&cutters, true),
        "coaxial cuts remove the entire cylinder"
    );
    Ok(cutters.iter().all(|cut| cut.radius < stock.radius) && stock.covered(&cutters, false))
}

fn collect(node: &Node, states: &mut Vec<bool>) -> Result<()> {
    match node {
        Node::Difference { base, tools } => {
            states.push(open_through_bore(base, tools)?);
            collect(base, states)?;
            for t in tools {
                collect(t, states)?
            }
        }
        Node::Union(children) | Node::Intersection(children) => {
            for n in children {
                collect(n, states)?
            }
        }
        Node::Translate { child, .. } | Node::Rotate { child, .. } => collect(child, states)?,
        _ => {}
    }
    Ok(())
}

pub(super) fn check(node: &Node, prior: Option<&Node>) -> Result<()> {
    let mut current = vec![];
    collect(node, &mut current)?;
    if let Some(parent) = prior {
        let mut before = vec![];
        collect(parent, &mut before)?;
        ensure!(current.len() == before.len(), "Boolean structure changed");
        for (was, now) in before.into_iter().zip(current) {
            ensure!(
                !was || now,
                "could not preserve a through-bore with a continuous wall. Republish this topology change"
            );
        }
    }
    Ok(())
}
