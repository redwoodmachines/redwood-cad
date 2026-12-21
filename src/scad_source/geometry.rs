use super::{
    Affine, Analysis, Csg, Dim, Node, Span,
    linear::{Forms, substitute},
    specialize::Links,
    syntax::{Call, Counter, Domain, Iteration, Module, Statement},
};
use anyhow::{Context, Result, bail, ensure};
use std::collections::{BTreeMap, BTreeSet};
mod profile;
pub(crate) use profile::validate_convex_stations;

fn literal(value: f64) -> Dim {
    Dim {
        value,
        binding: None,
    }
}
fn union(mut roots: Vec<Node>) -> Option<Node> {
    if roots.len() <= 1 {
        roots.pop()
    } else {
        Some(Node::Union(roots))
    }
}

#[derive(Clone, Copy)]
enum OperandMode {
    Union,
    Cut,
    Required,
}

struct Compiler<'a> {
    analysis: &'a Analysis<'a>,
    capture_derived: bool,
    links: Links,
    modules: BTreeMap<&'a str, &'a Module>,
    active_modules: BTreeSet<&'a str>,
    remaining: usize,
    offsets: usize,
    profile_points: usize,
    locals: BTreeMap<String, Option<f64>>,
    flags: BTreeMap<String, Option<bool>>,
    local_forms: Forms,
    /// The body passed to a wrapper is evaluated in its caller's lexical
    /// context. Nested wrappers can forward children() to that context.
    children: Vec<(&'a [Statement], Option<usize>)>,
    caller: Option<usize>,
    frames: usize,
}
pub(super) fn compile(a: &Analysis<'_>) -> Result<Csg> {
    Ok(lower(a, false)?.0)
}
pub(super) fn lower(a: &Analysis<'_>, capture_derived: bool) -> Result<(Csg, Links)> {
    let mut ctx = Compiler {
        analysis: a,
        capture_derived,
        links: Links::default(),
        modules: BTreeMap::new(),
        active_modules: BTreeSet::new(),
        remaining: 12000,
        offsets: 12,
        profile_points: 65_536,
        locals: BTreeMap::new(),
        flags: BTreeMap::new(),
        local_forms: Forms::new(),
        children: Vec::new(),
        caller: None,
        frames: 4096.min(20_000_000 / a.tokens.len().max(1)),
    };
    ensure!(a.file.unknown.is_empty(), "ambiguous source names");
    for s in &a.file.statements {
        if let Statement::Module(def) = s {
            let name = &def.name;
            ensure!(
                !matches!(
                    name.as_str(),
                    "cube"
                        | "cylinder"
                        | "translate"
                        | "scale"
                        | "mirror"
                        | "square"
                        | "circle"
                        | "polygon"
                        | "offset"
                        | "hull"
                        | "rotate_extrude"
                        | "linear_extrude"
                        | "rotate"
                        | "color"
                        | "union"
                        | "difference"
                        | "intersection"
                        | "minkowski"
                        | "if"
                        | "children"
                        | "for"
                ) && ctx.modules.insert(name, def).is_none(),
                "shadowed module {name}"
            );
        }
    }
    let root = union(ctx.sequence(&a.file.statements, 0)?).context("empty geometry")?;
    super::channel::check(&root, None)?;
    Ok((
        Csg {
            source_sha256: a.source.source_sha256.clone(),
            root,
        },
        ctx.links,
    ))
}

impl<'a> Compiler<'a> {
    fn sequence(&mut self, ops: &'a [Statement], depth: usize) -> Result<Vec<Node>> {
        self.expand(ops, depth, OperandMode::Union)
    }

    /// Empty additive operands and inactive subtraction tools contribute
    /// nothing. Never promote a cutting tool when the base is absent.
    fn expand(
        &mut self,
        ops: &'a [Statement],
        depth: usize,
        mode: OperandMode,
    ) -> Result<Vec<Node>> {
        ensure!(depth <= 48, "recursive or deeply nested module");
        let mut result = vec![];
        for stmt in ops {
            self.remaining = self
                .remaining
                .checked_sub(1)
                .context("expanded CSG budget exceeded")?;
            let next = match stmt {
                Statement::Scalar => continue,
                Statement::Module(..) => {
                    ensure!(depth == 0, "nested module declaration");
                    continue;
                }
                Statement::Unsupported(reason) => bail!("unsupported OpenSCAD geometry: {reason}"),
                Statement::Call(call) if call.kind == "children" => {
                    self.child_nodes(call, depth + 1, mode)?
                }
                Statement::Call(call) => {
                    let mut node = self.node(call, depth + 1)?;
                    if self.capture_derived
                        && !self.locals.is_empty()
                        && let Some(n) = &mut node
                    {
                        self.links.capture(self.analysis, &self.local_forms, n)?;
                    }
                    node
                }
                Statement::Repeat(counters, body) => self.repeat(counters, body, depth + 1)?,
                Statement::Choose {
                    scope,
                    condition,
                    yes,
                    no,
                } => {
                    let a = self.analysis;
                    let active = a
                        .file
                        .boolean(scope, *condition, &a.tokens, &self.flags)
                        .context("unsupported OpenSCAD condition")?;
                    let chosen = self.sequence(if active { yes } else { no }, depth + 1)?;
                    ensure!(
                        chosen.len() <= 1 || matches!(mode, OperandMode::Union),
                        "ambiguous conditional grouping in a boolean operation"
                    );
                    union(chosen)
                }
            };
            ensure!(
                next.is_some()
                    || matches!(mode, OperandMode::Union)
                    || !result.is_empty() && matches!(mode, OperandMode::Cut),
                "empty boolean operand"
            );
            result.extend(next);
        }
        Ok(result)
    }
    /// A change to loop bounds may change topology, so those inputs are
    /// source-only. Ordinary arguments retain their symbolic dependencies.
    fn argument(&mut self, scope: &str, span: Span, parameter: Option<&String>) -> Result<f64> {
        let a = self.analysis;
        if self.capture_derived {
            for name in super::expr::dependencies(&span.words(&a.tokens)) {
                if let Some(id) = a.file.lookup(scope, &name) {
                    if let Some(key) = parameter {
                        self.links
                            .arguments
                            .entry(key.clone())
                            .or_default()
                            .insert(id.clone());
                    } else {
                        self.links.fixed.insert(id.clone());
                    }
                }
            }
        }
        let n = super::evaluate_span(scope, span, &a.file, &a.tokens, &mut self.locals.clone(), 0)
            .context("unsupported module argument or range expression")?;
        ensure!(Domain::Number.permits(n), "argument out of bounds");
        Ok(n)
    }

    fn invoke(&mut self, op: &'a Call, depth: usize) -> Result<Option<Node>> {
        let name = &op.kind;
        let def = *self
            .modules
            .get(name.as_str())
            .with_context(|| format!("unknown operation {name}"))?;
        let a = self.analysis;
        let arguments = def.arguments(op, &a.tokens)?;
        ensure!(self.active_modules.insert(name), "recursive module {name}");
        if !def.parameters.is_empty() {
            self.frames = self
                .frames
                .checked_sub(1)
                .context("specialization budget exceeded")?;
        }
        for (symbol, span) in def.parameters.iter().zip(arguments) {
            let Some(span) = span.filter(|s| s.0 + 1 != s.1 || a.tokens[s.0].text != "undef")
            else {
                self.flags.insert(symbol.clone(), None);
                continue;
            };
            if let Some(flag) = a.file.boolean(&op.scope, span, &a.tokens, &self.flags) {
                self.flags.insert(symbol.clone(), Some(flag));
                continue;
            }
            let n = self.argument(&op.scope, span, Some(symbol))?;
            if self.capture_derived {
                let form = substitute(a, &op.scope, span, &self.local_forms, n);
                self.local_forms.insert(symbol.clone(), form);
            }
            self.locals.insert(symbol.clone(), Some(n));
        }
        let parent = self.caller.replace(self.children.len());
        self.children.push((&op.children, parent));
        let result = union(self.sequence(&def.body, depth)?);
        self.children.pop();
        self.caller = parent;
        for symbol in &def.parameters {
            self.flags.remove(symbol);
            self.locals.remove(symbol);
            self.local_forms.remove(symbol);
        }
        self.active_modules.remove(name.as_str());
        Ok(result)
    }

    fn child_nodes(
        &mut self,
        op: &'a Call,
        depth: usize,
        mode: OperandMode,
    ) -> Result<Option<Node>> {
        ensure!(
            op.arguments.is_empty() && op.children.is_empty(),
            "only children() is supported"
        );
        let index = self.caller.context("children() outside a module")?;
        let (body, parent) = self.children[index];
        self.caller = parent;
        let result = self.sequence(body, depth)?;
        self.caller = Some(index);
        ensure!(
            result.len() <= 1 || matches!(mode, OperandMode::Union),
            "ambiguous children() grouping in a boolean operation"
        );
        Ok(union(result))
    }

    fn loop_axis(&mut self, c: &Counter, limit: usize) -> Result<Vec<(f64, Option<Affine>)>> {
        let (start, step, end) = match &c.values {
            Iteration::List(items) => {
                ensure!(
                    !items.is_empty() && items.len() <= limit,
                    "loop expansion budget exceeded"
                );
                // A fixed-length list preserves authored order and repeated
                // items. Each item has its own exact parameter substitution.
                return items
                    .iter()
                    .map(|&span| {
                        let n = self.argument(&c.scope, span, Some(&c.symbol))?;
                        let form = if self.capture_derived {
                            substitute(self.analysis, &c.scope, span, &self.local_forms, n)
                        } else {
                            None
                        };
                        Ok((n, form))
                    })
                    .collect();
            }
            Iteration::Range { start, step, end } => (*start, *step, *end),
        };
        // Restrict bounds and steps to multiples of 1/1024. Integer ticks
        // keep endpoint inclusion unambiguous even for fractional pitch.
        const TICKS: f64 = 1024.;
        let mut ticks = |span| -> Result<i64> {
            let v = self.argument(&c.scope, span, None)? * TICKS;
            ensure!(v.fract() == 0., "inexact loop step or endpoint");
            Ok(v as i64)
        };
        let start = ticks(start)?;
        let step = match step {
            Some(s) => ticks(s)?,
            None => TICKS as i64,
        };
        let end = ticks(end)?;
        ensure!(
            step != 0 && (end == start || (end - start).signum() == step.signum()),
            "ambiguous loop direction"
        );
        let count = usize::try_from((end - start) / step + 1)?;
        ensure!(count <= limit, "loop expansion budget exceeded");
        Ok((0..count)
            .map(|i| {
                let value = (start + i as i64 * step) as f64 / TICKS;
                let form = self.capture_derived.then(|| Affine {
                    constant: value,
                    ..Default::default()
                });
                (value, form)
            })
            .collect())
    }

    fn repeat(
        &mut self,
        counters: &[Counter],
        body: &'a [Statement],
        depth: usize,
    ) -> Result<Option<Node>> {
        let mut axes = Vec::new();
        let mut rows = 1usize;
        for c in counters {
            // Check the Cartesian product before allocating each axis.
            let values = self.loop_axis(c, self.frames / rows)?;
            rows *= values.len();
            axes.push((&c.symbol, values));
        }
        self.frames = self
            .frames
            .checked_sub(rows)
            .context("loop expansion budget exceeded")?;
        let mut nodes = Vec::new();
        for mut index in 0..rows {
            for &(symbol, ref values) in axes.iter().rev() {
                let (value, form) = &values[index % values.len()];
                index /= values.len();
                self.locals.insert(symbol.clone(), Some(*value));
                if self.capture_derived {
                    self.local_forms.insert(symbol.clone(), form.clone());
                }
            }
            nodes.extend(self.sequence(body, depth)?);
        }
        for c in counters {
            self.locals.remove(&c.symbol);
            self.local_forms.remove(&c.symbol);
        }
        // A for statement is one implicit union, including in difference().
        Ok(union(nodes))
    }
    fn dimension(&self, id: &str) -> Result<Dim> {
        let a = self.analysis;
        let input = a.source.bindings.get(id).context("unresolved field")?;
        let value = input
            .value
            .or_else(|| {
                if self.locals.is_empty() {
                    return None;
                }
                super::resolve(id, &a.file, &a.tokens, &mut self.locals.clone(), 0)
            })
            .with_context(|| format!("unresolved expression at {id}"))?;
        let slot = &a.file.fields[id];
        ensure!(slot.domain.permits(value), "out-of-range dimension at {id}");
        let binding = if input.writable && input.unit_conflicts.is_empty() {
            Some(id.to_owned())
        } else {
            let words = slot.body.words(&a.tokens);
            if let [key] = words.as_slice() {
                a.file
                    .lookup(&slot.scope, key)
                    .filter(|name| {
                        a.source
                            .bindings
                            .get(*name)
                            .is_some_and(|b| b.writable && b.unit_conflicts.is_empty())
                    })
                    .cloned()
            } else {
                None
            }
        };
        let binding = binding.or_else(|| {
            (self.capture_derived && input.unit == super::Unit::Length)
                .then(|| format!("derived:{id}"))
        });
        Ok(Dim { value, binding })
    }
    fn node(&mut self, op: &'a Call, depth: usize) -> Result<Option<Node>> {
        let cells = &op.slots;
        let single = |name: &str| {
            self.dimension(
                cells
                    .get(name)
                    .with_context(|| format!("missing {}.{name}", op.kind))?,
            )
        };
        // Only the parser's short Euler and translation vectors omit axes.
        // Padding is implicit geometry, never an additional source driver.
        let vector = || {
            let axis = |name| {
                if cells.contains_key(name) {
                    single(name)
                } else {
                    Ok(literal(0.))
                }
            };
            Ok::<_, anyhow::Error>([single("x")?, axis("y")?, axis("z")?])
        };
        let named_vector = |arg: &str| -> Result<Option<[Dim; 3]>> {
            let Some(slot) = cells
                .get(arg)
                .and_then(|id| self.analysis.file.fields.get(id))
            else {
                return Ok(None);
            };
            let words = slot.body.words(&self.analysis.tokens);
            let [name] = words.as_slice() else {
                return Ok(None);
            };
            let Some([x, y, z]) = self.analysis.file.vector(&slot.scope, name) else {
                return Ok(None);
            };
            let dimensions = [self.dimension(x)?, self.dimension(y)?, self.dimension(z)?];
            ensure!(
                dimensions.iter().all(|v| slot.domain.permits(v.value)),
                "invalid vector used in {}.{arg}",
                op.kind
            );
            Ok(Some(dimensions))
        };
        let center = op.center;
        match op.kind.as_str() {
            "rotate_extrude" => self.revolve(op).map(Some),
            "linear_extrude" => self.extrude(op).map(Some),
            "hull" => {
                let children = self.sequence(&op.children, depth)?;
                self.join_rounds(children).map(Some)
            }
            "cube" => {
                ensure!(op.children.is_empty(), "cube cannot have children");
                let size = if let Some(size) = named_vector("size")? {
                    size
                } else if cells.contains_key("size") {
                    let x = single("size")?;
                    [x.clone(), x.clone(), x]
                } else if cells.is_empty() {
                    [literal(1.), literal(1.), literal(1.)]
                } else {
                    vector()?
                };
                Ok(Some(Node::Cube { size, center }))
            }
            "cylinder" => {
                ensure!(op.children.is_empty(), "cylinder cannot have children");
                let height = if cells.contains_key("h") {
                    single("h")?
                } else {
                    literal(1.)
                };
                let radius = |r: &str, d: &str| -> Result<Dim> {
                    ensure!(
                        !(cells.contains_key(r) && cells.contains_key(d)),
                        "ambiguous radius"
                    );
                    if cells.contains_key(r) {
                        single(r)
                    } else if cells.contains_key(d) {
                        let diameter = single(d)?;
                        Ok(Dim {
                            value: diameter.value * 0.5,
                            binding: diameter.binding.map(|key| format!("diameter:{key}")),
                        })
                    } else {
                        Ok(literal(1.))
                    }
                };
                let (bottom_radius, top_radius) =
                    if cells.contains_key("r") || cells.contains_key("d") {
                        ensure!(
                            ["r1", "r2", "d1", "d2"]
                                .iter()
                                .all(|key| !cells.contains_key(*key)),
                            "mixed cylinder radius modes"
                        );
                        let r = radius("r", "d")?;
                        (r.clone(), r)
                    } else {
                        (radius("r1", "d1")?, radius("r2", "d2")?)
                    };
                let r = bottom_radius.value.max(top_radius.value);
                ensure!(r > 0., "both radii are zero");
                let mut quality = |key: &str, default: f64| -> Result<f64> {
                    let id = cells
                        .get(key)
                        .or_else(|| self.analysis.file.lookup(&op.scope, &format!("${key}")));
                    if let Some(id) = id {
                        if self.capture_derived {
                            self.links.fixed.insert(id.clone());
                        }
                        Ok(self.dimension(id)?.value)
                    } else {
                        Ok(default)
                    }
                };
                let facets = quality("fn", 0.)?;
                let facets = if facets > 0. {
                    facets
                } else {
                    let fa = quality("fa", 12.)?.max(0.01);
                    let fs = quality("fs", 2.)?.max(0.01);
                    (360.0 / fa)
                        .min(std::f64::consts::TAU * r / fs)
                        .max(5.)
                        .ceil()
                };
                ensure!(
                    (3. ..=4096.).contains(&facets) && facets.fract() == 0.,
                    "unsupported tessellation"
                );
                Ok(Some(Node::Cylinder {
                    height,
                    bottom_radius,
                    top_radius,
                    center,
                    facets: facets as usize,
                }))
            }
            "scale" | "mirror" => {
                let values = match named_vector("v")? {
                    Some(v) => v,
                    None => vector()?,
                };
                let mut factors = values.map(|x| x.value);
                if op.kind == "mirror" {
                    ensure!(
                        factors.iter().filter(|&&x| x != 0.).count() == 1,
                        "only coordinate-plane mirrors supported"
                    );
                    factors = factors.map(|x| if x == 0. { 1. } else { -1. });
                }
                if self.capture_derived {
                    // The scale controls slope and orientation. Factor inputs
                    // can be edited in source, never as native lengths.
                    self.links.fixed.extend(cells.values().cloned());
                }
                let Some(root) = union(self.sequence(&op.children, depth)?) else {
                    return Ok(None);
                };
                super::scale::apply(root, factors, &mut self.remaining, |k, d| {
                    self.links
                        .mix(self.analysis, &[(k, d)], self.capture_derived)
                })
                .map(Some)
            }
            "translate" => {
                let offset = match named_vector("v")? {
                    Some(v) => v,
                    None => vector()?,
                };
                Ok(
                    union(self.sequence(&op.children, depth)?).map(|child| Node::Translate {
                        offset,
                        child: Box::new(child),
                    }),
                )
            }
            "rotate" => {
                let degrees = if let Some(angles) = named_vector("a")? {
                    ensure!(op.axis.is_none(), "ambiguous Euler rotation and axis");
                    angles
                } else if cells.contains_key("a") {
                    let mut angles = [literal(0.), literal(0.), literal(0.)];
                    angles[op.axis.unwrap_or(2)] = single("a")?;
                    angles
                } else {
                    ensure!(op.axis.is_none(), "ambiguous Euler rotation and axis");
                    vector()?
                };
                if self.capture_derived {
                    self.links.fixed.extend(cells.values().cloned());
                }
                Ok(
                    union(self.sequence(&op.children, depth)?).map(|child| Node::Rotate {
                        degrees,
                        child: Box::new(child),
                    }),
                )
            }
            // A literal color affects preview only. Its exact spelling
            // remains in the source when any mechanical input is edited.
            "color" => {
                let [name] = op.arguments.as_slice() else {
                    bail!("expected a single color name")
                };
                ensure!(
                    name.0 + 1 == name.1 && self.analysis.tokens[name.0].text.starts_with('"'),
                    "expected literal color name"
                );
                Ok(union(self.sequence(&op.children, depth)?))
            }
            "union" => Ok(union(self.sequence(&op.children, depth)?)),
            "intersection" => {
                let roots = self.expand(&op.children, depth, OperandMode::Required)?;
                ensure!(!roots.is_empty(), "empty intersection");
                Ok(Some(Node::Intersection(roots)))
            }
            "difference" => {
                let mut roots = self
                    .expand(&op.children, depth, OperandMode::Cut)?
                    .into_iter();
                let base = Box::new(roots.next().context("missing difference base")?);
                let tools: Vec<_> = roots.collect();
                ensure!(!tools.is_empty(), "empty subtraction");
                Ok(Some(Node::Difference { base, tools }))
            }
            "minkowski" => {
                let pair = self.expand(&op.children, depth, OperandMode::Required)?;
                self.remaining = self
                    .remaining
                    .checked_sub(12)
                    .context("expanded CSG budget exceeded")?;
                super::minkowski::rounded_box(&pair, |terms| {
                    self.links.mix(self.analysis, terms, self.capture_derived)
                })
                .map(Some)
            }
            _ => self.invoke(op, depth),
        }
    }
}
