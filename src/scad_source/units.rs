//! Infer source roles from lexical uses, independently of current values.
//! Roles follow signs, sums, numeric divisors and known dimensionless
//! factors. Multiplication by a number alone is ambiguous: in a rotation
//! it can be an angle per step times an index, or a multiple of an angle.
//! OpenSCAD's rotate(a) and sin/cos/tan consume degrees. The axis of
//! rotate(a, v) is a direction, and a trigonometric result is a scalar.
//!
//! https://en.wikibooks.org/wiki/OpenSCAD_User_Manual/Transformations#rotate
//! https://en.wikibooks.org/wiki/OpenSCAD_User_Manual/Mathematical_Functions
use super::{
    Unit,
    lex::{Span, Token, reference},
    syntax::{Iteration, Module, Program, Statement},
};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Default)]
struct Uses<'a> {
    roles: BTreeMap<&'a str, u8>,
    // Source of a role -> declarations which must carry that same role.
    links: BTreeMap<&'a str, Vec<&'a str>>,
}

#[derive(Default, Clone, Copy, PartialEq)]
enum Factor {
    #[default]
    Unknown,
    Literal,
    Scalar,
}

#[derive(Default)]
struct Flow<'a> {
    names: Vec<&'a str>,
    factor: Factor,
}
impl<'a> Flow<'a> {
    fn factor(factor: Factor) -> Self {
        Self {
            factor,
            names: vec![],
        }
    }
    fn sum(mut self, mut rhs: Self) -> Self {
        self.names.append(&mut rhs.names);
        if self.factor != rhs.factor {
            self.factor = Factor::Unknown;
        }
        self
    }
}

struct Reader<'a, 't> {
    program: &'a Program,
    scope: &'t str,
    tokens: &'t [Token<'t>],
    index: usize,
    typed: Vec<(Flow<'a>, Unit)>,
}

impl<'a> Reader<'a, '_> {
    fn peek(&self) -> Option<&str> {
        Some(self.tokens.get(self.index)?.text)
    }
    fn expr(&mut self, min: u8, depth: usize) -> Option<Flow<'a>> {
        if depth >= 48 {
            return None;
        }
        let head = self.tokens.get(self.index)?.text;
        self.index += 1;
        let mut lhs = match head {
            "+" | "-" => self.expr(5, depth + 1)?,
            "(" => {
                let inner = self.expr(0, depth + 1)?;
                if self.peek()? != ")" {
                    return None;
                }
                self.index += 1;
                inner
            }
            name if reference(name) && self.peek() == Some("(") => {
                self.index += 1;
                let mut args = vec![];
                loop {
                    args.push(self.expr(0, depth + 1)?);
                    let end = self.peek()? == ")";
                    if !end && self.peek()? != "," {
                        return None;
                    }
                    self.index += 1;
                    if end {
                        break;
                    }
                }
                if self.program.shadowed.contains(name) {
                    Flow::default()
                } else {
                    match (name, args.len()) {
                        ("sin" | "cos" | "tan", 1) => {
                            self.typed.push((args.pop()?, Unit::Degrees));
                            Flow::factor(Factor::Scalar)
                        }
                        ("asin" | "acos" | "atan", 1) => {
                            self.typed.push((args.pop()?, Unit::Unitless));
                            Flow::default()
                        }
                        ("abs" | "floor" | "ceil" | "round", 1) => args.pop()?,
                        ("min" | "max", 2..) => args.into_iter().reduce(Flow::sum)?,
                        _ => Flow::default(),
                    }
                }
            }
            name if reference(name) => {
                if let Some(ids) = self.program.referents(self.scope, name) {
                    Flow {
                        names: ids.iter().map(String::as_str).collect(),
                        factor: Factor::Unknown,
                    }
                } else {
                    Flow::default()
                }
            }
            literal if literal.parse::<f64>().is_ok_and(f64::is_finite) => {
                Flow::factor(Factor::Literal)
            }
            _ => return None,
        };
        while let Some(token) = self.tokens.get(self.index) {
            let op = token.text;
            let rank = match op {
                "+" | "-" => 1,
                "*" | "/" | "%" => 3,
                "^" => 6,
                _ => break,
            };
            if rank < min {
                break;
            }
            self.index += 1;
            let rhs = self.expr(if op == "^" { rank } else { rank + 1 }, depth + 1)?;
            lhs = match op {
                "+" | "-" | "%" => lhs.sum(rhs),
                "/" if rhs.factor != Factor::Unknown => lhs,
                "*" if rhs.factor == Factor::Scalar => lhs,
                "*" if lhs.factor == Factor::Scalar => rhs,
                "*" if lhs.factor == Factor::Literal && rhs.factor == Factor::Literal => lhs,
                _ => Flow::default(),
            };
        }
        Some(lhs)
    }
}

const ROLES: [Unit; 4] = [Unit::Length, Unit::Degrees, Unit::Count, Unit::Unitless];
fn bit(role: Unit) -> u8 {
    1 << role as u8
}

impl<'a> Uses<'a> {
    fn expression(
        &mut self,
        id: &'a str,
        p: &'a Program,
        scope: &str,
        body: Span,
        tokens: &[Token<'_>],
    ) {
        if body.1 - body.0 > 4096 {
            return;
        }
        let mut r = Reader {
            program: p,
            scope,
            tokens: &tokens[body.0..body.1],
            index: 0,
            typed: vec![],
        };
        let Some(flow) = r.expr(0, 0) else {
            return;
        };
        if r.index != r.tokens.len() {
            return;
        }
        if !flow.names.is_empty() {
            self.links.entry(id).or_default().extend(flow.names);
        }
        for (arg, role) in r.typed {
            for name in arg.names {
                *self.roles.entry(name).or_default() |= bit(role);
            }
        }
    }
    fn arguments(
        &mut self,
        stmts: &'a [Statement],
        modules: &BTreeMap<&str, Option<&'a Module>>,
        p: &'a Program,
        t: &[Token<'_>],
    ) {
        for s in stmts {
            match s {
                Statement::Module(m) => self.arguments(&m.body, modules, p, t),
                Statement::Call(c) => {
                    if modules.contains_key(c.kind.as_str()) {
                        // A source module can replace a primitive with the
                        // same name. Its arguments have no built-in meaning.
                        for key in c.slots.values() {
                            self.roles.remove(key.as_str());
                        }
                    }
                    if let Some(Some(m)) = modules.get(c.kind.as_str())
                        && let Ok(args) = m.arguments(c, t)
                    {
                        for (symbol, body) in m.parameters.iter().zip(args) {
                            if let Some(span) = body {
                                self.expression(symbol, p, &c.scope, span, t);
                            }
                        }
                    }
                    self.arguments(&c.children, modules, p, t);
                }
                Statement::Repeat(counters, body) => {
                    for c in counters {
                        let mut link = |span| self.expression(&c.symbol, p, &c.scope, span, t);
                        match &c.values {
                            Iteration::List(items) => items.iter().copied().for_each(link),
                            Iteration::Range { start, step, end } => {
                                link(*start);
                                if let Some(span) = step {
                                    link(*span);
                                }
                                link(*end);
                            }
                        }
                    }
                    self.arguments(body, modules, p, t);
                }
                Statement::Choose { yes, no, .. } => {
                    self.arguments(yes, modules, p, t);
                    self.arguments(no, modules, p, t);
                }
                _ => {}
            }
        }
    }
    fn propagate(&mut self) {
        // At most four distinct facts per lexical symbol, even for cyclic
        // references or a module called from several incompatible sites.
        let mut todo: Vec<_> = self.roles.iter().map(|(&k, &v)| (k, v)).collect();
        while let Some((id, roles)) = todo.pop() {
            if let Some(names) = self.links.get(id) {
                for &name in names {
                    let slot = self.roles.entry(name).or_default();
                    let new = roles & !*slot;
                    if new != 0 {
                        *slot |= new;
                        todo.push((name, new));
                    }
                }
            }
        }
    }
}

pub(super) fn infer<'a>(
    p: &'a Program,
    tokens: &[Token<'_>],
    declarations: &BTreeSet<&'a String>,
) -> BTreeMap<&'a str, (Unit, Vec<Unit>)> {
    let mut g = Uses::default();
    let mut direct = BTreeSet::new();
    let mut modules = BTreeMap::new();
    for s in &p.statements {
        if let Statement::Module(m) = s {
            modules
                .entry(m.name.as_str())
                .and_modify(|m| *m = None)
                .or_insert(Some(m));
        }
    }
    for (id, raw) in &p.fields {
        if raw.unit != Unit::Unitless || !declarations.contains(id) {
            g.roles.insert(id, bit(raw.unit));
        }
        if raw.unit != Unit::Unitless
            && raw.body.0 + 1 == raw.body.1
            && let Some(ids) = p.referents(&raw.scope, tokens[raw.body.0].text)
        {
            direct.extend(ids);
        }
        g.expression(id, p, &raw.scope, raw.body, tokens);
    }
    g.arguments(&p.statements, &modules, p, tokens);
    g.propagate();
    let mut labels = BTreeMap::new();
    for &id in declarations {
        let Some(&mask) = g.roles.get(id.as_str()) else {
            continue;
        };
        let used: Vec<_> = ROLES.into_iter().filter(|&u| mask & bit(u) != 0).collect();
        if let [single] = used[..] {
            // OpenSCAD specifies degrees, but has no absolute length scale.
            // Keep length and count labels restricted to direct typed sites.
            // Their propagated uses still veto a contradictory angle claim.
            if single == Unit::Degrees || direct.contains(id) {
                labels.insert(id.as_str(), (single, vec![]));
            }
        } else {
            labels.insert(id.as_str(), (Unit::Unitless, used));
        }
    }
    labels
}
