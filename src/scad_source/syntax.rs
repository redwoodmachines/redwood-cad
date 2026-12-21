//! Recover numeric slots even when the complete geometry is out of scope.
//! Unknown operations remain explicit barriers for geometry compilation.
use super::Unit;
use super::lex::{Span, Token, ident};
use anyhow::{Context, Result, ensure};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Clone, Copy)]
pub(super) enum Domain {
    Number,
    Positive,
    Radius,
    Facets,
}
impl Domain {
    pub fn permits(self, value: f64) -> bool {
        value.is_finite()
            && value.abs() < 1e9
            && match self {
                Self::Number => true,
                Self::Positive => value > 0.,
                Self::Radius => value >= 0.,
                Self::Facets => {
                    value == 0. || (3. ..=4096.).contains(&value) && value.fract() == 0.
                }
            }
    }
}
pub(super) struct Raw {
    pub scope: String,
    pub owner: String,
    pub body: Span,
    pub unit: Unit,
    pub domain: Domain,
}
pub(super) struct Call {
    pub kind: String,
    pub scope: String,
    pub arguments: Vec<Span>,
    pub slots: BTreeMap<String, String>,
    pub center: bool,
    pub axis: Option<usize>,
    pub children: Vec<Statement>,
}

pub(super) enum Statement {
    Module(Module),
    Repeat(Vec<Counter>, Vec<Statement>),
    Choose {
        scope: String,
        condition: Span,
        yes: Vec<Statement>,
        no: Vec<Statement>,
    },
    Scalar,
    Call(Call),
    Unsupported(String),
}

pub(super) struct Module {
    pub name: String,
    pub parameters: Vec<String>,
    pub body: Vec<Statement>,
}
impl Module {
    /// Match positional and named arguments in the calling scope. An absent
    /// argument is undef, not a reference to a same-named outer variable.
    pub fn arguments(&self, call: &Call, tokens: &[Token<'_>]) -> Result<Vec<Option<Span>>> {
        ensure!(
            call.arguments.len() <= self.parameters.len(),
            "too many arguments for {}",
            self.name
        );
        let mut result = vec![None; self.parameters.len()];
        let mut named = false;
        for (n, mut span) in call.arguments.iter().copied().enumerate() {
            let index = if span.0 + 1 < span.1 && tokens[span.0 + 1].text == "=" {
                named = true;
                let label = tokens[span.0].text;
                span.0 += 2;
                ensure!(
                    span.0 < span.1 && tokens[span.0].text != "=",
                    "invalid named argument {label}"
                );
                self.parameters
                    .iter()
                    .position(|p| p.rsplit_once(':').is_some_and(|(_, name)| name == label))
                    .with_context(|| format!("unknown argument {}.{label}", self.name))?
            } else {
                ensure!(!named, "positional argument follows named argument");
                n
            };
            ensure!(
                result[index].replace(span).is_none(),
                "argument supplied twice for {}",
                self.name
            );
        }
        Ok(result)
    }
}

/// An iterator carries a lexical symbol, never an editable driver.
/// Repetition is expanded only when its containing module is used.
pub(super) struct Counter {
    pub symbol: String,
    pub scope: String,
    pub values: Iteration,
}

pub(super) enum Iteration {
    Range {
        start: Span,
        step: Option<Span>,
        end: Span,
    },
    List(Vec<Span>),
}

#[derive(Default)]
pub(super) struct Program {
    pub statements: Vec<Statement>,
    pub fields: BTreeMap<String, Raw>,
    pub variables: BTreeMap<(String, String), String>,
    pub vectors: BTreeMap<String, [String; 3]>,
    pub unknown: BTreeSet<String>,
    pub shadowed: BTreeSet<String>,
    pub includes: bool,
    parents: BTreeMap<String, String>,
}
impl Program {
    /// Only static booleans, aliases and negations. In particular, an
    /// unresolved numeric input must never choose a branch by accident.
    /// Missing optional module arguments are explicitly recorded as undef.
    pub fn boolean<'a>(
        &'a self,
        mut scope: &'a str,
        mut span: Span,
        tokens: &[Token<'_>],
        flags: &BTreeMap<String, Option<bool>>,
    ) -> Option<bool> {
        let mut negate = false;
        for _ in 0..48 {
            if span.0 >= span.1 {
                return None;
            }
            let first = &tokens[span.0];
            match first.text {
                "!" => {
                    negate = !negate;
                    span.0 += 1;
                }
                "(" if first.pair + 1 == span.1 => span = Span(span.0 + 1, span.1 - 1),
                _ if span.0 + 1 != span.1 => return None,
                "true" => return Some(!negate),
                "false" => return Some(negate),
                // Geometry lowering represents an F6 render. A user
                // assignment to the special variable is a different case.
                "$preview" if self.lookup_name(scope, "$preview").is_none() => {
                    return Some(negate);
                }
                name if !name.starts_with('$') => {
                    let id = self.lookup(scope, name)?;
                    if self.unknown.contains(id) {
                        return None;
                    }
                    if let Some(flag) = flags.get(id) {
                        return Some(flag.unwrap_or(false) ^ negate);
                    }
                    let alias = self.fields.get(id)?;
                    (scope, span) = (&alias.scope, alias.body);
                }
                _ => return None,
            }
        }
        None
    }

    /// A single whole-expression ternary can be specialized before scalar
    /// evaluation. The original span and both branches remain in the source.
    pub fn selected(&self, scope: &str, span: Span, tokens: &[Token<'_>]) -> Option<Span> {
        let mut question = None;
        let mut colon = None;
        let mut i = span.0;
        while i < span.1 {
            match tokens[i].text {
                "?" if question.is_none() => question = Some(i),
                ":" if question.is_some() && colon.is_none() => colon = Some(i),
                "?" | ":" => return None,
                _ => {}
            }
            i = tokens[i].pair.max(i) + 1;
        }
        let Some(q) = question else { return Some(span) };
        let c = colon?;
        if q + 1 >= c || c + 1 >= span.1 {
            return None;
        }
        let test = self.boolean(scope, Span(span.0, q), tokens, &BTreeMap::new())?;
        Some(if test {
            Span(q + 1, c)
        } else {
            Span(c + 1, span.1)
        })
    }

    pub fn lookup(&self, scope: &str, name: &str) -> Option<&String> {
        if let Some((base, component)) = name.split_once('.') {
            let index = ["x", "y", "z"].iter().position(|&axis| axis == component)?;
            return Some(&self.vector(scope, base)?[index]);
        }
        self.lookup_name(scope, name)
            .filter(|id| !self.vectors.contains_key(*id))
    }
    pub fn vector(&self, scope: &str, name: &str) -> Option<&[String; 3]> {
        self.vectors.get(self.lookup_name(scope, name)?)
    }
    pub fn referents(&self, scope: &str, name: &str) -> Option<&[String]> {
        if let Some(ids) = self.vector(scope, name) {
            Some(ids)
        } else {
            self.lookup(scope, name).map(std::slice::from_ref)
        }
    }
    fn lookup_name(&self, scope: &str, name: &str) -> Option<&String> {
        let mut key = (scope.to_owned(), name.to_owned());
        loop {
            if let Some(id) = self.variables.get(&key) {
                return Some(id);
            }
            if key.0.is_empty() {
                return None;
            }
            key.0 = self.parents.get(&key.0).cloned().unwrap_or_default();
        }
    }
}
struct Parser<'a, 'b> {
    tokens: &'a [Token<'b>],
    file: Program,
    indices: BTreeMap<(String, String), usize>,
    pos: usize,
    disabled: usize,
    loops: usize,
}

pub(super) fn parse(tokens: &[Token<'_>]) -> Result<Program> {
    let mut parser = Parser {
        tokens,
        file: Program::default(),
        indices: BTreeMap::new(),
        pos: 0,
        disabled: 0,
        loops: 0,
    };
    parser.file.statements = parser.statements(tokens.len(), "", 0)?;
    Ok(parser.file)
}
fn key(scope: &str, name: &str) -> String {
    if scope.is_empty() {
        name.to_owned()
    } else {
        format!("{scope}_{name}")
    }
}
fn location(scope: &str) -> String {
    if scope.is_empty() {
        "main".into()
    } else {
        scope.replace('@', "group_")
    }
}

impl<'a, 'b> Parser<'a, 'b> {
    fn peek(&self) -> &'b str {
        self.tokens.get(self.pos).map_or("", |t| t.text)
    }
    fn block(&mut self) -> Result<Span> {
        ensure!(matches!(self.peek(), "(" | "{" | "["), "expected a group");
        let inner = Span(self.pos + 1, self.tokens[self.pos].pair);
        self.pos = inner.1 + 1;
        Ok(inner)
    }
    fn semi(&mut self) -> Result<Span> {
        let start = self.pos;
        while !matches!(self.peek(), ";" | "" | "}") {
            self.pos = self.pos.max(self.tokens[self.pos].pair) + 1;
        }
        ensure!(
            self.peek() == ";" && self.pos > start,
            "expected complete expression"
        );
        self.pos += 1;
        Ok(Span(start, self.pos - 1))
    }
    fn statements(&mut self, end: usize, scope: &str, depth: usize) -> Result<Vec<Statement>> {
        let mut body = vec![];
        while self.pos < end {
            if self.peek() == ";" {
                self.pos += 1;
                continue;
            }
            body.push(self.statement(scope, depth)?);
        }
        ensure!(self.pos == end, "unexpected end of statement");
        Ok(body)
    }
    fn child(&mut self, scope: &str, depth: usize) -> Result<Vec<Statement>> {
        self.group(scope, depth, false)
    }
    fn branch(&mut self, scope: &str, depth: usize) -> Result<Vec<Statement>> {
        // A declaration belongs to its own brace-delimited lexical block.
        // Never leak an inactive branch's assignment into its parent scope.
        ensure!(
            !matches!(self.peek(), "module" | "function")
                && !self
                    .tokens
                    .get(self.pos + 1)
                    .is_some_and(|next| next.text == "="),
            "unbraced declaration in conditional"
        );
        self.child(scope, depth)
    }
    fn group(&mut self, scope: &str, depth: usize, module_body: bool) -> Result<Vec<Statement>> {
        ensure!(depth <= 64, "OpenSCAD statement depth exceeded");
        match self.peek() {
            ";" => {
                self.pos += 1;
                Ok(vec![])
            }
            "{" => {
                let end = self.tokens[self.pos].pair;
                self.pos += 1;
                // Module bodies already have a lexical scope. Only allocate
                // another one for a block containing its own declarations.
                let mut i = self.pos;
                while i < end && self.tokens[i].text != "=" {
                    i = i.max(self.tokens[i].pair) + 1;
                }
                let local;
                let active = if i < end && !module_body {
                    // The separator cannot occur in an authored identifier.
                    local = format!("@{}", self.file.parents.len() - self.loops);
                    self.file.parents.insert(local.clone(), scope.to_owned());
                    &local
                } else {
                    scope
                };
                let body = self.statements(end, active, depth)?;
                self.pos += 1;
                Ok(body)
            }
            _ => Ok(vec![self.statement(scope, depth)?]),
        }
    }
    fn statement(&mut self, scope: &str, depth: usize) -> Result<Statement> {
        ensure!(depth <= 64, "OpenSCAD statement depth exceeded");
        let word = self.peek();
        if word == "{" {
            return Ok(Statement::Call(Call {
                kind: "union".into(),
                scope: scope.to_owned(),
                arguments: Vec::new(),
                center: false,
                axis: None,
                slots: BTreeMap::new(),
                children: self.child(scope, depth + 1)?,
            }));
        }
        self.pos += 1;
        if word == "#" {
            // Highlight in preview, unchanged participation in the F6 solid.
            // An outer !, % or * remains a barrier with its own semantics.
            let stmt = self.statement(scope, depth + 1)?;
            ensure!(
                matches!(
                    stmt,
                    Statement::Call(_)
                        | Statement::Choose { .. }
                        | Statement::Repeat(..)
                        | Statement::Unsupported(_)
                ),
                "invalid highlighted declaration"
            );
            return Ok(stmt);
        }
        if matches!(word, "!" | "%" | "*") {
            if matches!(word, "%" | "*") {
                self.disabled += 1;
            }
            let _ = self.statement(scope, depth + 1)?;
            if matches!(word, "%" | "*") {
                self.disabled -= 1;
            }
            return Ok(Statement::Unsupported(format!("modifier {word}")));
        }
        ensure!(ident(word) && word.len() <= 128, "unsupported token {word}");
        if matches!(word, "include" | "use") {
            ensure!(self.peek().starts_with('<'), "expected import path");
            self.pos += 1;
            self.file.includes |= word == "include";
            return Ok(Statement::Unsupported(format!("external {word}")));
        }
        if word == "function" {
            self.file.shadowed.insert(self.peek().into());
            self.semi()?;
            return Ok(Statement::Unsupported(word.into()));
        }
        if word == "module" {
            let name = self.peek();
            ensure!(ident(name) && name.len() <= 128, "invalid module name");
            self.pos += 1;
            let nested = key(scope, name);
            ensure!(nested.len() <= 192, "nested module identifier too long");
            ensure!(self.peek() == "(", "expected module parameters");
            let params = self.block()?.parts(self.tokens)?;
            let mut supported = scope.is_empty() && params.len() <= 32;
            let mut parameters = Vec::new();
            for param in params {
                let arg = self.tokens[param.0].text;
                if supported
                    && param.0 + 1 == param.1
                    && ident(arg)
                    && !arg.starts_with('$')
                    && arg.len() <= 128
                {
                    let symbol = format!("?{nested}:{arg}");
                    let prev = self
                        .file
                        .variables
                        .insert((nested.clone(), arg.into()), symbol.clone());
                    supported = prev.is_none();
                    parameters.push(symbol);
                } else {
                    supported = false;
                }
                if param.0 + 2 < param.1 && self.tokens[param.0 + 1].text == "=" {
                    self.declare(
                        &nested,
                        self.tokens[param.0].text,
                        Span(param.0 + 2, param.1),
                    )?;
                }
            }
            let body = self.group(&nested, depth + 1, true)?;
            if supported {
                return Ok(Statement::Module(Module {
                    name: name.into(),
                    parameters,
                    body,
                }));
            }
            return Ok(Statement::Unsupported(format!(
                "unsupported defaults or nested module {name}"
            )));
        }
        if self.peek() == "=" {
            self.pos += 1;
            let body = self.semi()?;
            self.declare(scope, word, body)?;
            if !scope.is_empty() && word.starts_with('$') {
                // OpenSCAD special variables can also affect called modules.
                return Ok(Statement::Unsupported("dynamic special variable".into()));
            }
            return Ok(Statement::Scalar);
        }
        ensure!(self.peek() == "(", "expected a call to {word}");
        let list = self.block()?;
        let args = list.parts(self.tokens)?;
        if word == "for"
            && let Some(controls) = self.controls(scope, &args)
        {
            let inner = format!("!{}", self.loops);
            self.loops += 1;
            self.file.parents.insert(inner.clone(), scope.to_owned());
            let mut counters = Vec::new();
            for (name, mut counter) in controls {
                counter.symbol = key(&inner, name);
                self.file
                    .variables
                    .insert((inner.clone(), name.into()), counter.symbol.clone());
                counters.push(counter);
            }
            return Ok(Statement::Repeat(counters, self.child(&inner, depth + 1)?));
        }
        if word == "if" {
            let yes = self.branch(scope, depth + 1)?;
            let no = if self.peek() == "else" {
                self.pos += 1;
                self.branch(scope, depth + 1)?
            } else {
                Vec::new()
            };
            return Ok(match args.as_slice() {
                [condition] if condition.0 == list.0 && condition.1 == list.1 => {
                    Statement::Choose {
                        scope: scope.into(),
                        condition: *condition,
                        yes,
                        no,
                    }
                }
                _ => Statement::Unsupported("invalid condition".into()),
            });
        }
        let call = self.call(scope, word, args)?;
        let children = self.child(scope, depth + 1)?;
        Ok(match call {
            Ok(mut call) => {
                call.children = children;
                Statement::Call(call)
            }
            Err(reason) => Statement::Unsupported(reason),
        })
    }
    fn controls(&self, scope: &str, args: &[Span]) -> Option<Vec<(&'b str, Counter)>> {
        if !(1..=4).contains(&args.len()) {
            return None;
        }
        let mut names = BTreeSet::new();
        let mut dependencies = BTreeSet::new();
        let mut result = Vec::new();
        for arg in args {
            let words = arg.words(self.tokens);
            let [name, "=", "[", range @ .., "]"] = words.as_slice() else {
                return None;
            };
            if !ident(name)
                || name.starts_with('$')
                || name.len() > 128
                || !names.insert(*name)
                || self.tokens[arg.0 + 2].pair + 1 != arg.1
            {
                return None;
            }
            dependencies.extend(super::expr::dependencies(range));
            let values = if !range.contains(&":") || range.contains(&"?") {
                // Span::parts skips nested argument commas and accepts one
                // trailing comma. Ternary colons belong to the scalar item.
                let items = Span(arg.0 + 3, arg.1 - 1).parts(self.tokens).ok()?;
                if !(1..=4096).contains(&items.len()) {
                    return None;
                }
                Iteration::List(items)
            } else {
                let mut parts = Vec::new();
                let mut cursor = arg.0 + 3;
                for part in range.split(|w| *w == ":") {
                    if part.is_empty() || parts.len() == 3 {
                        return None;
                    }
                    parts.push(Span(cursor, cursor + part.len()));
                    cursor += part.len() + 1;
                }
                let (start, step, end) = match parts.as_slice() {
                    [lo, hi] => (*lo, None, *hi),
                    [lo, inc, hi] => (*lo, Some(*inc), *hi),
                    _ => return None,
                };
                Iteration::Range { start, step, end }
            };
            result.push((
                *name,
                Counter {
                    symbol: String::new(),
                    scope: scope.to_owned(),
                    values,
                },
            ));
        }
        // Counters in one declaration must be independent. A nested loop
        // may still use the counter in its enclosing lexical scope.
        (!names.iter().any(|name| dependencies.contains(*name))).then_some(result)
    }
    fn declare(&mut self, scope: &str, name: &str, body: Span) -> Result<()> {
        ensure!(
            ident(name) && name.len() <= 128,
            "invalid variable identifier"
        );
        let alias = key(
            &scope.replace('@', "group_"),
            &name.replace('$', "special_"),
        );
        if self.disabled > 0 {
            return Ok(());
        }
        let (unit, domain) = match name {
            "$fn" => (Unit::Count, Domain::Facets),
            "$fa" => (Unit::Degrees, Domain::Positive),
            "$fs" => (Unit::Length, Domain::Positive),
            _ => (Unit::Unitless, Domain::Number),
        };
        if self
            .file
            .variables
            .insert((scope.into(), name.into()), alias.clone())
            .is_some()
        {
            self.file.unknown.insert(alias.clone());
        }
        if !name.starts_with('$')
            && self.tokens[body.0].text == "["
            && self.tokens[body.0].pair + 1 == body.1
            && let Ok(parts) = Span(body.0 + 1, body.1 - 1).parts(self.tokens)
            && parts.len() == 3
        {
            let components = ["x", "y", "z"].map(|axis| key(&alias, axis));
            for (id, part) in components.iter().zip(parts) {
                self.record(
                    id.clone(),
                    Raw {
                        scope: scope.into(),
                        owner: location(scope),
                        body: part,
                        unit,
                        domain,
                    },
                )?;
            }
            self.file.vectors.insert(alias, components);
            return Ok(());
        }
        self.record(
            alias,
            Raw {
                scope: scope.into(),
                owner: location(scope),
                body,
                unit,
                domain,
            },
        )
    }
    fn record(&mut self, id: String, raw: Raw) -> Result<()> {
        ensure!(self.file.fields.len() < 50000, "too many input sites");
        if self.disabled == 0 && self.file.fields.insert(id.clone(), raw).is_some() {
            self.file.unknown.insert(id);
        }
        Ok(())
    }

    fn call(&mut self, scope: &str, kind: &str, args: Vec<Span>) -> Result<Result<Call, String>> {
        let mut call = Call {
            kind: kind.into(),
            scope: scope.into(),
            arguments: Vec::new(),
            center: false,
            axis: None,
            slots: BTreeMap::new(),
            children: vec![],
        };
        let names: &[&str] = match kind {
            "cube" | "square" => &["size", "center"],
            "cylinder" => &["h", "r1", "r2", "center"],
            "rotate" => &["a", "v"],
            "translate" | "scale" | "mirror" => &["v"],
            "linear_extrude" => &["height"],
            "offset" => &["r"],
            "rotate_extrude" => &[],
            "polygon" => {
                return Ok(if let [span] = args.as_slice() {
                    let mut value = *span;
                    if value.0 + 2 < value.1
                        && self.tokens[value.0].text == "points"
                        && self.tokens[value.0 + 1].text == "="
                    {
                        value.0 += 2;
                    }
                    call.arguments.push(value);
                    Ok(call)
                } else {
                    Err("polygon requires one simple ring".to_owned())
                });
            }
            "sphere" | "circle" => &["r"],
            _ => {
                return Ok(if args.is_empty() {
                    Ok(call)
                } else if args.len() <= 32
                    && !matches!(
                        kind,
                        "if" | "for"
                            | "union"
                            | "intersection"
                            | "difference"
                            | "minkowski"
                            | "hull"
                    )
                {
                    call.arguments = args;
                    Ok(call)
                } else {
                    Err(format!("unsupported {kind} arguments"))
                });
            }
        };
        // An iterator introduces lexical scope without renumbering the
        // existing source-level driver positions inside that loop.
        let mut owner_scope = scope;
        while owner_scope.starts_with('!') {
            owner_scope = &self.file.parents[owner_scope];
        }
        let order = self
            .indices
            .entry((owner_scope.to_owned(), kind.into()))
            .or_default();
        *order += 1;
        let owner = format!("{}_{kind}_{}", location(owner_scope), order);
        let mut reason = match kind {
            "cube" | "square" | "cylinder" | "rotate" | "translate" | "scale" | "mirror"
            | "circle" | "offset" | "rotate_extrude" | "linear_extrude" => None,
            _ => Some(format!("unsupported primitive {kind}")),
        };
        let mut named = false;
        let mut seen = BTreeSet::new();
        for (i, mut arg) in args.into_iter().enumerate() {
            let name = if arg.0 + 2 < arg.1 && self.tokens[arg.0 + 1].text == "=" {
                named = true;
                arg.0 += 2;
                self.tokens[arg.0 - 2].text
            } else if !named && i < names.len() {
                names[i]
            } else {
                reason = Some(format!("ambiguous arguments to {kind}"));
                continue;
            };
            if !seen.insert(name) {
                reason = Some(format!("repeated {kind}.{name}"));
                continue;
            }
            if kind == "rotate" && name == "v" {
                call.axis = match arg.words(self.tokens).as_slice() {
                    ["[", "1", ",", "0", ",", "0", "]"] => Some(0),
                    ["[", "0", ",", "1", ",", "0", "]"] => Some(1),
                    ["[", "0", ",", "0", ",", "1", "]"] => Some(2),
                    _ => {
                        reason = Some("unsupported rotation axis".into());
                        None
                    }
                };
                continue;
            }
            if name == "center" && matches!(kind, "cube" | "cylinder" | "square" | "linear_extrude")
            {
                match arg.words(self.tokens).as_slice() {
                    ["true"] => call.center = true,
                    ["false"] => {}
                    _ => reason = Some("dynamic center flag".into()),
                }
                continue;
            }
            let (unit, domain) = match (kind, name) {
                ("cube" | "square", "size") | ("cylinder", "h") | ("linear_extrude", "height") => {
                    (Unit::Length, Domain::Positive)
                }
                ("cylinder", "r" | "d") | ("sphere" | "circle", "r" | "d") => {
                    (Unit::Length, Domain::Positive)
                }
                ("cylinder", "r1" | "r2" | "d1" | "d2") => (Unit::Length, Domain::Radius),
                ("cylinder" | "circle" | "sphere" | "rotate_extrude" | "offset", "$fn") => {
                    (Unit::Count, Domain::Facets)
                }
                ("offset", "r") => (Unit::Length, Domain::Number),
                ("cylinder" | "circle" | "sphere", "$fa") => (Unit::Degrees, Domain::Positive),
                ("cylinder" | "circle" | "sphere", "$fs") => (Unit::Length, Domain::Positive),
                ("translate", "v") => (Unit::Length, Domain::Number),
                ("scale" | "mirror", "v") => (Unit::Unitless, Domain::Number),
                ("rotate", "a") => (Unit::Degrees, Domain::Number),
                _ => {
                    reason = Some(format!("unsupported argument {kind}.{name}"));
                    continue;
                }
            };
            let tokens = self.tokens;
            let mut part = |field: &str, body: Span| -> Result<()> {
                let id = key(&owner, field);
                self.record(
                    id.clone(),
                    Raw {
                        scope: scope.into(),
                        owner: owner.clone(),
                        body,
                        unit,
                        domain,
                    },
                )?;
                call.slots.insert(field.into(), id);
                Ok(())
            };
            if tokens[arg.0].text == "[" && tokens[arg.0].pair + 1 == arg.1 {
                let fields = Span(arg.0 + 1, arg.1 - 1).parts(tokens)?;
                if !matches!(
                    (kind, fields.len()),
                    ("cube" | "scale" | "mirror", 3)
                        | ("translate", 2..=3)
                        | ("rotate", 1..=3)
                        | ("square", 2)
                ) {
                    reason = Some(format!("unsupported vector in {kind}"));
                    continue;
                }
                for (field, body) in ["x", "y", "z"].into_iter().zip(fields) {
                    part(field, body)?;
                }
            } else {
                part(name.trim_start_matches('$'), arg)?;
            }
        }
        Ok(match reason {
            Some(reason) => Err(reason),
            None => Ok(call),
        })
    }
}
