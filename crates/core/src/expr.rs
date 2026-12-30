//! Tiny, safe arithmetic evaluator for parametric expressions.
//!
//! Grammar (no assignment, no strings, no side channels — deterministic by
//! construction):
//!
//! ```text
//! expr   := or
//! or     := and ('||' and)*
//! and    := cmp ('&&' cmp)*
//! cmp    := add (('<'|'<='|'>'|'>='|'=='|'!=') add)?
//! add    := term (('+' | '-') term)*
//! term   := unary (('*' | '/' | '%') unary)*
//! unary  := ('-' | '+' | '!') unary | primary
//! primary:= NUMBER [unit] | IDENT | IDENT '(' args ')' | '(' expr ')'
//! ```
//!
//! Identifiers resolve against the document's parameter table; unknown
//! identifiers produce an error that *lists the available parameters* —
//! agent ergonomics: the fix is in the message.
//!
//! ## Units
//!
//! A numeric literal may carry a unit suffix. Lengths convert to millimetres
//! (`mm`, `cm`, `dm`, `m`, `um`/`µm`, `nm`, `in`, `ft`, `mil`/`thou`, `"`)
//! and angles to **degrees** (`deg`, `°`, `rad`, `turn`), the engine's base
//! units. Trigonometry therefore takes and returns degrees: `sin(30)` is 0.5,
//! and `sin(1rad)` is `sin(57.2958°)` = 0.8415. `pi` is the circle constant
//! 3.14159... and `tau` is 2π; use them for circumference/area formulas such
//! as `atan(2*pi*r/pitch)`, not as degree-valued angles (`sin(90)` = 1).
//! `rad(x)` converts degrees to radians (`rad(180)/pi` = 1); `deg(x)` is an
//! identity marker because the engine's native angle unit is already degrees.
//!
//! ## Functions
//!
//! `sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `sqrt`, `abs`,
//! `min`, `max`, `clamp`, `if`, `floor`, `ceil`, `round`, `sign`, `pow` and
//! `hypot`. `if(cond, a, b)` is lazy: only the chosen branch is evaluated, so
//! `if(n != 0, x/n, 0)` is safe.

use std::collections::BTreeMap;
use std::collections::BTreeSet;

use crate::Param;

/// Hard limits so a hostile or pathological expression fails with an ordinary
/// error instead of overflowing the parser/evaluator stack or burning
/// unbounded time and memory.
const MAX_EXPR_NESTING: usize = 128;
const MAX_EXPR_NODES: usize = 4096;
const MAX_EXPR_DEPTH: u32 = 256;

/// Evaluate `src` against the parameter table.
pub fn eval(src: &str, params: &BTreeMap<String, Param>) -> Result<f64, String> {
    let tokens = tokenize(src)?;
    if tokens.is_empty() {
        return Err(format!("empty expression"));
    }
    let mut p = Parser { tokens: &tokens, pos: 0, src, nodes: 0, nesting: 0 };
    let node = p.expr()?;
    if p.pos != p.tokens.len() {
        return Err(format!(
            "unexpected {:?} after expression in '{src}' (check operator placement)",
            p.tokens[p.pos]
        ));
    }
    let value = eval_node(&node, params, src)?;
    if !value.is_finite() {
        return Err(format!("expression '{src}' produced a non-finite value"));
    }
    Ok(value)
}

/// The parameter names an expression reads (excluding functions and
/// constants). Used to order derived parameters deterministically and to
/// report dependency cycles instead of silently converging.
pub fn dependencies(src: &str) -> Result<BTreeSet<String>, String> {
    let tokens = tokenize(src)?;
    if tokens.is_empty() {
        return Err("empty expression".into());
    }
    let mut p = Parser { tokens: &tokens, pos: 0, src, nodes: 0, nesting: 0 };
    let node = p.expr()?;
    if p.pos != p.tokens.len() {
        return Err(format!(
            "unexpected {:?} after expression in '{src}' (check operator placement)",
            p.tokens[p.pos]
        ));
    }
    let mut deps = BTreeSet::new();
    collect_deps(&node, &mut deps);
    Ok(deps)
}

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Num(f64),
    Ident(String),
    Plus,
    Minus,
    Star,
    Slash,
    Percent,
    LParen,
    RParen,
    Comma,
    Lt,
    Le,
    Gt,
    Ge,
    EqEq,
    NotEq,
    AndAnd,
    OrOr,
    Not,
}

/// Length and angle suffixes, longest first so `thou` wins over `t` (which
/// is not a unit) and `mm` over `m`.
const UNITS: &[(&str, f64)] = &[
    ("thou", 0.0254),
    ("turn", 360.0),
    ("mil", 0.0254),
    ("deg", 1.0),
    ("rad", 180.0 / std::f64::consts::PI),
    ("mm", 1.0),
    ("cm", 10.0),
    ("dm", 100.0),
    ("in", 25.4),
    ("ft", 304.8),
    ("um", 0.001),
    ("µm", 0.001),
    ("nm", 1e-6),
    ("m", 1000.0),
    ("°", 1.0),
    ("\"", 25.4),
];

fn tokenize(src: &str) -> Result<Vec<Tok>, String> {
    let mut out = Vec::new();
    let mut chars = src.char_indices().peekable();
    while let Some(&(i, c)) = chars.peek() {
        match c {
            ' ' | '\t' | '\r' | '\n' => {
                chars.next();
            },
            '+' => {
                chars.next();
                out.push(Tok::Plus);
            },
            '-' => {
                chars.next();
                out.push(Tok::Minus);
            },
            '*' | '/' | '%' | '(' | ')' | ',' | '<' | '>' | '!' | '&' | '|' | '=' => {
                chars.next();
                // Two-character operators first.
                let next = chars.peek().map(|(_, c)| *c);
                let two = matches!(
                    (c, next),
                    ('<', Some('='))
                        | ('>', Some('='))
                        | ('=', Some('='))
                        | ('!', Some('='))
                        | ('&', Some('&'))
                        | ('|', Some('|'))
                );
                if two {
                    chars.next();
                }
                out.push(match (c, next, two) {
                    ('<', _, true) => Tok::Le,
                    ('>', _, true) => Tok::Ge,
                    ('=', _, true) => Tok::EqEq,
                    ('!', _, true) => Tok::NotEq,
                    ('&', _, true) => Tok::AndAnd,
                    ('|', _, true) => Tok::OrOr,
                    ('&', _, false) => {
                        return Err(format!(
                            "unexpected '&' in expression '{src}' (did you mean '&&'?)"
                        ))
                    },
                    ('|', _, false) => {
                        return Err(format!(
                            "unexpected '|' in expression '{src}' (did you mean '||'?)"
                        ))
                    },
                    ('=', _, false) => {
                        return Err(format!(
                            "unexpected '=' in expression '{src}' (assignment is not part of the \
                             language; use '==' to compare)"
                        ))
                    },
                    ('<', _, false) => Tok::Lt,
                    ('>', _, false) => Tok::Gt,
                    ('!', _, false) => Tok::Not,
                    ('*', _, _) => Tok::Star,
                    ('/', _, _) => Tok::Slash,
                    ('%', _, _) => Tok::Percent,
                    ('(', _, _) => Tok::LParen,
                    (')', _, _) => Tok::RParen,
                    (',', _, _) => Tok::Comma,
                    _ => unreachable!(),
                });
            },
            '0'..='9' | '.' => {
                let start = i;
                let mut end = i;
                let mut seen_dot = false;
                let mut seen_digit = false;
                while let Some(&(j, c)) = chars.peek() {
                    if c.is_ascii_digit() {
                        seen_digit = true;
                        chars.next();
                        end = j + c.len_utf8();
                    } else if c == '.' && !seen_dot {
                        seen_dot = true;
                        chars.next();
                        end = j + c.len_utf8();
                    } else {
                        break;
                    }
                }
                if !seen_digit {
                    return Err(format!("invalid number in expression '{src}'"));
                }
                // Optional exponent: 1e-3, 2.5E4. Only consume when a digit
                // actually follows, so `2e` stays an error at the `e`.
                if let Some(&(_, e)) = chars.peek() {
                    if e == 'e' || e == 'E' {
                        let mut look = chars.clone();
                        look.next();
                        if let Some(&(_, s)) = look.peek() {
                            if s == '+' || s == '-' {
                                look.next();
                            }
                        }
                        let digit_follows =
                            look.peek().is_some_and(|(_, d)| d.is_ascii_digit());
                        if digit_follows {
                            chars.next();
                            end += 1;
                            if let Some(&(_, s)) = chars.peek() {
                                if s == '+' || s == '-' {
                                    chars.next();
                                    end += 1;
                                }
                            }
                            while let Some(&(j, d)) = chars.peek() {
                                if d.is_ascii_digit() {
                                    chars.next();
                                    end = j + 1;
                                } else {
                                    break;
                                }
                            }
                        }
                    }
                }
                let num = &src[start..end];
                let mut value: f64 = num
                    .parse()
                    .map_err(|_| format!("invalid number '{num}' in expression '{src}'"))?;
                if !value.is_finite() {
                    return Err(format!(
                        "number '{num}' in expression '{src}' is not finite"
                    ));
                }
                // Unit suffix: allow spaces between the number and the unit,
                // but never swallow the start of a longer identifier.
                let mut after = end;
                loop {
                    match src[after..].chars().next() {
                        Some(' ' | '\t') => after += 1,
                        _ => break,
                    }
                }
                if let Some((unit, scale)) = UNITS
                    .iter()
                    .find(|(unit, _)| {
                        src[after..].starts_with(unit)
                            && !src[after + unit.len()..]
                                .chars()
                                .next()
                                .is_some_and(|c| c.is_alphanumeric() || c == '_')
                    })
                    .copied()
                {
                    value *= scale;
                    if !value.is_finite() {
                        return Err(format!(
                            "expression '{src}' produced a non-finite value"
                        ));
                    }
                    // Advance the iterator past the consumed unit.
                    while chars.peek().is_some_and(|(j, _)| *j < after + unit.len()) {
                        chars.next();
                    }
                }
                out.push(Tok::Num(value));
            },
            c if c.is_alphabetic() || c == '_' => {
                let mut ident = String::new();
                while let Some(&(_, c)) = chars.peek() {
                    if c.is_alphanumeric() || c == '_' {
                        ident.push(c);
                        chars.next();
                    } else {
                        break;
                    }
                }
                out.push(Tok::Ident(ident));
            },
            other => {
                return Err(format!(
                    "unexpected character '{other}' in expression '{src}'"
                ))
            },
        }
    }
    Ok(out)
}

#[derive(Debug, Clone)]
struct Node {
    kind: NodeKind,
    /// Height of this AST subtree. Kept during parsing so a flat left-deep
    /// operator chain (which has no syntactic nesting) is still bounded.
    depth: u32,
}

#[derive(Debug, Clone)]
enum NodeKind {
    Num(f64),
    Ident(String),
    Unary(UnOp, Box<Node>),
    Binary(BinOp, Box<Node>, Box<Node>),
    Call(String, Vec<Node>),
}

#[derive(Debug, Clone, Copy)]
enum UnOp {
    Neg,
    Not,
}

#[derive(Debug, Clone, Copy)]
enum BinOp {
    Add,
    Sub,
    Mul,
    Div,
    Rem,
    Lt,
    Le,
    Gt,
    Ge,
    Eq,
    Ne,
    And,
    Or,
}

struct Parser<'a> {
    tokens: &'a [Tok],
    pos: usize,
    src: &'a str,
    nodes: usize,
    nesting: usize,
}

impl<'a> Parser<'a> {
    fn make_node(&mut self, kind: NodeKind, depth: u32) -> Result<Node, String> {
        self.nodes += 1;
        if self.nodes > MAX_EXPR_NODES {
            return Err(format!(
                "expression '{}' is too complex (limit {} syntax nodes)",
                self.src, MAX_EXPR_NODES
            ));
        }
        if depth > MAX_EXPR_DEPTH {
            return Err(format!(
                "expression '{}' is too deeply chained (limit {} operations)",
                self.src, MAX_EXPR_DEPTH
            ));
        }
        Ok(Node { kind, depth })
    }

    fn make_unary(&mut self, op: UnOp, inner: Node) -> Result<Node, String> {
        let depth = inner.depth + 1;
        self.make_node(NodeKind::Unary(op, Box::new(inner)), depth)
    }

    fn make_binary(&mut self, op: BinOp, lhs: Node, rhs: Node) -> Result<Node, String> {
        let depth = lhs.depth.max(rhs.depth) + 1;
        self.make_node(NodeKind::Binary(op, Box::new(lhs), Box::new(rhs)), depth)
    }

    fn peek(&self) -> Option<&Tok> {
        self.tokens.get(self.pos)
    }

    fn bump(&mut self) -> Option<&Tok> {
        let t = self.tokens.get(self.pos);
        if t.is_some() {
            self.pos += 1;
        }
        t
    }

    fn expr(&mut self) -> Result<Node, String> {
        self.or()
    }

    fn or(&mut self) -> Result<Node, String> {
        let mut node = self.and()?;
        while matches!(self.peek(), Some(Tok::OrOr)) {
            self.pos += 1;
            let rhs = self.and()?;
            node = self.make_binary(BinOp::Or, node, rhs)?;
        }
        Ok(node)
    }

    fn and(&mut self) -> Result<Node, String> {
        let mut node = self.cmp()?;
        while matches!(self.peek(), Some(Tok::AndAnd)) {
            self.pos += 1;
            let rhs = self.cmp()?;
            node = self.make_binary(BinOp::And, node, rhs)?;
        }
        Ok(node)
    }

    fn cmp(&mut self) -> Result<Node, String> {
        let node = self.add()?;
        let op = match self.peek() {
            Some(Tok::Lt) => Some(BinOp::Lt),
            Some(Tok::Le) => Some(BinOp::Le),
            Some(Tok::Gt) => Some(BinOp::Gt),
            Some(Tok::Ge) => Some(BinOp::Ge),
            Some(Tok::EqEq) => Some(BinOp::Eq),
            Some(Tok::NotEq) => Some(BinOp::Ne),
            _ => None,
        };
        let Some(op) = op else { return Ok(node) };
        self.pos += 1;
        let rhs = self.add()?;
        if matches!(
            self.peek(),
            Some(Tok::Lt | Tok::Le | Tok::Gt | Tok::Ge | Tok::EqEq | Tok::NotEq)
        ) {
            return Err(format!(
                "chained comparison in '{}' (hint: combine two comparisons with '&&')",
                self.src
            ));
        }
        self.make_binary(op, node, rhs)
    }

    fn add(&mut self) -> Result<Node, String> {
        let mut node = self.term()?;
        loop {
            let op = match self.peek() {
                Some(Tok::Plus) => BinOp::Add,
                Some(Tok::Minus) => BinOp::Sub,
                _ => break,
            };
            self.pos += 1;
            let rhs = self.term()?;
            node = self.make_binary(op, node, rhs)?;
        }
        Ok(node)
    }

    fn term(&mut self) -> Result<Node, String> {
        let mut node = self.unary()?;
        loop {
            let op = match self.peek() {
                Some(Tok::Star) => BinOp::Mul,
                Some(Tok::Slash) => BinOp::Div,
                Some(Tok::Percent) => BinOp::Rem,
                _ => break,
            };
            self.pos += 1;
            let rhs = self.unary()?;
            node = self.make_binary(op, node, rhs)?;
        }
        Ok(node)
    }

    fn unary(&mut self) -> Result<Node, String> {
        if self.nesting >= MAX_EXPR_NESTING {
            return Err(format!(
                "expression '{}' is nested too deeply (limit {})",
                self.src, MAX_EXPR_NESTING
            ));
        }
        self.nesting += 1;
        let result = self.unary_inner();
        self.nesting -= 1;
        result
    }

    fn unary_inner(&mut self) -> Result<Node, String> {
        match self.peek() {
            Some(Tok::Minus) => {
                self.pos += 1;
                let inner = self.unary()?;
                self.make_unary(UnOp::Neg, inner)
            },
            Some(Tok::Plus) => {
                self.pos += 1;
                self.unary()
            },
            Some(Tok::Not) => {
                self.pos += 1;
                let inner = self.unary()?;
                self.make_unary(UnOp::Not, inner)
            },
            _ => self.primary(),
        }
    }

    fn primary(&mut self) -> Result<Node, String> {
        match self.bump().cloned() {
            Some(Tok::Num(v)) => self.make_node(NodeKind::Num(v), 1),
            Some(Tok::Ident(name)) => {
                if matches!(self.peek(), Some(Tok::LParen)) {
                    self.pos += 1;
                    let mut args = Vec::new();
                    if matches!(self.peek(), Some(Tok::RParen)) {
                        self.pos += 1;
                        return self.make_node(NodeKind::Call(name, args), 1);
                    }
                    loop {
                        args.push(self.expr()?);
                        match self.bump().cloned() {
                            Some(Tok::Comma) => continue,
                            Some(Tok::RParen) => break,
                            other => {
                                return Err(format!(
                                    "missing ')' after arguments to '{name}' in '{}' (found \
                                     {other:?})",
                                    self.src
                                ))
                            },
                        }
                    }
                    let depth = args.iter().map(|a| a.depth).max().unwrap_or(0) + 1;
                    self.make_node(NodeKind::Call(name, args), depth)
                } else {
                    self.make_node(NodeKind::Ident(name), 1)
                }
            },
            Some(Tok::LParen) => {
                let node = self.expr()?;
                match self.bump().cloned() {
                    Some(Tok::RParen) => Ok(node),
                    other => Err(format!(
                        "missing closing parenthesis in '{}' (found {other:?})",
                        self.src
                    )),
                }
            },
            other => Err(format!("unexpected {other:?} in expression '{}'", self.src)),
        }
    }
}

fn finite_value(value: f64, src: &str) -> Result<f64, String> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(format!("expression '{src}' produced a non-finite value"))
    }
}

fn eval_node(node: &Node, params: &BTreeMap<String, Param>, src: &str) -> Result<f64, String> {
    match &node.kind {
        NodeKind::Num(v) => finite_value(*v, src),
        NodeKind::Ident(name) => match params.get(name) {
            Some(p) => finite_value(p.value, src),
            None => match constant(name) {
                Some(v) => Ok(v),
                None => {
                    let mut available: Vec<String> = params.keys().cloned().collect();
                    available.sort();
                    let hint = if available.is_empty() {
                        "no parameters defined yet (hint: set_parameter first)".to_string()
                    } else {
                        format!("available parameters: {}", available.join(", "))
                    };
                    Err(format!(
                        "unknown identifier '{name}' in expression '{src}'; {hint}"
                    ))
                },
            },
        },
        NodeKind::Unary(UnOp::Neg, inner) => {
            finite_value(-eval_node(inner, params, src)?, src)
        },
        NodeKind::Unary(UnOp::Not, inner) => {
            Ok(if eval_node(inner, params, src)? == 0.0 { 1.0 } else { 0.0 })
        },
        NodeKind::Binary(op, a, b) => {
            if matches!(op, BinOp::And) {
                let left = eval_node(a, params, src)?;
                if left == 0.0 {
                    return Ok(0.0);
                }
                return Ok(if eval_node(b, params, src)? != 0.0 { 1.0 } else { 0.0 });
            }
            if matches!(op, BinOp::Or) {
                let left = eval_node(a, params, src)?;
                if left != 0.0 {
                    return Ok(1.0);
                }
                return Ok(if eval_node(b, params, src)? != 0.0 { 1.0 } else { 0.0 });
            }
            let left = eval_node(a, params, src)?;
            let right = eval_node(b, params, src)?;
            let v = match op {
                BinOp::Add => left + right,
                BinOp::Sub => left - right,
                BinOp::Mul => left * right,
                BinOp::Div => {
                    if right == 0.0 {
                        return Err(format!("division by zero in expression '{src}'"));
                    }
                    left / right
                },
                BinOp::Rem => {
                    if right == 0.0 {
                        return Err(format!("modulo by zero in expression '{src}'"));
                    }
                    left % right
                },
                BinOp::Lt => bool_num(left < right),
                BinOp::Le => bool_num(left <= right),
                BinOp::Gt => bool_num(left > right),
                BinOp::Ge => bool_num(left >= right),
                BinOp::Eq => bool_num(left == right),
                BinOp::Ne => bool_num(left != right),
                BinOp::And | BinOp::Or => unreachable!(),
            };
            finite_value(v, src)
        },
        NodeKind::Call(name, args) => call(name, args, params, src),
    }
}

fn bool_num(v: bool) -> f64 {
    if v { 1.0 } else { 0.0 }
}

fn constant(name: &str) -> Option<f64> {
    match name {
        // Standard circle constants, independent of the degree-valued trig
        // functions. Do not make pi a half turn here: `2*pi*r` is a
        // circumference formula, not an angle.
        "pi" => Some(std::f64::consts::PI),
        "tau" => Some(std::f64::consts::TAU),
        "e" => Some(std::f64::consts::E),
        "true" => Some(1.0),
        "false" => Some(0.0),
        _ => None,
    }
}

fn arity(name: &str, args: &[Node], want: usize, src: &str) -> Result<(), String> {
    if args.len() == want {
        Ok(())
    } else {
        Err(format!(
            "{name}() takes {want} argument{} in '{}' (found {})",
            if want == 1 { "" } else { "s" },
            src,
            args.len()
        ))
    }
}

fn call(
    name: &str,
    args: &[Node],
    params: &BTreeMap<String, Param>,
    src: &str,
) -> Result<f64, String> {
    // `if` is lazy: parse both arms, evaluate only the chosen one. This keeps
    // `if(n != 0, 100/n, 0)` safe.
    if name == "if" {
        arity(name, args, 3, src)?;
        let cond = eval_node(&args[0], params, src)?;
        return eval_node(if cond != 0.0 { &args[1] } else { &args[2] }, params, src);
    }
    let values: Vec<f64> = args
        .iter()
        .map(|a| eval_node(a, params, src))
        .collect::<Result<_, _>>()?;
    let one = |want| arity(name, args, want, src);
    let v = match name {
        "sin" => {
            one(1)?;
            values[0].to_radians().sin()
        },
        "cos" => {
            one(1)?;
            values[0].to_radians().cos()
        },
        "tan" => {
            one(1)?;
            values[0].to_radians().tan()
        },
        "asin" => {
            one(1)?;
            if !(-1.0..=1.0).contains(&values[0]) {
                return Err(format!("asin() argument outside -1..1 in '{src}'"));
            }
            values[0].asin().to_degrees()
        },
        "acos" => {
            one(1)?;
            if !(-1.0..=1.0).contains(&values[0]) {
                return Err(format!("acos() argument outside -1..1 in '{src}'"));
            }
            values[0].acos().to_degrees()
        },
        "atan" => {
            one(1)?;
            values[0].atan().to_degrees()
        },
        "atan2" => {
            one(2)?;
            values[0].atan2(values[1]).to_degrees()
        },
        "sqrt" => {
            one(1)?;
            if values[0] < 0.0 {
                return Err(format!("sqrt() of a negative value in '{src}'"));
            }
            values[0].sqrt()
        },
        "abs" => {
            one(1)?;
            values[0].abs()
        },
        "floor" => {
            one(1)?;
            values[0].floor()
        },
        "ceil" => {
            one(1)?;
            values[0].ceil()
        },
        "round" => {
            one(1)?;
            values[0].round()
        },
        "sign" => {
            one(1)?;
            if values[0] > 0.0 {
                1.0
            } else if values[0] < 0.0 {
                -1.0
            } else {
                0.0
            }
        },
        "pow" => {
            one(2)?;
            let v = values[0].powf(values[1]);
            if !v.is_finite() && values[0].is_finite() && values[1].is_finite() {
                return Err(format!("pow() overflow in '{src}'"));
            }
            v
        },
        "hypot" => {
            one(2)?;
            values[0].hypot(values[1])
        },
        "min" => {
            if values.is_empty() {
                return Err(format!("min() needs at least one argument in '{src}'"));
            }
            values.iter().copied().fold(f64::INFINITY, f64::min)
        },
        "max" => {
            if values.is_empty() {
                return Err(format!("max() needs at least one argument in '{src}'"));
            }
            values.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        },
        "clamp" => {
            one(3)?;
            if values[1] > values[2] {
                return Err(format!(
                    "clamp() needs lower <= upper in '{src}' (found {} > {})",
                    values[1], values[2]
                ));
            }
            values[0].clamp(values[1], values[2])
        },
        // Engine angles are degrees. `rad(x)` converts a degree value to
        // radians (standard radians(deg)); `deg(x)` is an identity marker
        // because `asin`/`acos`/`atan`/`atan2` already return degrees, so
        // `deg(atan(1))` = 45. Trig itself takes degrees: write `cos(60)`,
        // not `cos(rad(60))`.
        "rad" => {
            one(1)?;
            values[0].to_radians()
        },
        "deg" => {
            one(1)?;
            values[0]
        },
        other => {
            return Err(format!(
                "unknown function '{other}' in expression '{src}' (available: sin, cos, tan, \
                 asin, acos, atan, atan2, sqrt, abs, min, max, clamp, if, floor, ceil, round, \
                 sign, pow, hypot, rad, deg)"
            ))
        },
    };
    if !v.is_finite() {
        return Err(format!("expression '{src}' produced a non-finite value"));
    }
    Ok(v)
}

fn collect_deps(node: &Node, out: &mut BTreeSet<String>) {
    match &node.kind {
        NodeKind::Num(_) => {},
        NodeKind::Ident(name) => {
            if constant(name).is_none() {
                out.insert(name.clone());
            }
        },
        NodeKind::Unary(_, inner) => collect_deps(inner, out),
        NodeKind::Binary(_, a, b) => {
            collect_deps(a, out);
            collect_deps(b, out);
        },
        NodeKind::Call(_, args) => {
            for arg in args {
                collect_deps(arg, out);
            }
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params(entries: &[(&str, f64)]) -> BTreeMap<String, Param> {
        entries
            .iter()
            .map(|(k, v)| {
                (
                    k.to_string(),
                    Param {
                        value: *v,
                        description: None,
                        min: None,
                        max: None,
                        step: None,
                        unit: None,
                        expression: None,
                    },
                )
            })
            .collect()
    }

    #[test]
    fn arithmetic() {
        let p = params(&[("wall", 2.0), ("plate", 80.0)]);
        assert_eq!(eval("wall*2", &p).unwrap(), 4.0);
        assert_eq!(eval("plate/2 + wall", &p).unwrap(), 42.0);
        assert_eq!(eval("wall + wall*3", &p).unwrap(), 8.0, "precedence");
        assert_eq!(eval("(plate + 20) / 2", &p).unwrap(), 50.0);
        assert_eq!(eval("-wall + 5", &p).unwrap(), 3.0);
        assert_eq!(eval("wall", &p).unwrap(), 2.0, "bare identifier");
        assert_eq!(eval("7 % 4", &p).unwrap(), 3.0);
        assert_eq!(eval("2 * (3 + 4) - 1", &p).unwrap(), 13.0);
    }

    #[test]
    fn functions_and_comparisons() {
        let p = params(&[("n", 4.0), ("angle", 30.0)]);
        assert_eq!(eval("sqrt(16)", &p).unwrap(), 4.0);
        assert_eq!(eval("abs(-3.5)", &p).unwrap(), 3.5);
        assert_eq!(eval("min(3, 1, 2)", &p).unwrap(), 1.0);
        assert_eq!(eval("max(3, 1, 2)", &p).unwrap(), 3.0);
        assert_eq!(eval("clamp(12, 0, 10)", &p).unwrap(), 10.0);
        assert!((eval("sin(angle)", &p).unwrap() - 0.5).abs() < 1e-12);
        assert!((eval("cos(60)", &p).unwrap() - 0.5).abs() < 1e-12);
        assert!((eval("sin(90)", &p).unwrap() - 1.0).abs() < 1e-12);
        // pi is the circle constant, not a half turn in degrees.
        assert!((eval("pi", &p).unwrap() - std::f64::consts::PI).abs() < 1e-12);
        assert!((eval("tau", &p).unwrap() - std::f64::consts::TAU).abs() < 1e-12);
        assert!((eval("atan(1)", &p).unwrap() - 45.0).abs() < 1e-12);
        assert!((eval("atan(2*pi*1/(2*pi))", &p).unwrap() - 45.0).abs() < 1e-12);
        assert!((eval("deg(atan(1))", &p).unwrap() - 45.0).abs() < 1e-12);
        assert!((eval("rad(180)/pi", &p).unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(eval("if(n > 3, 10, 20)", &p).unwrap(), 10.0);
        assert_eq!(eval("if(n == 4 && angle < 45, 1, 0)", &p).unwrap(), 1.0);
        assert_eq!(eval("if(!(n == 4), 1, 0)", &p).unwrap(), 0.0);
        // Lazy arm: the unchosen branch may divide by zero.
        assert_eq!(eval("if(n != 0, 100/n, 100/n)", &p).unwrap(), 25.0);
        assert_eq!(eval("if(n == 0, 100/n, 7)", &p).unwrap(), 7.0);
    }

    #[test]
    fn units_convert_to_mm_and_degrees() {
        let p = params(&[]);
        assert_eq!(eval("10mm", &p).unwrap(), 10.0);
        assert_eq!(eval("2in", &p).unwrap(), 50.8);
        assert_eq!(eval("1 ft", &p).unwrap(), 304.8);
        assert_eq!(eval("2.54cm", &p).unwrap(), 25.4);
        assert_eq!(eval("100thou", &p).unwrap(), 2.54);
        assert!((eval("sin(45deg)", &p).unwrap() - (0.5f64).sqrt()).abs() < 1e-12);
        assert!((eval("sin(0.7853981633974483rad)", &p).unwrap() - (0.5f64).sqrt()).abs() < 1e-12);
        assert!((eval("sin(1rad)", &p).unwrap() - 1.0f64.sin()).abs() < 1e-12);
        assert!((eval("sin(0.25turn)", &p).unwrap() - 1.0).abs() < 1e-12);
        assert_eq!(eval("2.5e1mm", &p).unwrap(), 25.0);
        // A unit never swallows a longer identifier.
        assert!(eval("5muffin", &p).is_err());
    }

    #[test]
    fn dependencies_are_reported() {
        let deps = dependencies("wall*2 + if(n > 1, sqrt(plate), clamp(x, 0, 1))").unwrap();
        assert_eq!(
            deps,
            ["n", "plate", "wall", "x"]
                .iter()
                .map(|s| s.to_string())
                .collect::<BTreeSet<_>>()
        );
        assert!(dependencies("sin(pi/2)").unwrap().is_empty());
        assert!(dependencies("atan(2*pi*r/pitch)").unwrap().len() == 2);
    }

    #[test]
    fn errors_are_helpful() {
        let p = params(&[("wall", 2.0)]);
        let err = eval("walll*2", &p).unwrap_err();
        assert!(err.contains("'walll'") && err.contains("available parameters: wall"), "{err}");

        let empty = params(&[]);
        let err = eval("wall*2", &empty).unwrap_err();
        assert!(err.contains("no parameters defined"), "{err}");

        assert!(eval("1 + ", &params(&[])).is_err());
        assert!(eval("1 / 0", &params(&[])).is_err());
        assert!(eval("import os", &params(&[])).is_err());
        assert!(eval("", &params(&[])).is_err());
        assert!(eval("sqrt(-1)", &params(&[])).is_err());
        assert!(eval("clamp(1, 5, 0)", &params(&[])).is_err());
        assert!(eval("nope(1)", &params(&[])).unwrap_err().contains("unknown function"));
        assert!(eval("min()", &params(&[])).is_err());
    }

    #[test]
    fn deeply_nested_and_flat_expressions_are_rejected_safely() {
        let p = params(&[("x", 1.0)]);
        let nested = format!("{}1{}", "(".repeat(50_000), ")".repeat(50_000));
        let err = eval(&nested, &p).unwrap_err();
        assert!(err.contains("nested too deeply"), "{err}");
        assert!(dependencies(&nested).is_err());

        let flat = format!("{}1", "1+".repeat(50_000));
        let err = eval(&flat, &p).unwrap_err();
        assert!(err.contains("deeply chained") || err.contains("too complex"), "{err}");
        assert!(dependencies(&flat).is_err());

        let huge_args = format!("min({})", vec!["1"; 5_000].join(","));
        let err = eval(&huge_args, &p).unwrap_err();
        assert!(err.contains("too complex"), "{err}");

        // Ordinary expressions still work.
        let ok = format!("{}1", "1+".repeat(100));
        assert_eq!(eval(&ok, &p).unwrap(), 101.0);
    }

    #[test]
    fn rejects_injection() {
        let p = params(&[("a", 1.0)]);
        for bad in ["a;a", "a=2", "__import__", "a(b)", "0x1f"] {
            // Must either error or evaluate as pure arithmetic — never execute.
            assert!(eval(bad, &p).is_err() || eval(bad, &p).unwrap().is_finite(), "{bad}");
        }
    }
}
