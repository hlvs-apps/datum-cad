// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The language of the cases: `(op number ... shape ...)`, for example `(cut (box 10 10 10) (move 5 5 -1 (cyl 2 12)))`.

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Node {
    pub op: String,
    pub num: Vec<f64>,
    pub kid: Vec<Node>,
}

impl Node {
    /// Number `i`, counted from 0.
    pub fn x(&self, i: usize) -> Result<f64, String> {
        self.num.get(i).copied().ok_or_else(|| format!("{}: too few numbers", self.op))
    }

    /// Shape `i`, counted from 0.
    pub fn child(&self, i: usize) -> Result<&Node, String> {
        self.kid.get(i).ok_or_else(|| format!("{}: too few shapes", self.op))
    }
}

pub fn parse(text: &str) -> Result<Node, String> {
    let spaced = text.replace('(', " ( ").replace(')', " ) ");
    let mut words = spaced.split_whitespace();
    if words.next() != Some("(") {
        return Err(format!("a shape starts with a bracket: {text}"));
    }
    let node = rest_of_node(&mut words)?;
    match words.next() {
        None => Ok(node),
        Some(w) => Err(format!("{w} after the end of the shape")),
    }
}

/// The node whose opening bracket was read just now.
fn rest_of_node<'a>(words: &mut impl Iterator<Item = &'a str>) -> Result<Node, String> {
    let mut node = Node { op: words.next().ok_or("a shape without a name")?.to_string(), ..Node::default() };
    loop {
        match words.next().ok_or("an open bracket")? {
            ")" => return Ok(node),
            "(" => node.kid.push(rest_of_node(words)?),
            w => node.num.push(w.parse().map_err(|_| format!("not a number: {w}"))?),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::parse;

    #[test]
    fn a_shape_is_read_with_its_numbers_and_children() {
        let n = parse("(move 1 -2.5 3e1 (union(sphere 2)(box 1 2 3)))").unwrap();
        assert_eq!((n.op.as_str(), n.num.as_slice()), ("move", [1.0, -2.5, 30.0].as_slice()));
        assert_eq!(n.kid[0].kid[1].num, [1.0, 2.0, 3.0]);
        assert!(n.x(3).is_err() && n.child(1).is_err());
    }

    #[test]
    fn what_is_not_a_shape_is_an_error() {
        for bad in ["", "sphere 2", "(", "(sphere", "(sphere 2", "(sphere two)", "(sphere 2) 3"] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }
}
