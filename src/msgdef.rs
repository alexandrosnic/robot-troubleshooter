//! Parser for ROS 2 message definitions (`.msg` text), as stored in a bag's
//! schema records: the main definition followed by every type it depends on.

use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Prim {
    Bool,
    Byte,
    Char,
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    I64,
    U64,
    F32,
    F64,
    String,
    WString,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Base {
    Prim(Prim),
    /// Another message, named "package/Type".
    Msg(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Arity {
    One,
    Fixed(usize),
    /// A sequence with a length prefix, bounded or not.
    Seq,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Field {
    pub name: String,
    pub base: Base,
    pub arity: Arity,
}

#[derive(Debug, Clone, Default)]
pub struct MsgDef {
    pub fields: Vec<Field>,
}

#[derive(Debug, Clone)]
pub struct TypeSet {
    /// Name of the top-level type, as "package/Type".
    pub root: String,
    pub defs: HashMap<String, MsgDef>,
}

impl TypeSet {
    /// True when the message starts with a `std_msgs/Header` field.
    pub fn has_leading_header(&self) -> bool {
        self.defs[&self.root]
            .fields
            .first()
            .is_some_and(|f| f.arity == Arity::One && f.base == Base::Msg("std_msgs/Header".into()))
    }
}

/// "pkg/msg/Type" and "pkg/Type" both become "pkg/Type".
pub fn normalise(name: &str) -> String {
    let parts: Vec<&str> = name.trim().split('/').collect();
    match parts.as_slice() {
        [pkg, "msg", ty] => format!("{pkg}/{ty}"),
        _ => name.trim().to_string(),
    }
}

fn prim(name: &str) -> Option<Prim> {
    Some(match name {
        "bool" => Prim::Bool,
        "byte" => Prim::Byte,
        "char" => Prim::Char,
        "int8" => Prim::I8,
        "uint8" => Prim::U8,
        "int16" => Prim::I16,
        "uint16" => Prim::U16,
        "int32" => Prim::I32,
        "uint32" => Prim::U32,
        "int64" => Prim::I64,
        "uint64" => Prim::U64,
        "float32" => Prim::F32,
        "float64" => Prim::F64,
        "string" => Prim::String,
        "wstring" => Prim::WString,
        _ => return None,
    })
}

/// Removes a trailing `# comment`, leaving `#` inside quotes alone.
fn strip_comment(line: &str) -> &str {
    let mut quote = None;
    for (i, ch) in line.char_indices() {
        match (quote, ch) {
            (None, '#') => return &line[..i],
            (None, '"') | (None, '\'') => quote = Some(ch),
            (Some(q), c) if c == q => quote = None,
            _ => {}
        }
    }
    line
}

fn parse_type(token: &str) -> Result<(String, Arity), String> {
    let (base, arity) = match token.find('[') {
        None => (token, Arity::One),
        Some(i) => {
            let inner = token[i..]
                .strip_prefix('[')
                .and_then(|t| t.strip_suffix(']'))
                .ok_or_else(|| format!("bad array type '{token}'"))?;
            let arity = if inner.is_empty() || inner.starts_with("<=") {
                Arity::Seq
            } else {
                Arity::Fixed(inner.parse().map_err(|_| format!("bad array size in '{token}'"))?)
            };
            (&token[..i], arity)
        }
    };
    // A bounded string, "string<=10", is read the same way as an unbounded one.
    let base = base.split("<=").next().unwrap_or(base);
    Ok((base.to_string(), arity))
}

/// Parses one line. Returns None for constants, which take no space in a message.
fn parse_line(line: &str) -> Result<Option<(String, Arity, String)>, String> {
    let mut it = line.splitn(2, char::is_whitespace);
    let ty = it.next().unwrap_or("");
    let rest = it.next().unwrap_or("").trim_start();
    let name_len = rest.find(|c: char| !(c.is_ascii_alphanumeric() || c == '_')).unwrap_or(rest.len());
    let name = &rest[..name_len];
    if name.is_empty() {
        return Err(format!("no field name in '{line}'"));
    }
    if rest[name_len..].trim_start().starts_with('=') {
        return Ok(None);
    }
    let (base, arity) = parse_type(ty)?;
    Ok(Some((base, arity, name.to_string())))
}

/// Parses the text of a `ros2msg` schema. `root_name` is the schema's name.
pub fn parse_schema(root_name: &str, text: &str) -> Result<TypeSet, String> {
    let root = normalise(root_name);
    // Fields are kept with their type as written until every definition is known.
    let mut raw: Vec<(String, Vec<(String, Arity, String)>)> = vec![(root.clone(), Vec::new())];
    for line in text.lines() {
        let line = strip_comment(line).trim();
        if line.is_empty() || line.starts_with("===") {
            continue;
        }
        if let Some(name) = line.strip_prefix("MSG:") {
            raw.push((normalise(name), Vec::new()));
            continue;
        }
        if line.starts_with("IDL:") {
            return Err("schema uses IDL sections, which are not supported yet".into());
        }
        if let Some(field) = parse_line(line)? {
            raw.last_mut().unwrap().1.push(field);
        }
    }

    let known: Vec<String> = raw.iter().map(|(n, _)| n.clone()).collect();
    let mut defs = HashMap::new();
    for (name, fields) in raw {
        let pkg = name.split('/').next().unwrap_or("").to_string();
        let mut out = Vec::new();
        for (base, arity, fname) in fields {
            let base = match prim(&base) {
                Some(p) => Base::Prim(p),
                None => {
                    let full = if base.contains('/') {
                        normalise(&base)
                    } else if base == "Header" && !known.contains(&format!("{pkg}/Header")) {
                        "std_msgs/Header".to_string()
                    } else {
                        format!("{pkg}/{base}")
                    };
                    if !known.contains(&full) {
                        return Err(format!("type '{full}' used by '{name}' is not defined in the schema"));
                    }
                    Base::Msg(full)
                }
            };
            out.push(Field { name: fname, base, arity });
        }
        // The first definition of a name wins, as in the ROS tools.
        defs.entry(name).or_insert(MsgDef { fields: out });
    }
    Ok(TypeSet { root, defs })
}

#[cfg(test)]
mod tests {
    use super::*;

    const IMU_LIKE: &str = "\
# A cut-down sensor message
std_msgs/Header header   # when and where
uint8 KIND_A=1
string LABEL=\"a#b\"
float64[9] covariance
geometry_msgs/Vector3[] points
string<=10[<=3] names
int32 count 7
================================================================================
MSG: std_msgs/msg/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
================================================================================
MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
";

    #[test]
    fn parses_fields_arrays_and_dependencies() {
        let t = parse_schema("demo_msgs/msg/Thing", IMU_LIKE).unwrap();
        assert_eq!(t.root, "demo_msgs/Thing");
        let f = &t.defs["demo_msgs/Thing"].fields;
        let names: Vec<&str> = f.iter().map(|f| f.name.as_str()).collect();
        assert_eq!(names, ["header", "covariance", "points", "names", "count"]);
        assert_eq!(f[0].base, Base::Msg("std_msgs/Header".into()));
        assert_eq!(f[1].arity, Arity::Fixed(9));
        assert_eq!(f[2].arity, Arity::Seq);
        assert_eq!(f[3].base, Base::Prim(Prim::String));
        assert_eq!(f[3].arity, Arity::Seq);
        assert_eq!(f[4].base, Base::Prim(Prim::I32));
        assert!(t.has_leading_header());
        assert_eq!(t.defs["std_msgs/Header"].fields.len(), 2);
    }

    #[test]
    fn a_bare_type_name_means_the_same_package() {
        let t = parse_schema("pkg/msg/Outer", "Inner a\n====\nMSG: pkg/msg/Inner\nbool b\n").unwrap();
        assert_eq!(t.defs["pkg/Outer"].fields[0].base, Base::Msg("pkg/Inner".into()));
        assert!(!t.has_leading_header());
    }

    #[test]
    fn a_missing_dependency_is_an_error() {
        let e = parse_schema("pkg/msg/Outer", "other/Thing a\n").unwrap_err();
        assert!(e.contains("other/Thing"), "{e}");
    }

    #[test]
    fn an_empty_definition_has_no_fields() {
        let t = parse_schema("std_msgs/msg/Empty", "").unwrap();
        assert!(t.defs["std_msgs/Empty"].fields.is_empty());
    }
}
