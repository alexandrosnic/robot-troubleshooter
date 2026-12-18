//! Decoder for the byte format ROS 2 uses for messages (CDR, version 1).
//!
//! A message is a 4-byte header that gives the byte order, then the fields
//! in definition order. Every number is padded so that it starts at a
//! multiple of its own size, counted from the end of the header.

use crate::msgdef::{Arity, Base, Field, Prim, TypeSet};
use serde_json::{Map, Number, Value};

struct Rd<'a> {
    b: &'a [u8],
    p: usize,
    le: bool,
}

impl<'a> Rd<'a> {
    fn new(data: &'a [u8]) -> Result<Self, String> {
        if data.len() < 4 {
            return Err("message is shorter than the 4-byte CDR header".into());
        }
        let le = match (data[0], data[1]) {
            (0, 0) => false,
            (0, 1) => true,
            (a, b) => return Err(format!("unsupported CDR encoding id {a:02x}{b:02x}")),
        };
        Ok(Rd { b: &data[4..], p: 0, le })
    }

    fn left(&self) -> usize {
        self.b.len() - self.p
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        if self.left() < n {
            return Err(format!("message ends early: need {n} bytes at offset {}, {} left", self.p, self.left()));
        }
        let s = &self.b[self.p..self.p + n];
        self.p += n;
        Ok(s)
    }

    fn aligned<const N: usize>(&mut self) -> Result<[u8; N], String> {
        self.p = (self.p + N - 1) & !(N - 1);
        Ok(self.take(N)?.try_into().unwrap())
    }

    fn u16(&mut self) -> Result<u16, String> {
        let a = self.aligned::<2>()?;
        Ok(if self.le { u16::from_le_bytes(a) } else { u16::from_be_bytes(a) })
    }
    fn u32(&mut self) -> Result<u32, String> {
        let a = self.aligned::<4>()?;
        Ok(if self.le { u32::from_le_bytes(a) } else { u32::from_be_bytes(a) })
    }
    fn u64(&mut self) -> Result<u64, String> {
        let a = self.aligned::<8>()?;
        Ok(if self.le { u64::from_le_bytes(a) } else { u64::from_be_bytes(a) })
    }

    fn string(&mut self) -> Result<String, String> {
        let n = self.u32()? as usize;
        let bytes = self.take(n)?;
        // The length counts the closing zero byte.
        let bytes = bytes.strip_suffix(&[0]).unwrap_or(bytes);
        Ok(String::from_utf8_lossy(bytes).into_owned())
    }

    fn prim(&mut self, p: Prim) -> Result<Value, String> {
        Ok(match p {
            Prim::Bool => Value::Bool(self.take(1)?[0] != 0),
            Prim::Byte | Prim::Char | Prim::U8 => Value::from(self.take(1)?[0]),
            Prim::I8 => Value::from(self.take(1)?[0] as i8),
            Prim::U16 => Value::from(self.u16()?),
            Prim::I16 => Value::from(self.u16()? as i16),
            Prim::U32 => Value::from(self.u32()?),
            Prim::I32 => Value::from(self.u32()? as i32),
            Prim::U64 => Value::from(self.u64()?),
            Prim::I64 => Value::from(self.u64()? as i64),
            Prim::F32 => float(f32::from_bits(self.u32()?) as f64),
            Prim::F64 => float(f64::from_bits(self.u64()?)),
            Prim::String => Value::String(self.string()?),
            Prim::WString => return Err("wstring fields are not supported yet".into()),
        })
    }

    fn one(&mut self, types: &TypeSet, base: &Base) -> Result<Value, String> {
        match base {
            Base::Prim(p) => self.prim(*p),
            Base::Msg(name) => self.message(types, name),
        }
    }

    fn many(&mut self, types: &TypeSet, base: &Base, n: usize) -> Result<Value, String> {
        if let Base::Prim(Prim::U8 | Prim::Byte | Prim::Char) = base {
            return Ok(Value::Array(self.take(n)?.iter().map(|b| Value::from(*b)).collect()));
        }
        // Every element takes at least one byte, so a larger count is corrupt.
        if n > self.left() {
            return Err(format!("array of {n} elements does not fit in the {} bytes left", self.left()));
        }
        let mut out = Vec::with_capacity(n);
        for _ in 0..n {
            out.push(self.one(types, base)?);
        }
        Ok(Value::Array(out))
    }

    fn field(&mut self, types: &TypeSet, f: &Field) -> Result<Value, String> {
        match f.arity {
            Arity::One => self.one(types, &f.base),
            Arity::Fixed(n) => self.many(types, &f.base, n),
            Arity::Seq => {
                let n = self.u32()? as usize;
                self.many(types, &f.base, n)
            }
        }
    }

    fn message(&mut self, types: &TypeSet, name: &str) -> Result<Value, String> {
        let def = types.defs.get(name).ok_or_else(|| format!("no definition for '{name}'"))?;
        let mut map = Map::new();
        if def.fields.is_empty() {
            // A message with no fields is sent as one unused byte.
            self.take(1)?;
        }
        for f in &def.fields {
            let v = self.field(types, f).map_err(|e| format!("{}: {e}", f.name))?;
            map.insert(f.name.clone(), v);
        }
        Ok(Value::Object(map))
    }
}

/// Infinity and not-a-number have no JSON form and become null.
fn float(v: f64) -> Value {
    Number::from_f64(v).map(Value::Number).unwrap_or(Value::Null)
}

/// Decodes one whole message into a JSON value, fields in definition order.
pub fn decode(types: &TypeSet, data: &[u8]) -> Result<Value, String> {
    Rd::new(data)?.message(types, &types.root)
}

/// The stamp and frame of a leading `std_msgs/Header`.
#[derive(Debug, PartialEq, Eq)]
pub struct HeaderPeek {
    pub sec: i32,
    pub nanosec: u32,
    pub frame_id: String,
}

/// Reads only the leading header of a message, without decoding the rest.
/// Call it only for types where `TypeSet::has_leading_header` is true.
pub fn peek_header(data: &[u8]) -> Result<HeaderPeek, String> {
    let mut rd = Rd::new(data)?;
    Ok(HeaderPeek { sec: rd.u32()? as i32, nanosec: rd.u32()?, frame_id: rd.string()? })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::msgdef::parse_schema;
    use serde_json::json;

    const LE: [u8; 4] = [0, 1, 0, 0];

    #[test]
    fn pads_each_number_to_a_multiple_of_its_size() {
        let t = parse_schema("p/msg/T", "uint8 a\nuint32 b\nuint8 c\nfloat64 d\nint16 e\n").unwrap();
        let mut m = LE.to_vec();
        m.extend([7, 0, 0, 0]); // a, then 3 bytes of padding
        m.extend(0x01020304u32.to_le_bytes()); // b
        m.extend([9, 0, 0, 0, 0, 0, 0, 0]); // c, then 7 bytes of padding
        m.extend(1.5f64.to_le_bytes()); // d
        m.extend((-2i16).to_le_bytes()); // e
        assert_eq!(decode(&t, &m).unwrap(), json!({"a": 7, "b": 0x01020304, "c": 9, "d": 1.5, "e": -2}));
    }

    #[test]
    fn reads_strings_sequences_and_nested_messages() {
        let t = parse_schema(
            "p/msg/T",
            "string s\nuint16[] seq\nInner[2] pair\nbool[] flags\n===\nMSG: p/Inner\nint8 v\nstring name\n",
        )
        .unwrap();
        let mut m = LE.to_vec();
        m.extend(3u32.to_le_bytes());
        m.extend(b"hi\0"); // s, offset now 7
        m.push(0); // padding to 8
        m.extend(2u32.to_le_bytes()); // seq length
        m.extend(5u16.to_le_bytes());
        m.extend(6u16.to_le_bytes()); // offset 16
        m.push(0xFF); // pair[0].v = -1
        m.extend([0, 0, 0]); // padding to 20
        m.extend(2u32.to_le_bytes());
        m.extend(b"a\0"); // pair[0].name, offset 26
        m.push(3); // pair[1].v, offset 27
        m.push(0); // padding to 28
        m.extend(1u32.to_le_bytes());
        m.extend(b"\0"); // pair[1].name = "", offset 33
        m.extend([0, 0, 0]); // padding to 36
        m.extend(2u32.to_le_bytes());
        m.extend([1, 0]); // flags
        assert_eq!(
            decode(&t, &m).unwrap(),
            json!({
                "s": "hi",
                "seq": [5, 6],
                "pair": [{"v": -1, "name": "a"}, {"v": 3, "name": ""}],
                "flags": [true, false],
            })
        );
    }

    #[test]
    fn reads_big_endian_messages() {
        let t = parse_schema("p/msg/T", "uint32 a\nfloat32 b\n").unwrap();
        let mut m = vec![0, 0, 0, 0];
        m.extend(258u32.to_be_bytes());
        m.extend(0.5f32.to_be_bytes());
        assert_eq!(decode(&t, &m).unwrap(), json!({"a": 258, "b": 0.5}));
    }

    #[test]
    fn an_empty_message_is_one_byte() {
        let t = parse_schema("std_msgs/msg/Empty", "").unwrap();
        assert_eq!(decode(&t, &[0, 1, 0, 0, 0]).unwrap(), json!({}));
        assert!(decode(&t, &LE).is_err());
    }

    #[test]
    fn a_corrupt_length_is_an_error_not_a_crash() {
        let t = parse_schema("p/msg/T", "float64[] xs\n").unwrap();
        let mut m = LE.to_vec();
        m.extend(u32::MAX.to_le_bytes());
        let e = decode(&t, &m).unwrap_err();
        assert!(e.contains("xs"), "{e}");
    }

    #[test]
    fn peeks_at_the_header_without_the_rest() {
        let mut m = LE.to_vec();
        m.extend(12i32.to_le_bytes());
        m.extend(500u32.to_le_bytes());
        m.extend(5u32.to_le_bytes());
        m.extend(b"base\0");
        m.extend([1, 2, 3]); // the rest of the message, never looked at
        assert_eq!(
            peek_header(&m).unwrap(),
            HeaderPeek { sec: 12, nanosec: 500, frame_id: "base".into() }
        );
    }
}
