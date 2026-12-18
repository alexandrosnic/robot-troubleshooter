//! MCAP reader, written from the published format specification.
//!
//! Reads a file front to back, so it also works on a recording that was cut
//! off before the footer was written.

use std::fmt;
use std::io::Read;

pub const MAGIC: [u8; 8] = [0x89, b'M', b'C', b'A', b'P', 0x30, b'\r', b'\n'];

const OP_HEADER: u8 = 0x01;
const OP_SCHEMA: u8 = 0x03;
const OP_CHANNEL: u8 = 0x04;
const OP_MESSAGE: u8 = 0x05;
const OP_CHUNK: u8 = 0x06;
const OP_DATA_END: u8 = 0x0F;

/// Upper limit for one uncompressed chunk. Guards against corrupt sizes.
const MAX_CHUNK: u64 = 4 << 30;

#[derive(Debug)]
pub enum McapError {
    Io(std::io::Error),
    Format { offset: u64, msg: String },
}

impl fmt::Display for McapError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            McapError::Io(e) => write!(f, "read error: {e}"),
            McapError::Format { offset, msg } => write!(f, "bad MCAP data at byte {offset}: {msg}"),
        }
    }
}

impl From<std::io::Error> for McapError {
    fn from(e: std::io::Error) -> Self {
        McapError::Io(e)
    }
}

#[derive(Debug, Clone)]
pub struct Header {
    pub profile: String,
    pub library: String,
}

#[derive(Debug, Clone)]
pub struct Schema {
    pub id: u16,
    pub name: String,
    pub encoding: String,
    pub data: Vec<u8>,
}

#[derive(Debug, Clone)]
pub struct Channel {
    pub id: u16,
    pub schema_id: u16,
    pub topic: String,
    pub message_encoding: String,
    pub metadata: Vec<(String, String)>,
}

#[derive(Debug)]
pub struct Message<'a> {
    pub channel_id: u16,
    pub sequence: u32,
    pub log_time: u64,
    pub publish_time: u64,
    pub data: &'a [u8],
}

#[derive(Debug)]
pub enum Record<'a> {
    Header(Header),
    Schema(Schema),
    Channel(Channel),
    Message(Message<'a>),
}

#[derive(Debug, Default)]
pub struct ScanResult {
    /// True when the end-of-data record was reached.
    pub complete: bool,
    /// Byte offset of the record that was cut off, if the file ends early.
    pub truncated_at: Option<u64>,
    pub chunks: u64,
}

struct Cur<'a> {
    b: &'a [u8],
    p: usize,
}

impl<'a> Cur<'a> {
    fn new(b: &'a [u8]) -> Self {
        Cur { b, p: 0 }
    }
    fn take(&mut self, n: usize) -> Result<&'a [u8], String> {
        if self.b.len() - self.p < n {
            return Err(format!("record needs {n} more bytes, {} left", self.b.len() - self.p));
        }
        let s = &self.b[self.p..self.p + n];
        self.p += n;
        Ok(s)
    }
    fn u16(&mut self) -> Result<u16, String> {
        Ok(u16::from_le_bytes(self.take(2)?.try_into().unwrap()))
    }
    fn u32(&mut self) -> Result<u32, String> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }
    fn u64(&mut self) -> Result<u64, String> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }
    fn string(&mut self) -> Result<String, String> {
        let n = self.u32()? as usize;
        Ok(String::from_utf8_lossy(self.take(n)?).into_owned())
    }
    fn map(&mut self) -> Result<Vec<(String, String)>, String> {
        let n = self.u32()? as usize;
        let mut inner = Cur::new(self.take(n)?);
        let mut out = Vec::new();
        while inner.p < inner.b.len() {
            let k = inner.string()?;
            let v = inner.string()?;
            out.push((k, v));
        }
        Ok(out)
    }
    fn rest(&mut self) -> &'a [u8] {
        let s = &self.b[self.p..];
        self.p = self.b.len();
        s
    }
}

fn parse_header(b: &[u8]) -> Result<Header, String> {
    let mut c = Cur::new(b);
    Ok(Header { profile: c.string()?, library: c.string()? })
}

fn parse_schema(b: &[u8]) -> Result<Schema, String> {
    let mut c = Cur::new(b);
    let id = c.u16()?;
    let name = c.string()?;
    let encoding = c.string()?;
    let n = c.u32()? as usize;
    Ok(Schema { id, name, encoding, data: c.take(n)?.to_vec() })
}

fn parse_channel(b: &[u8]) -> Result<Channel, String> {
    let mut c = Cur::new(b);
    Ok(Channel {
        id: c.u16()?,
        schema_id: c.u16()?,
        topic: c.string()?,
        message_encoding: c.string()?,
        metadata: c.map()?,
    })
}

fn parse_message(b: &[u8]) -> Result<Message<'_>, String> {
    let mut c = Cur::new(b);
    Ok(Message {
        channel_id: c.u16()?,
        sequence: c.u32()?,
        log_time: c.u64()?,
        publish_time: c.u64()?,
        data: c.rest(),
    })
}

fn decompress(compression: &str, data: &[u8], size: u64, out: &mut Vec<u8>) -> Result<(), String> {
    out.clear();
    if size > MAX_CHUNK {
        return Err(format!("chunk claims {size} uncompressed bytes"));
    }
    match compression {
        "" => out.extend_from_slice(data),
        "zstd" => {
            let d = zstd::stream::read::Decoder::new(data).map_err(|e| format!("zstd: {e}"))?;
            d.take(size + 1).read_to_end(out).map_err(|e| format!("zstd: {e}"))?;
        }
        "lz4" => {
            let d = lz4_flex::frame::FrameDecoder::new(data);
            d.take(size + 1).read_to_end(out).map_err(|e| format!("lz4: {e}"))?;
        }
        other => return Err(format!("unsupported chunk compression '{other}'")),
    }
    if out.len() as u64 != size {
        return Err(format!("chunk decompressed to {} bytes, expected {size}", out.len()));
    }
    Ok(())
}

/// Hands one data record to the caller. Records that carry no data for us are skipped.
fn dispatch(op: u8, body: &[u8], f: &mut dyn FnMut(Record)) -> Result<(), String> {
    match op {
        OP_HEADER => f(Record::Header(parse_header(body)?)),
        OP_SCHEMA => f(Record::Schema(parse_schema(body)?)),
        OP_CHANNEL => f(Record::Channel(parse_channel(body)?)),
        OP_MESSAGE => f(Record::Message(parse_message(body)?)),
        _ => {}
    }
    Ok(())
}

fn read_chunk(body: &[u8], scratch: &mut Vec<u8>, f: &mut dyn FnMut(Record)) -> Result<(), String> {
    let mut c = Cur::new(body);
    let _start = c.u64()?;
    let _end = c.u64()?;
    let size = c.u64()?;
    let crc = c.u32()?;
    let compression = c.string()?;
    let n = c.u64()?;
    let n = usize::try_from(n).map_err(|_| "chunk length too large".to_string())?;
    let data = c.take(n)?;
    decompress(&compression, data, size, scratch)?;
    if crc != 0 && crc32fast::hash(scratch) != crc {
        return Err("chunk checksum does not match".into());
    }
    let mut inner = Cur::new(scratch);
    while inner.p < inner.b.len() {
        let op = inner.take(1)?[0];
        let len = usize::try_from(inner.u64()?).map_err(|_| "record length too large".to_string())?;
        let rec = inner.take(len)?;
        dispatch(op, rec, f)?;
    }
    Ok(())
}

/// Reads as many bytes as the reader has, up to the size of `buf`.
fn read_full<R: Read>(r: &mut R, buf: &mut [u8]) -> std::io::Result<usize> {
    let mut n = 0;
    while n < buf.len() {
        match r.read(&mut buf[n..]) {
            Ok(0) => break,
            Ok(k) => n += k,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {}
            Err(e) => return Err(e),
        }
    }
    Ok(n)
}

/// Reads an MCAP stream from the start and calls `f` for every header,
/// schema, channel and message, in file order.
pub fn scan<R: Read>(mut r: R, f: &mut dyn FnMut(Record)) -> Result<ScanResult, McapError> {
    let mut magic = [0u8; 8];
    if read_full(&mut r, &mut magic)? != 8 || magic != MAGIC {
        return Err(McapError::Format { offset: 0, msg: "not an MCAP file (wrong magic bytes)".into() });
    }
    let mut res = ScanResult::default();
    let mut offset = 8u64;
    let mut buf = Vec::new();
    let mut scratch = Vec::new();
    loop {
        let mut head = [0u8; 9];
        let got = read_full(&mut r, &mut head)?;
        if got < 9 {
            res.truncated_at = Some(offset);
            break;
        }
        let op = head[0];
        let len = u64::from_le_bytes(head[1..9].try_into().unwrap());
        buf.clear();
        (&mut r).take(len).read_to_end(&mut buf)?;
        if (buf.len() as u64) < len {
            res.truncated_at = Some(offset);
            break;
        }
        let at = offset;
        offset += 9 + len;
        let fmt = |msg: String| McapError::Format { offset: at, msg };
        match op {
            OP_DATA_END => {
                res.complete = true;
                break;
            }
            OP_CHUNK => {
                res.chunks += 1;
                read_chunk(&buf, &mut scratch, f).map_err(fmt)?;
            }
            _ => dispatch(op, &buf, f).map_err(fmt)?,
        }
    }
    Ok(res)
}

#[cfg(test)]
pub(crate) mod testutil {
    //! Builds small MCAP files by hand for the tests.

    pub fn s(out: &mut Vec<u8>, v: &str) {
        out.extend_from_slice(&(v.len() as u32).to_le_bytes());
        out.extend_from_slice(v.as_bytes());
    }

    pub fn record(out: &mut Vec<u8>, op: u8, body: &[u8]) {
        out.push(op);
        out.extend_from_slice(&(body.len() as u64).to_le_bytes());
        out.extend_from_slice(body);
    }

    pub fn header(profile: &str) -> Vec<u8> {
        let mut b = Vec::new();
        s(&mut b, profile);
        s(&mut b, "test");
        b
    }

    pub fn schema(id: u16, name: &str, text: &str) -> Vec<u8> {
        let mut b = id.to_le_bytes().to_vec();
        s(&mut b, name);
        s(&mut b, "ros2msg");
        s(&mut b, text);
        b
    }

    pub fn channel(id: u16, schema_id: u16, topic: &str, meta: &[(&str, &str)]) -> Vec<u8> {
        let mut b = id.to_le_bytes().to_vec();
        b.extend_from_slice(&schema_id.to_le_bytes());
        s(&mut b, topic);
        s(&mut b, "cdr");
        let mut m = Vec::new();
        for (k, v) in meta {
            s(&mut m, k);
            s(&mut m, v);
        }
        b.extend_from_slice(&(m.len() as u32).to_le_bytes());
        b.extend_from_slice(&m);
        b
    }

    pub fn message(channel: u16, log_time: u64, data: &[u8]) -> Vec<u8> {
        let mut b = channel.to_le_bytes().to_vec();
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&log_time.to_le_bytes());
        b.extend_from_slice(&log_time.to_le_bytes());
        b.extend_from_slice(data);
        b
    }

    /// Wraps already-encoded records in an uncompressed chunk.
    pub fn chunk(records: &[u8], crc: u32) -> Vec<u8> {
        let mut b = Vec::new();
        b.extend_from_slice(&0u64.to_le_bytes());
        b.extend_from_slice(&0u64.to_le_bytes());
        b.extend_from_slice(&(records.len() as u64).to_le_bytes());
        b.extend_from_slice(&crc.to_le_bytes());
        s(&mut b, "");
        b.extend_from_slice(&(records.len() as u64).to_le_bytes());
        b.extend_from_slice(records);
        b
    }
}

#[cfg(test)]
mod tests {
    use super::testutil::*;
    use super::*;

    fn sample() -> Vec<u8> {
        let mut f = MAGIC.to_vec();
        record(&mut f, OP_HEADER, &header("ros2"));
        record(&mut f, OP_SCHEMA, &schema(1, "std_msgs/msg/Bool", "bool data"));
        let mut inner = Vec::new();
        record(&mut inner, OP_CHANNEL, &channel(1, 1, "/flag", &[("k", "v")]));
        record(&mut inner, OP_MESSAGE, &message(1, 42, &[0, 1, 0, 0, 1]));
        let crc = crc32fast::hash(&inner);
        record(&mut f, OP_CHUNK, &chunk(&inner, crc));
        record(&mut f, OP_DATA_END, &[0, 0, 0, 0]);
        f
    }

    fn collect(bytes: &[u8]) -> (Vec<String>, Result<ScanResult, McapError>) {
        let mut seen = Vec::new();
        let res = scan(bytes, &mut |r| {
            seen.push(match r {
                Record::Header(h) => format!("header {}", h.profile),
                Record::Schema(s) => format!("schema {} {}", s.id, s.name),
                Record::Channel(c) => format!("channel {} {} {:?}", c.id, c.topic, c.metadata),
                Record::Message(m) => format!("message {} {} {:?}", m.channel_id, m.log_time, m.data),
            })
        });
        (seen, res)
    }

    #[test]
    fn reads_records_inside_and_outside_chunks() {
        let (seen, res) = collect(&sample());
        let res = res.unwrap();
        assert!(res.complete);
        assert_eq!(res.chunks, 1);
        assert_eq!(
            seen,
            vec![
                "header ros2",
                "schema 1 std_msgs/msg/Bool",
                "channel 1 /flag [(\"k\", \"v\")]",
                "message 1 42 [0, 1, 0, 0, 1]",
            ]
        );
    }

    #[test]
    fn a_file_cut_off_mid_record_keeps_what_came_before() {
        let full = sample();
        let cut = &full[..full.len() - 20];
        let (seen, res) = collect(cut);
        let res = res.unwrap();
        assert!(!res.complete);
        assert!(res.truncated_at.is_some());
        assert_eq!(seen.len(), 2, "header and schema come before the cut-off chunk");
    }

    #[test]
    fn rejects_a_file_that_is_not_mcap() {
        let (_, res) = collect(b"not an mcap file at all");
        assert!(matches!(res, Err(McapError::Format { offset: 0, .. })));
    }

    #[test]
    fn rejects_a_chunk_with_a_wrong_checksum() {
        let mut f = MAGIC.to_vec();
        let mut inner = Vec::new();
        record(&mut inner, OP_CHANNEL, &channel(1, 0, "/x", &[]));
        record(&mut f, OP_CHUNK, &chunk(&inner, 12345));
        let (_, res) = collect(&f);
        assert!(res.unwrap_err().to_string().contains("checksum"));
    }
}
