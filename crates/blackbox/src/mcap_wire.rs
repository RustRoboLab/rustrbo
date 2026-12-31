//! Minimal pure-Rust, zero-panic **MCAP v0** binary writer and reader.
//!
//! Follows the MCAP v0 framing spec: leading `\x89MCAP0\r\n` magic,
//! `[opcode: u8][body_len: u64 LE][body...]` records, trailing `Footer` and
//! closing `\x89MCAP0\r\n` magic.

use std::collections::BTreeMap;
use std::fs;
use std::io::Write;
use std::path::Path;

use crate::BlackboxError;
use crate::records::{BlackboxRecord, EdgeCaseTag};

/// MCAP v0 leading and trailing magic bytes.
pub const MCAP_MAGIC: [u8; 8] = [0x89, b'M', b'C', b'A', b'P', b'0', b'\r', b'\n'];

const OP_HEADER: u8 = 0x01;
const OP_FOOTER: u8 = 0x02;
const OP_CHANNEL: u8 = 0x04;
const OP_MESSAGE: u8 = 0x05;
const OP_METADATA: u8 = 0x0C;
const OP_DATA_END: u8 = 0x0F;

const EDGE_CASE_METADATA_NAME: &str = "edge_case";
const EDGE_CASE_TAG_KEY: &str = "tag_json";

/// Parsed contents of an MCAP file.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct McapContents {
    pub records: Vec<BlackboxRecord>,
    pub edge_cases: Vec<EdgeCaseTag>,
    pub channels: Vec<(u16, String)>,
}

/// Streaming MCAP v0 writer encoding `BlackboxRecord` payloads as JSON.
pub struct McapWriter<W: Write> {
    writer: W,
    channel_sequences: BTreeMap<u16, u32>,
}

impl<W: Write> McapWriter<W> {
    /// Creates a new writer and immediately writes the leading magic and Header record.
    pub fn new(mut writer: W) -> Result<Self, BlackboxError> {
        writer.write_all(&MCAP_MAGIC)?;

        let mut header_body = Vec::with_capacity(64);
        write_str(&mut header_body, "rustrbo");
        write_str(&mut header_body, "rustrbo-blackbox");
        write_record(&mut writer, OP_HEADER, &header_body)?;

        Ok(Self {
            writer,
            channel_sequences: BTreeMap::new(),
        })
    }

    /// Writes a `BlackboxRecord`, registering its channel record lazily on first use.
    pub fn write_blackbox_record(&mut self, record: &BlackboxRecord) -> Result<(), BlackboxError> {
        let channel_id = record.channel_id();
        if !self.channel_sequences.contains_key(&channel_id) {
            self.write_channel(channel_id, record.topic())?;
            self.channel_sequences.insert(channel_id, 0);
        }

        let seq = match self.channel_sequences.get_mut(&channel_id) {
            Some(counter) => {
                let current = *counter;
                *counter = counter.saturating_add(1);
                current
            }
            None => 0,
        };

        let payload = serde_json::to_vec(record)?;
        let ts_ns = record.timestamp().as_u64();

        let mut body = Vec::with_capacity(22 + payload.len());
        body.extend_from_slice(&channel_id.to_le_bytes());
        body.extend_from_slice(&seq.to_le_bytes());
        body.extend_from_slice(&ts_ns.to_le_bytes()); // log_time
        body.extend_from_slice(&ts_ns.to_le_bytes()); // publish_time
        body.extend_from_slice(&payload);

        write_record(&mut self.writer, OP_MESSAGE, &body)
    }

    /// Writes an `EdgeCaseTag` as an MCAP Metadata record.
    pub fn write_edge_case(&mut self, tag: &EdgeCaseTag) -> Result<(), BlackboxError> {
        let tag_json = serde_json::to_string(tag)?;

        let mut map_bytes = Vec::with_capacity(EDGE_CASE_TAG_KEY.len() + tag_json.len() + 8);
        write_str(&mut map_bytes, EDGE_CASE_TAG_KEY);
        write_str(&mut map_bytes, &tag_json);

        let mut body = Vec::with_capacity(EDGE_CASE_METADATA_NAME.len() + map_bytes.len() + 8);
        write_str(&mut body, EDGE_CASE_METADATA_NAME);
        let map_len = u32::try_from(map_bytes.len())
            .map_err(|_| BlackboxError::CorruptMcap("metadata map exceeds u32".to_string()))?;
        body.extend_from_slice(&map_len.to_le_bytes());
        body.extend_from_slice(&map_bytes);

        write_record(&mut self.writer, OP_METADATA, &body)
    }

    /// Writes `DataEnd`, `Footer`, trailing magic bytes, and flushes the underlying writer.
    pub fn finish(mut self) -> Result<W, BlackboxError> {
        // DataEnd: data_section_crc = 0 (CRC disabled).
        write_record(&mut self.writer, OP_DATA_END, &0u32.to_le_bytes())?;

        // Footer: summary_start=0, summary_offset_start=0, summary_crc=0.
        let mut footer_body = Vec::with_capacity(20);
        footer_body.extend_from_slice(&0u64.to_le_bytes());
        footer_body.extend_from_slice(&0u64.to_le_bytes());
        footer_body.extend_from_slice(&0u32.to_le_bytes());
        write_record(&mut self.writer, OP_FOOTER, &footer_body)?;

        self.writer.write_all(&MCAP_MAGIC)?;
        self.writer.flush()?;
        Ok(self.writer)
    }

    fn write_channel(&mut self, channel_id: u16, topic: &str) -> Result<(), BlackboxError> {
        let mut body = Vec::with_capacity(topic.len() + 24);
        body.extend_from_slice(&channel_id.to_le_bytes());
        body.extend_from_slice(&0u16.to_le_bytes()); // schema_id = 0 (schemaless JSON)
        write_str(&mut body, topic);
        write_str(&mut body, "json"); // message_encoding
        body.extend_from_slice(&0u32.to_le_bytes()); // empty metadata map
        write_record(&mut self.writer, OP_CHANNEL, &body)
    }
}

fn write_str(buf: &mut Vec<u8>, s: &str) {
    let len = s.len().min(u32::MAX as usize) as u32;
    buf.extend_from_slice(&len.to_le_bytes());
    buf.extend_from_slice(s.as_bytes());
}

fn write_record<W: Write>(writer: &mut W, opcode: u8, body: &[u8]) -> Result<(), BlackboxError> {
    let body_len = u64::try_from(body.len())
        .map_err(|_| BlackboxError::CorruptMcap("record length exceeds u64".to_string()))?;
    writer.write_all(&[opcode])?;
    writer.write_all(&body_len.to_le_bytes())?;
    writer.write_all(body)?;
    Ok(())
}

/// Reads and validates an MCAP v0 file from disk.
pub fn read_mcap_file(path: impl AsRef<Path>) -> Result<McapContents, BlackboxError> {
    let bytes = fs::read(path)?;
    read_mcap_bytes(&bytes)
}

/// Parses and validates an MCAP v0 byte buffer without panicking on corrupt input.
pub fn read_mcap_bytes(bytes: &[u8]) -> Result<McapContents, BlackboxError> {
    let min_len = MCAP_MAGIC.len().saturating_mul(2);
    if bytes.len() < min_len {
        return Err(BlackboxError::CorruptMcap(
            "buffer shorter than leading and trailing MCAP magic".to_string(),
        ));
    }
    let leading = bytes
        .get(..MCAP_MAGIC.len())
        .ok_or_else(|| BlackboxError::CorruptMcap("missing leading magic".to_string()))?;
    if leading != MCAP_MAGIC {
        return Err(BlackboxError::CorruptMcap(
            "invalid leading MCAP magic".to_string(),
        ));
    }
    let end_limit = bytes.len().saturating_sub(MCAP_MAGIC.len());
    let trailing = bytes
        .get(end_limit..)
        .ok_or_else(|| BlackboxError::CorruptMcap("missing trailing magic".to_string()))?;
    if trailing != MCAP_MAGIC {
        return Err(BlackboxError::CorruptMcap(
            "invalid trailing MCAP magic".to_string(),
        ));
    }

    let mut pos = MCAP_MAGIC.len();
    let mut contents = McapContents::default();
    let mut saw_header = false;
    let mut saw_footer = false;

    while pos < end_limit {
        let opcode = *bytes
            .get(pos)
            .ok_or_else(|| BlackboxError::CorruptMcap("truncated record opcode".to_string()))?;
        pos = pos.saturating_add(1);

        let len_bytes = read_slice(bytes, &mut pos, 8, end_limit)?;
        let body_len = u64::from_le_bytes(to_array_8(len_bytes)?) as usize;
        let body = read_slice(bytes, &mut pos, body_len, end_limit)?;

        match opcode {
            OP_HEADER => {
                saw_header = true;
            }
            OP_CHANNEL => {
                let mut cur = 0usize;
                let id_bytes = read_slice(body, &mut cur, 2, body.len())?;
                let id = u16::from_le_bytes(to_array_2(id_bytes)?);
                let _schema_id = read_slice(body, &mut cur, 2, body.len())?;
                let topic = read_str(body, &mut cur)?;
                contents.channels.push((id, topic));
            }
            OP_MESSAGE => {
                if body.len() < 22 {
                    return Err(BlackboxError::CorruptMcap(
                        "MESSAGE record shorter than 22-byte header".to_string(),
                    ));
                }
                let payload = body.get(22..).ok_or_else(|| {
                    BlackboxError::CorruptMcap("missing MESSAGE payload".to_string())
                })?;
                let record: BlackboxRecord = serde_json::from_slice(payload).map_err(|e| {
                    BlackboxError::CorruptMcap(format!("invalid MESSAGE JSON payload: {e}"))
                })?;
                contents.records.push(record);
            }
            OP_METADATA => {
                if let Some(tag) = parse_edge_case_metadata(body)? {
                    contents.edge_cases.push(tag);
                }
            }
            OP_DATA_END => {}
            OP_FOOTER => {
                saw_footer = true;
                break;
            }
            _ => {
                // Unknown optional record types are skipped safely per MCAP forward-compatibility.
            }
        }
    }

    if !saw_header {
        return Err(BlackboxError::CorruptMcap(
            "missing Header record".to_string(),
        ));
    }
    if !saw_footer {
        return Err(BlackboxError::CorruptMcap(
            "missing Footer record".to_string(),
        ));
    }

    Ok(contents)
}

fn parse_edge_case_metadata(body: &[u8]) -> Result<Option<EdgeCaseTag>, BlackboxError> {
    let mut cur = 0usize;
    let name = read_str(body, &mut cur)?;
    if name != EDGE_CASE_METADATA_NAME {
        return Ok(None);
    }
    let map_len_bytes = read_slice(body, &mut cur, 4, body.len())?;
    let map_len = u32::from_le_bytes(to_array_4(map_len_bytes)?) as usize;
    let map_slice = read_slice(body, &mut cur, map_len, body.len())?;

    let mut mcur = 0usize;
    while mcur < map_slice.len() {
        let key = read_str(map_slice, &mut mcur)?;
        let val = read_str(map_slice, &mut mcur)?;
        if key == EDGE_CASE_TAG_KEY {
            let tag: EdgeCaseTag = serde_json::from_str(&val).map_err(|e| {
                BlackboxError::CorruptMcap(format!("invalid edge_case JSON metadata: {e}"))
            })?;
            return Ok(Some(tag));
        }
    }
    Ok(None)
}

fn read_slice<'a>(
    buf: &'a [u8],
    pos: &mut usize,
    len: usize,
    limit: usize,
) -> Result<&'a [u8], BlackboxError> {
    let end = pos
        .checked_add(len)
        .filter(|&e| e <= limit && e <= buf.len())
        .ok_or_else(|| BlackboxError::CorruptMcap("truncated MCAP record".to_string()))?;
    let slice = buf
        .get(*pos..end)
        .ok_or_else(|| BlackboxError::CorruptMcap("invalid slice bounds".to_string()))?;
    *pos = end;
    Ok(slice)
}

fn read_str(buf: &[u8], pos: &mut usize) -> Result<String, BlackboxError> {
    let len_bytes = read_slice(buf, pos, 4, buf.len())?;
    let str_len = u32::from_le_bytes(to_array_4(len_bytes)?) as usize;
    let bytes = read_slice(buf, pos, str_len, buf.len())?;
    std::str::from_utf8(bytes)
        .map(ToOwned::to_owned)
        .map_err(|_| BlackboxError::CorruptMcap("invalid UTF-8 string in MCAP record".to_string()))
}

fn to_array_2(bytes: &[u8]) -> Result<[u8; 2], BlackboxError> {
    bytes
        .try_into()
        .map_err(|_| BlackboxError::CorruptMcap("expected 2 bytes".to_string()))
}

fn to_array_4(bytes: &[u8]) -> Result<[u8; 4], BlackboxError> {
    bytes
        .try_into()
        .map_err(|_| BlackboxError::CorruptMcap("expected 4 bytes".to_string()))
}

fn to_array_8(bytes: &[u8]) -> Result<[u8; 8], BlackboxError> {
    bytes
        .try_into()
        .map_err(|_| BlackboxError::CorruptMcap("expected 8 bytes".to_string()))
}
