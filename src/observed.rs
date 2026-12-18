//! What a recording shows: which topics carried data, how often, with which
//! publisher settings, and which coordinate frames were announced.

use crate::cdr;
use crate::mcap::{self, McapError, Record};
use crate::msgdef::{self, TypeSet};
use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fs::File;
use std::io::BufReader;
use std::path::{Path, PathBuf};
use std::rc::Rc;
use yaml_rust2::{Yaml, YamlLoader};

/// Publisher settings the recorder saw on a topic.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct Qos {
    pub reliability: String,
    pub durability: String,
}

fn qos_name(y: &Yaml, by_number: &[&str]) -> String {
    match y {
        Yaml::String(s) => s.to_lowercase(),
        // Older recorders store the setting as a number.
        Yaml::Integer(i) => by_number.get(*i as usize).unwrap_or(&"unknown").to_string(),
        _ => "unknown".to_string(),
    }
}

/// Reads the `offered_qos_profiles` text a ROS 2 recorder attaches to a topic.
pub fn parse_qos(text: &str) -> Vec<Qos> {
    let Ok(docs) = YamlLoader::load_from_str(text) else { return Vec::new() };
    let Some(Yaml::Array(items)) = docs.into_iter().next() else { return Vec::new() };
    items
        .iter()
        .map(|p| Qos {
            reliability: qos_name(&p["reliability"], &["system_default", "reliable", "best_effort", "unknown", "best_available"]),
            durability: qos_name(&p["durability"], &["system_default", "transient_local", "volatile", "unknown", "best_available"]),
        })
        .collect()
}

#[derive(Debug, Default)]
pub struct TopicObs {
    pub types: BTreeSet<String>,
    pub qos: BTreeSet<Qos>,
    /// Time each message was recorded, in nanoseconds, sorted.
    pub log_times: Vec<u64>,
    /// True when the message type starts with a standard header.
    pub has_header: bool,
    pub frame_ids: BTreeMap<String, u64>,
    /// Recording time minus the message's own stamp, for stamps that are not zero.
    pub stamp_offsets: Vec<i64>,
    pub zero_stamps: u64,
    pub is_tf: bool,
    /// First reason a message on this topic could not be read.
    pub decode_error: Option<String>,
}

impl TopicObs {
    pub fn count(&self) -> u64 {
        self.log_times.len() as u64
    }

    /// Typical time between two messages, in nanoseconds.
    pub fn median_period(&self) -> Option<u64> {
        if self.log_times.len() < 2 {
            return None;
        }
        let mut gaps: Vec<u64> = self.log_times.windows(2).map(|w| w[1] - w[0]).collect();
        gaps.sort_unstable();
        Some(gaps[gaps.len() / 2])
    }
}

#[derive(Debug, Default, Clone)]
pub struct TfEdge {
    pub count: u64,
    pub is_static: bool,
}

/// One transform tree: for every child frame, the parents it was published under.
pub type TfTree = BTreeMap<String, BTreeMap<String, TfEdge>>;

#[derive(Debug, Default)]
pub struct Observed {
    pub files: Vec<String>,
    pub profile: String,
    pub library: String,
    pub topics: BTreeMap<String, TopicObs>,
    /// Transform trees, keyed by the namespace of their /tf topic ("/" for the usual one).
    pub tf: BTreeMap<String, TfTree>,
    /// Files that ended before their end-of-data record.
    pub cut_off: Vec<String>,
    pub notes: Vec<String>,
}

impl Observed {
    pub fn start_ns(&self) -> Option<u64> {
        self.topics.values().filter_map(|t| t.log_times.first().copied()).min()
    }
    pub fn end_ns(&self) -> Option<u64> {
        self.topics.values().filter_map(|t| t.log_times.last().copied()).max()
    }
    pub fn message_count(&self) -> u64 {
        self.topics.values().map(|t| t.count()).sum()
    }
    /// Every frame name that appears in any transform, without a leading slash.
    pub fn frames(&self) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        for tree in self.tf.values() {
            for (child, parents) in tree {
                out.insert(child.clone());
                out.extend(parents.keys().cloned());
            }
        }
        out
    }
}

pub fn clean_frame(name: &str) -> String {
    name.trim_start_matches('/').to_string()
}

struct Chan {
    topic: String,
    types: Option<Rc<TypeSet>>,
    has_header: bool,
    /// Some(namespace) when this is a transform topic.
    tf_ns: Option<String>,
    tf_static: bool,
    checked: bool,
}

fn tf_namespace(topic: &str) -> Option<(String, bool)> {
    if let Some(ns) = topic.strip_suffix("tf_static") {
        return ns.ends_with('/').then(|| (ns.to_string(), true));
    }
    let ns = topic.strip_suffix("tf")?;
    ns.ends_with('/').then(|| (ns.to_string(), false))
}

fn add_transforms(tree: &mut TfTree, msg: &serde_json::Value, is_static: bool) {
    let Some(list) = msg["transforms"].as_array() else { return };
    for t in list {
        let parent = clean_frame(t["header"]["frame_id"].as_str().unwrap_or(""));
        let child = clean_frame(t["child_frame_id"].as_str().unwrap_or(""));
        let edge = tree.entry(child).or_default().entry(parent).or_default();
        edge.count += 1;
        edge.is_static = is_static;
    }
}

/// Lists the MCAP files of a recording: the file itself, or every `.mcap` in a folder.
pub fn bag_files(path: &Path) -> Result<Vec<PathBuf>, String> {
    if !path.is_dir() {
        return Ok(vec![path.to_path_buf()]);
    }
    let mut files = Vec::new();
    let mut other = false;
    for entry in std::fs::read_dir(path).map_err(|e| format!("{}: {e}", path.display()))? {
        let p = entry.map_err(|e| e.to_string())?.path();
        match p.extension().and_then(|e| e.to_str()) {
            Some("mcap") => files.push(p),
            Some("db3") => other = true,
            _ => {}
        }
    }
    files.sort();
    if files.is_empty() {
        return Err(if other {
            format!("{}: only sqlite3 (.db3) recordings found, which are not supported yet", path.display())
        } else {
            format!("{}: no .mcap files found", path.display())
        });
    }
    Ok(files)
}

fn observe_file(path: &Path, obs: &mut Observed) -> Result<(), McapError> {
    let mut schemas: HashMap<u16, (String, Result<Rc<TypeSet>, String>)> = HashMap::new();
    let mut chans: HashMap<u16, Chan> = HashMap::new();
    let name = path.display().to_string();
    let reader = BufReader::with_capacity(1 << 20, File::open(path)?);

    let res = mcap::scan(reader, &mut |rec| match rec {
        Record::Header(h) => {
            obs.profile = h.profile;
            obs.library = h.library;
        }
        Record::Schema(s) => {
            let types = if s.encoding == "ros2msg" {
                msgdef::parse_schema(&s.name, &String::from_utf8_lossy(&s.data)).map(Rc::new)
            } else {
                Err(format!("schema encoding '{}' is not supported yet", s.encoding))
            };
            schemas.insert(s.id, (s.name, types));
        }
        Record::Channel(c) => {
            let topic = obs.topics.entry(c.topic.clone()).or_default();
            let mut types = None;
            match schemas.get(&c.schema_id) {
                Some((type_name, parsed)) => {
                    topic.types.insert(type_name.clone());
                    match parsed {
                        Ok(t) if c.message_encoding == "cdr" => types = Some(t.clone()),
                        Ok(_) => {
                            topic.decode_error.get_or_insert(format!("message encoding '{}' is not supported", c.message_encoding));
                        }
                        Err(e) => {
                            topic.decode_error.get_or_insert(e.clone());
                        }
                    }
                }
                None => {
                    topic.decode_error.get_or_insert("the topic has no message definition in the file".into());
                }
            }
            for (k, v) in &c.metadata {
                if k == "offered_qos_profiles" {
                    topic.qos.extend(parse_qos(v));
                }
            }
            let has_header = types.as_ref().is_some_and(|t| t.has_leading_header());
            let tf = types
                .as_ref()
                .filter(|t| t.root == "tf2_msgs/TFMessage")
                .and_then(|_| tf_namespace(&c.topic));
            topic.has_header |= has_header;
            topic.is_tf |= tf.is_some();
            chans.insert(
                c.id,
                Chan {
                    topic: c.topic,
                    types,
                    has_header,
                    tf_static: tf.as_ref().is_some_and(|t| t.1),
                    tf_ns: tf.map(|t| t.0),
                    checked: false,
                },
            );
        }
        Record::Message(m) => {
            let Some(ch) = chans.get_mut(&m.channel_id) else {
                let note = format!("{name}: message on channel {} that was never declared", m.channel_id);
                if !obs.notes.contains(&note) {
                    obs.notes.push(note);
                }
                return;
            };
            let topic = obs.topics.get_mut(&ch.topic).unwrap();
            topic.log_times.push(m.log_time);
            let Some(types) = &ch.types else { return };
            if ch.has_header {
                match cdr::peek_header(m.data) {
                    Ok(h) => {
                        *topic.frame_ids.entry(clean_frame(&h.frame_id)).or_default() += 1;
                        if h.sec == 0 && h.nanosec == 0 {
                            topic.zero_stamps += 1;
                        } else {
                            let stamp = h.sec as i64 * 1_000_000_000 + h.nanosec as i64;
                            topic.stamp_offsets.push(m.log_time as i64 - stamp);
                        }
                    }
                    Err(e) => {
                        topic.decode_error.get_or_insert(e);
                    }
                }
            }
            // Transform messages are always read in full. Of every other
            // topic only the first message is, to prove it can be decoded.
            if ch.tf_ns.is_some() || !ch.checked {
                ch.checked = true;
                match cdr::decode(types, m.data) {
                    Ok(v) => {
                        if let Some(ns) = &ch.tf_ns {
                            add_transforms(obs.tf.entry(ns.clone()).or_default(), &v, ch.tf_static);
                        }
                    }
                    Err(e) => {
                        topic.decode_error.get_or_insert(e);
                    }
                }
            }
        }
    })?;

    if !res.complete {
        obs.cut_off.push(name.clone());
    }
    obs.files.push(name);
    Ok(())
}

/// Reads a recording (one file, or a folder of files) into an `Observed`.
pub fn observe(path: &Path) -> Result<Observed, String> {
    let mut obs = Observed::default();
    for file in bag_files(path)? {
        observe_file(&file, &mut obs).map_err(|e| format!("{}: {e}", file.display()))?;
    }
    for t in obs.topics.values_mut() {
        t.log_times.sort_unstable();
    }
    Ok(obs)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reads_qos_written_as_words_or_as_numbers() {
        let words = "- history: keep_last\n  depth: 5\n  reliability: best_effort\n  durability: volatile\n";
        assert_eq!(parse_qos(words), vec![Qos { reliability: "best_effort".into(), durability: "volatile".into() }]);
        let numbers = "- history: 3\n  depth: 0\n  reliability: 1\n  durability: 1\n";
        assert_eq!(parse_qos(numbers), vec![Qos { reliability: "reliable".into(), durability: "transient_local".into() }]);
        assert!(parse_qos("").is_empty());
    }

    #[test]
    fn recognises_transform_topics_with_and_without_namespace() {
        assert_eq!(tf_namespace("/tf"), Some(("/".into(), false)));
        assert_eq!(tf_namespace("/tf_static"), Some(("/".into(), true)));
        assert_eq!(tf_namespace("/robot1/tf"), Some(("/robot1/".into(), false)));
        assert_eq!(tf_namespace("/wtf"), None);
        assert_eq!(tf_namespace("/scan"), None);
    }
}
