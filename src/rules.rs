//! The checks. Each one looks at what the recording shows and reports a
//! finding when a written rule is broken. Nothing here guesses.

use crate::observed::{Observed, TfTree, TopicObs};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};

const SEC: f64 = 1e9;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    Error,
    Warning,
}

impl Severity {
    pub fn as_str(self) -> &'static str {
        match self {
            Severity::Error => "error",
            Severity::Warning => "warning",
        }
    }
}

#[derive(Debug, Clone)]
pub struct Finding {
    pub severity: Severity,
    pub code: &'static str,
    /// The topic or frame the finding is about.
    pub subject: String,
    pub message: String,
    pub evidence: Value,
}

impl Finding {
    pub fn to_json(&self) -> Value {
        json!({
            "severity": self.severity.as_str(),
            "code": self.code,
            "subject": self.subject,
            "message": self.message,
            "evidence": self.evidence,
        })
    }
}

fn secs(ns: u64) -> f64 {
    (ns as f64 / SEC * 1000.0).round() / 1000.0
}

fn median(values: &[i64]) -> i64 {
    let mut v = values.to_vec();
    v.sort_unstable();
    v[v.len() / 2]
}

fn is_latched(t: &TopicObs) -> bool {
    t.qos.iter().any(|q| q.durability == "transient_local")
}

fn check_tf_tree(ns: &str, tree: &TfTree, out: &mut Vec<Finding>) {
    let label = |frame: &str| if ns == "/" { frame.to_string() } else { format!("{ns}tf: {frame}") };

    for (child, parents) in tree {
        if parents.len() > 1 {
            let names: Vec<&String> = parents.keys().collect();
            out.push(Finding {
                severity: Severity::Error,
                code: "TF_MULTIPLE_PARENTS",
                subject: label(child),
                message: format!("frame '{child}' is published under {} parents; a frame can have only one", parents.len()),
                evidence: json!({ "parents": names }),
            });
        }
    }

    // A loop: following parents from a frame leads back to that frame.
    let mut reported: BTreeSet<Vec<String>> = BTreeSet::new();
    for start in tree.keys() {
        let mut path = vec![start.clone()];
        let mut stack = vec![(start.clone(), tree[start].keys().cloned().collect::<Vec<_>>())];
        while let Some((_, parents)) = stack.last_mut() {
            let Some(next) = parents.pop() else {
                stack.pop();
                path.pop();
                continue;
            };
            if &next == start {
                let mut key = path.clone();
                key.sort();
                if reported.insert(key) {
                    out.push(Finding {
                        severity: Severity::Error,
                        code: "TF_LOOP",
                        subject: label(path.iter().min().unwrap()),
                        message: format!("frames form a loop: {} -> {start}", path.join(" -> ")),
                        evidence: json!({ "frames": path }),
                    });
                }
                continue;
            }
            if path.contains(&next) {
                continue;
            }
            if let Some(grand) = tree.get(&next) {
                path.push(next.clone());
                stack.push((next, grand.keys().cloned().collect()));
            }
        }
    }

    let roots: Vec<&String> = tree
        .values()
        .flat_map(|parents| parents.keys())
        .filter(|p| !tree.contains_key(*p))
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    if roots.len() > 1 {
        out.push(Finding {
            severity: Severity::Error,
            code: "TF_DISCONNECTED",
            subject: label(roots[0]),
            message: format!("the transform tree is in {} separate pieces, so frames in different pieces cannot be related", roots.len()),
            evidence: json!({ "roots": roots }),
        });
    }
}

fn check_frames(obs: &Observed, out: &mut Vec<Finding>) {
    let frames = obs.frames();
    let users: Vec<(&String, &TopicObs)> = obs
        .topics
        .iter()
        .filter(|(_, t)| !t.is_tf && t.frame_ids.keys().any(|f| !f.is_empty()))
        .collect();
    if frames.is_empty() {
        if !users.is_empty() {
            out.push(Finding {
                severity: Severity::Warning,
                code: "NO_TF_RECORDED",
                subject: "/tf".into(),
                message: format!("{} topics name a coordinate frame, but the recording has no transforms", users.len()),
                evidence: json!({ "topics": users.iter().map(|(n, _)| *n).collect::<Vec<_>>() }),
            });
        }
        return;
    }
    for (name, t) in users {
        for (frame, count) in &t.frame_ids {
            if !frame.is_empty() && !frames.contains(frame) {
                out.push(Finding {
                    severity: Severity::Error,
                    code: "FRAME_NOT_IN_TF",
                    subject: name.clone(),
                    message: format!("messages are in frame '{frame}', which no transform mentions"),
                    evidence: json!({ "frame_id": frame, "messages": count }),
                });
            }
        }
    }
}

fn check_flow(name: &str, t: &TopicObs, bag_start: u64, bag_end: u64, out: &mut Vec<Finding>) {
    if t.count() == 0 {
        out.push(Finding {
            severity: Severity::Error,
            code: "TOPIC_SILENT",
            subject: name.into(),
            message: "the topic exists but carried no messages during the recording".into(),
            evidence: json!({ "types": t.types }),
        });
        return;
    }
    let Some(period) = t.median_period().filter(|p| *p > 0) else { return };
    let rate = (SEC / period as f64 * 10.0).round() / 10.0;
    let last = *t.log_times.last().unwrap();

    let quiet = bag_end - last;
    if t.count() >= 10 && quiet > (10 * period).max(2_000_000_000) {
        out.push(Finding {
            severity: Severity::Error,
            code: "TOPIC_STOPPED",
            subject: name.into(),
            message: format!(
                "messages stop {} s into the recording, {} s before it ends",
                secs(last - bag_start),
                secs(quiet)
            ),
            evidence: json!({ "last_message_s": secs(last - bag_start), "quiet_s": secs(quiet), "usual_rate_hz": rate }),
        });
    }

    if t.count() >= 20 {
        let limit = (5 * period).max(200_000_000);
        let gaps: Vec<(u64, u64)> = t
            .log_times
            .windows(2)
            .filter(|w| w[1] - w[0] > limit)
            .map(|w| (w[0], w[1] - w[0]))
            .collect();
        if let Some((at, longest)) = gaps.iter().max_by_key(|g| g.1) {
            out.push(Finding {
                severity: Severity::Warning,
                code: "TOPIC_GAPS",
                subject: name.into(),
                message: format!(
                    "{} pause(s) in a {} Hz stream, the longest {} s",
                    gaps.len(),
                    rate,
                    secs(*longest)
                ),
                evidence: json!({ "pauses": gaps.len(), "longest_s": secs(*longest), "longest_at_s": secs(at - bag_start), "usual_rate_hz": rate }),
            });
        }
    }
}

fn check_clocks(obs: &Observed, out: &mut Vec<Finding>) {
    // Topics that are sent once and kept (maps, descriptions) carry old stamps
    // by design, so only steady streams are compared.
    let mut near = BTreeMap::new();
    let mut far = BTreeMap::new();
    for (name, t) in &obs.topics {
        if t.has_header && t.zero_stamps > 0 && t.stamp_offsets.is_empty() {
            out.push(Finding {
                severity: Severity::Warning,
                code: "STAMP_ZERO",
                subject: name.clone(),
                message: "every message has a time stamp of zero".into(),
                evidence: json!({ "messages": t.zero_stamps }),
            });
        }
        if t.stamp_offsets.len() < 10 || is_latched(t) {
            continue;
        }
        let offset = median(&t.stamp_offsets);
        let group = if offset.abs() < 5_000_000_000 { &mut near } else { &mut far };
        group.insert(name.clone(), (offset as f64 / SEC * 1000.0).round() / 1000.0);
    }
    if !near.is_empty() && !far.is_empty() {
        out.push(Finding {
            severity: Severity::Error,
            code: "CLOCK_MIXED",
            subject: far.keys().next().unwrap().clone(),
            message: format!(
                "{} topic(s) are stamped with a different clock than the other {}; often one side uses simulation time",
                far.len(),
                near.len()
            ),
            evidence: json!({ "recording_minus_stamp_s": far, "in_step_with_recording": near.keys().collect::<Vec<_>>() }),
        });
    }
}

/// Runs every check that needs only the recording.
pub fn check(obs: &Observed) -> Vec<Finding> {
    let mut out = Vec::new();

    for (ns, tree) in &obs.tf {
        check_tf_tree(ns, tree, &mut out);
    }
    check_frames(obs, &mut out);
    check_clocks(obs, &mut out);

    let bag_start = obs.start_ns().unwrap_or(0);
    let bag_end = obs.end_ns().unwrap_or(0);
    for (name, t) in &obs.topics {
        check_flow(name, t, bag_start, bag_end, &mut out);

        if t.types.len() > 1 {
            out.push(Finding {
                severity: Severity::Error,
                code: "TYPE_CONFLICT",
                subject: name.clone(),
                message: format!("the topic carries {} different message types", t.types.len()),
                evidence: json!({ "types": t.types }),
            });
        }
        let reliabilities: BTreeSet<&str> = t.qos.iter().map(|q| q.reliability.as_str()).collect();
        let durabilities: BTreeSet<&str> = t.qos.iter().map(|q| q.durability.as_str()).collect();
        if reliabilities.len() > 1 || durabilities.len() > 1 {
            out.push(Finding {
                severity: Severity::Warning,
                code: "QOS_MIXED_PUBLISHERS",
                subject: name.clone(),
                message: "publishers on this topic use different delivery settings".into(),
                evidence: json!({ "reliability": reliabilities, "durability": durabilities }),
            });
        }
        if let Some(e) = &t.decode_error {
            out.push(Finding {
                severity: Severity::Warning,
                code: "DECODE_FAILED",
                subject: name.clone(),
                message: format!("messages could not be read: {e}"),
                evidence: json!({ "types": t.types }),
            });
        }
    }

    out.sort_by(|a, b| (a.severity, a.code, &a.subject, &a.message).cmp(&(b.severity, b.code, &b.subject, &b.message)));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::observed::{Qos, TfEdge};

    fn tree(edges: &[(&str, &str)]) -> TfTree {
        let mut t = TfTree::new();
        for (parent, child) in edges {
            t.entry(child.to_string()).or_default().insert(parent.to_string(), TfEdge::default());
        }
        t
    }

    fn codes(tree: &TfTree) -> Vec<&'static str> {
        let mut out = Vec::new();
        check_tf_tree("/", tree, &mut out);
        out.iter().map(|f| f.code).collect()
    }

    #[test]
    fn a_plain_tree_is_fine() {
        assert!(codes(&tree(&[("map", "odom"), ("odom", "base"), ("base", "laser"), ("base", "camera")])).is_empty());
    }

    #[test]
    fn finds_two_parents() {
        assert_eq!(codes(&tree(&[("map", "odom"), ("odom", "base"), ("map", "base")])), ["TF_MULTIPLE_PARENTS"]);
    }

    #[test]
    fn finds_a_loop_once() {
        let c = codes(&tree(&[("a", "b"), ("b", "c"), ("c", "a")]));
        assert_eq!(c, ["TF_LOOP"]);
    }

    #[test]
    fn finds_separate_pieces() {
        assert_eq!(codes(&tree(&[("map", "odom"), ("base", "laser")])), ["TF_DISCONNECTED"]);
    }

    fn stream(start: u64, period: u64, n: u64) -> TopicObs {
        TopicObs { log_times: (0..n).map(|i| start + i * period).collect(), ..Default::default() }
    }

    fn flow_codes(t: &TopicObs, end: u64) -> Vec<&'static str> {
        let mut out = Vec::new();
        check_flow("/x", t, 0, end, &mut out);
        out.iter().map(|f| f.code).collect()
    }

    #[test]
    fn a_steady_stream_is_fine() {
        let t = stream(0, 100_000_000, 100);
        assert!(flow_codes(&t, 10_000_000_000).is_empty());
    }

    #[test]
    fn finds_a_silent_and_a_stopped_topic() {
        assert_eq!(flow_codes(&TopicObs::default(), 10_000_000_000), ["TOPIC_SILENT"]);
        let t = stream(0, 100_000_000, 50);
        assert_eq!(flow_codes(&t, 20_000_000_000), ["TOPIC_STOPPED"]);
    }

    #[test]
    fn finds_a_pause_in_the_middle() {
        let mut t = stream(0, 100_000_000, 50);
        t.log_times.extend(stream(8_000_000_000, 100_000_000, 50).log_times);
        assert_eq!(flow_codes(&t, 13_000_000_000), ["TOPIC_GAPS"]);
    }

    #[test]
    fn a_kept_topic_with_an_old_stamp_is_not_a_clock_fault() {
        let mut obs = Observed::default();
        let mut live = stream(1_000_000_000_000, 100_000_000, 20);
        live.has_header = true;
        live.stamp_offsets = vec![1_000_000; 20];
        let mut map = stream(1_000_000_000_000, 100_000_000, 20);
        map.has_header = true;
        map.stamp_offsets = vec![600_000_000_000; 20];
        map.qos.insert(Qos { reliability: "reliable".into(), durability: "transient_local".into() });
        obs.topics.insert("/scan".into(), live);
        obs.topics.insert("/map".into(), map);
        assert!(check(&obs).is_empty());
        obs.topics.get_mut("/map").unwrap().qos.clear();
        assert_eq!(check(&obs).iter().map(|f| f.code).collect::<Vec<_>>(), ["CLOCK_MIXED"]);
    }
}
