use rfl::mcap::{self, Record};
use rfl::msgdef::{self, TypeSet};
use rfl::observed::{self, Observed};
use rfl::{cdr, rules};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::fs::File;
use std::io::{BufReader, BufWriter, Write};
use std::path::Path;
use std::process::ExitCode;

const USAGE: &str = "\
rfl: finds what is misconfigured in a ROS 2 recording, without ROS installed

usage:
  rfl info  <recording> [--json]            topics, rates, publisher settings, transform frames
  rfl check <recording> [--json]            run the checks; exit code 1 if anything is found
  rfl dump  <recording> [--topic T] [--limit N]
                                            print decoded messages, one JSON object per line

<recording> is an .mcap file or a folder that holds .mcap files.
";

fn rate_hz(t: &observed::TopicObs) -> Option<f64> {
    t.median_period().filter(|p| *p > 0).map(|p| (1e9 / p as f64 * 10.0).round() / 10.0)
}

fn info_json(obs: &Observed) -> Value {
    let topics: Vec<Value> = obs
        .topics
        .iter()
        .map(|(name, t)| {
            json!({
                "topic": name,
                "types": t.types,
                "messages": t.count(),
                "rate_hz": rate_hz(t),
                "qos": t.qos.iter().map(|q| json!({"reliability": q.reliability, "durability": q.durability})).collect::<Vec<_>>(),
                "frame_ids": t.frame_ids,
            })
        })
        .collect();
    let mut transforms = Vec::new();
    for (ns, tree) in &obs.tf {
        for (child, parents) in tree {
            for (parent, edge) in parents {
                transforms.push(json!({
                    "namespace": ns, "parent": parent, "child": child,
                    "static": edge.is_static, "messages": edge.count,
                }));
            }
        }
    }
    let duration = match (obs.start_ns(), obs.end_ns()) {
        (Some(a), Some(b)) => Some(((b - a) as f64 / 1e6).round() / 1e3),
        _ => None,
    };
    json!({
        "files": obs.files,
        "profile": obs.profile,
        "library": obs.library,
        "messages": obs.message_count(),
        "duration_s": duration,
        "cut_off_files": obs.cut_off,
        "notes": obs.notes,
        "topics": topics,
        "transforms": transforms,
    })
}

fn print_info(obs: &Observed) {
    let info = info_json(obs);
    println!("files:     {}", obs.files.join(", "));
    println!("recorder:  {} ({})", obs.library, obs.profile);
    println!("messages:  {}", obs.message_count());
    if let Some(d) = info["duration_s"].as_f64() {
        println!("duration:  {d} s");
    }
    for f in &obs.cut_off {
        println!("note:      {f} ends early; it was read up to the cut");
    }
    for n in &obs.notes {
        println!("note:      {n}");
    }
    println!();
    let width = obs.topics.keys().map(|k| k.len()).max().unwrap_or(5).max(5);
    println!("{:width$}  {:>8}  {:>8}  {:28}  type", "topic", "messages", "rate Hz", "publisher settings");
    for (name, t) in &obs.topics {
        let rate = rate_hz(t).map(|r| r.to_string()).unwrap_or_else(|| "-".into());
        let qos: Vec<String> = t.qos.iter().map(|q| format!("{}/{}", q.reliability, q.durability)).collect();
        let types: Vec<&str> = t.types.iter().map(|s| s.as_str()).collect();
        println!(
            "{name:width$}  {:>8}  {rate:>8}  {:28}  {}",
            t.count(),
            if qos.is_empty() { "-".into() } else { qos.join(", ") },
            types.join(", ")
        );
    }
    if !obs.tf.is_empty() {
        println!("\ntransforms (parent -> child):");
        for (ns, tree) in &obs.tf {
            for (child, parents) in tree {
                for (parent, edge) in parents {
                    let kind = if edge.is_static { "static" } else { "moving" };
                    let prefix = if ns == "/" { String::new() } else { format!("[{ns}] ") };
                    println!("  {prefix}{parent} -> {child}  ({kind})");
                }
            }
        }
    }
}

fn run_check(obs: &Observed, as_json: bool) -> ExitCode {
    let findings = rules::check(obs);
    if as_json {
        let out = json!({
            "files": obs.files,
            "cut_off_files": obs.cut_off,
            "findings": findings.iter().map(|f| f.to_json()).collect::<Vec<_>>(),
        });
        println!("{}", serde_json::to_string_pretty(&out).unwrap());
    } else {
        for f in &obs.cut_off {
            println!("note: {f} ends early; it was read up to the cut");
        }
        if findings.is_empty() {
            println!("no findings");
        }
        for f in &findings {
            println!("{:7}  {:20}  {}: {}", f.severity.as_str(), f.code, f.subject, f.message);
        }
    }
    if findings.is_empty() {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    }
}

fn run_dump(path: &Path, topic: Option<&str>, limit: Option<u64>) -> Result<(), String> {
    let stdout = std::io::stdout();
    let mut out = BufWriter::new(stdout.lock());
    let mut left = limit.unwrap_or(u64::MAX);
    for file in observed::bag_files(path)? {
        let mut schemas: HashMap<u16, (String, Result<TypeSet, String>)> = HashMap::new();
        let mut chans: HashMap<u16, (String, u16)> = HashMap::new();
        let reader = BufReader::with_capacity(1 << 20, File::open(&file).map_err(|e| format!("{}: {e}", file.display()))?);
        mcap::scan(reader, &mut |rec| match rec {
            Record::Schema(s) => {
                let parsed = if s.encoding == "ros2msg" {
                    msgdef::parse_schema(&s.name, &String::from_utf8_lossy(&s.data))
                } else {
                    Err(format!("schema encoding '{}' is not supported yet", s.encoding))
                };
                schemas.insert(s.id, (s.name, parsed));
            }
            Record::Channel(c) => {
                chans.insert(c.id, (c.topic, c.schema_id));
            }
            Record::Message(m) => {
                let Some((name, schema_id)) = chans.get(&m.channel_id) else { return };
                if left == 0 || topic.is_some_and(|t| t != name) {
                    return;
                }
                left -= 1;
                let mut line = json!({
                    "topic": name,
                    "log_time": m.log_time,
                    "publish_time": m.publish_time,
                    "sequence": m.sequence,
                });
                match schemas.get(schema_id) {
                    Some((type_name, Ok(types))) => {
                        line["type"] = json!(type_name);
                        match cdr::decode(types, m.data) {
                            Ok(v) => line["msg"] = v,
                            Err(e) => line["error"] = json!(e),
                        }
                    }
                    Some((type_name, Err(e))) => {
                        line["type"] = json!(type_name);
                        line["error"] = json!(e);
                    }
                    None => line["error"] = json!("no message definition"),
                }
                // A closed pipe (for example `| head`) is not an error worth reporting.
                let _ = writeln!(out, "{line}");
            }
            Record::Header(_) => {}
        })
        .map_err(|e| format!("{}: {e}", file.display()))?;
    }
    Ok(())
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut positional = Vec::new();
    let mut as_json = false;
    let mut topic = None;
    let mut limit = None;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--json" => as_json = true,
            "--topic" => topic = it.next().cloned(),
            "--limit" => limit = it.next().and_then(|v| v.parse().ok()),
            "-h" | "--help" => {
                print!("{USAGE}");
                return ExitCode::SUCCESS;
            }
            _ => positional.push(a.as_str()),
        }
    }
    let [command, path] = positional.as_slice() else {
        eprint!("{USAGE}");
        return ExitCode::from(2);
    };
    let path = Path::new(path);
    let result = match *command {
        "dump" => run_dump(path, topic.as_deref(), limit).map(|_| ExitCode::SUCCESS),
        "info" => observed::observe(path).map(|obs| {
            if as_json {
                println!("{}", serde_json::to_string_pretty(&info_json(&obs)).unwrap());
            } else {
                print_info(&obs);
            }
            ExitCode::SUCCESS
        }),
        "check" => observed::observe(path).map(|obs| run_check(&obs, as_json)),
        other => Err(format!("unknown command '{other}'\n\n{USAGE}")),
    };
    match result {
        Ok(code) => code,
        Err(e) => {
            eprintln!("rfl: {e}");
            ExitCode::from(2)
        }
    }
}
