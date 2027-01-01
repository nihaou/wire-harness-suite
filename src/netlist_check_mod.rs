//! 넷리스트와 3D 배선 대조표(`compare-netlist`).
//! 넷리스트의 전선마다 저장된 하네스의 심선을 하나씩 짝지어 누락·차이·중복을 찾고 CSV와 인쇄용 HTML로 냅니다.
//! 도면과 저장된 기록은 바꾸지 않습니다.

use std::collections::{BTreeMap, HashMap, HashSet};
use serde::Deserialize;
use serde_json::{json, Map, Value};

use crate::bom_mod::{csv_escape, sanitize_file_prefix};
use crate::branch_sleeve_mod::load_connector_ports;
use crate::formboard_mod::{load_stored_netlist, netlist_warnings, parse_netlist_json, read_netlist_source, xml_escape};
use crate::harness_mod::{
    dist3, harness_display_label, invalid_input, is_preview_mode, load_harness_records, log_msg, parse_vec3, run_cmd,
    sanitize_dialog_text,
};
use crate::host::{self, Level, PluginError};
use crate::specs::find_wire_resolved;
use crate::strip_engine::resolve_wire_color;

const OK: &str = "일치";
const CAUTION: &str = "주의";
const LINK_ONLY: &str = "연결만 확인";
const DIFF: &str = "차이";
const MISSING: &str = "누락";
const DUPLICATE: &str = "중복 배선";
const EXTRA: &str = "넷리스트에 없음";
/// 표시 순서이자 심각한 순서
const STATUSES: [&str; 7] = [MISSING, DIFF, DUPLICATE, EXTRA, CAUTION, LINK_ONLY, OK];

/// 케이블 끝과 포트가 이보다 멀면 커넥터가 움직였거나 경로가 어긋난 것으로 봅니다.
const PORT_GAP_MM: f64 = 5.0;

#[derive(Debug, Deserialize)]
struct CompareParams {
    #[serde(default = "default_source")]
    source_mode: String,
    #[serde(default)]
    netlist_text: String,
    #[serde(default)]
    csv_filename: String,
    #[serde(default = "default_tolerance")]
    length_tolerance_pct: f64,
    #[serde(default = "default_output")]
    output_mode: String,
    #[serde(default = "default_prefix")]
    file_prefix: String,
    #[serde(default = "default_true")]
    excel_utf8_bom: bool,
}

fn default_source() -> String { "stored".to_string() }
fn default_tolerance() -> f64 { 10.0 }
fn default_output() -> String { "write_all".to_string() }
fn default_prefix() -> String { "netlist_check".to_string() }
fn default_true() -> bool { true }

fn text<'a>(v: &'a Value, key: &str) -> &'a str {
    v.get(key).and_then(|x| x.as_str()).unwrap_or("").trim()
}

fn same(a: &str, b: &str) -> bool {
    a.trim().eq_ignore_ascii_case(b.trim())
}

fn color_tag(raw: &str) -> String {
    resolve_wire_color(raw).map(|c| c.0).unwrap_or_else(|| raw.trim().to_string())
}

fn spec_id(raw: &str) -> String {
    find_wire_resolved(raw).map(|w| w.id).unwrap_or_else(|| raw.trim().to_lowercase())
}

/// 넷리스트와 비교할 3D 심선 하나
struct Core {
    /// `Harness` 목록에서의 위치
    harness: usize,
    wire_id: String,
    from_pin: String,
    to_pin: String,
    signal: String,
    color: String,
    used: bool,
}

struct Harness {
    id: String,
    label: String,
    parent: Option<String>,
    /// 분기 하네스는 메인의 양 끝 가운데 어느 쪽과도 이어질 수 있어 후보가 여럿입니다.
    from: Vec<String>,
    to: Vec<String>,
    /// 외경을 직접 입력한 하네스는 규격을 알 수 없어 None
    spec: Option<String>,
    spec_label: String,
    /// (실측 길이, 절단 길이). 분기는 메인 구간 길이가 빠지므로 비교하지 않습니다.
    lengths: Option<(f64, f64)>,
    /// 길이 외에 형상에서 찾은 확인 사항
    notes: Vec<String>,
}

#[derive(Default)]
struct Row {
    status: &'static str,
    wire_id: String,
    signal: String,
    net_route: String,
    net_spec: String,
    net_color: String,
    harness: String,
    route_3d: String,
    spec_3d: String,
    color_3d: String,
    length_hint: Option<f64>,
    measured: Option<f64>,
    cut: Option<f64>,
    detail: String,
}

fn endpoint(port: &str, pin: &str) -> String {
    match (port.is_empty(), pin.is_empty()) {
        (true, _) => "-".to_string(),
        (false, true) => port.to_string(),
        (false, false) => format!("{port}-{pin}"),
    }
}

/// `J1 (표시 이름)`처럼 저장된 포트 이름을 등록된 포트 ID로 맞춥니다.
fn port_name(raw: &str, ports: &Map<String, Value>) -> String {
    let base = raw.split(' ').next().unwrap_or(raw);
    if !ports.contains_key(raw) && ports.contains_key(base) { base.to_string() } else { raw.to_string() }
}

fn harness_ends(id: &str, map: &Map<String, Value>, ports: &Map<String, Value>, depth: usize) -> (Vec<String>, Vec<String>) {
    let Some(rec) = map.get(id).filter(|_| depth < 16) else {
        return (Vec::new(), Vec::new());
    };
    let own = |key: &str| {
        let name = port_name(text(rec, key), ports);
        if name.is_empty() || matches!(name.as_str(), "END_A" | "END_B" | "-") { Vec::new() } else { vec![name] }
    };
    let parent = text(rec, "parent_harness_id");
    if parent.is_empty() || !map.contains_key(parent) {
        return (own("from_port"), own("to_port"));
    }
    let (mut p_from, p_to) = harness_ends(parent, map, ports, depth + 1);
    let from = match text(rec, "attach_mode") {
        "end_continue" => p_from,
        "start_continue" => p_to,
        _ => {
            p_from.extend(p_to);
            p_from
        }
    };
    (from, own("to_port"))
}

/// 케이블 끝이 연결된 포트에서 떨어져 있으면 알려 줍니다.
fn port_gap_notes(rec: &Value, ports: &Map<String, Value>) -> Vec<String> {
    let points = ["spline_points", "raw_guide_waypoints"].iter().find_map(|k| rec.get(*k).and_then(|v| v.as_array()));
    let Some(points) = points.filter(|p| p.len() >= 2) else { return Vec::new() };
    let mut out = Vec::new();
    for (key, offset, pt) in [
        ("from_port", "start_term_offset_mm", points.first()),
        ("to_port", "end_term_offset_mm", points.last()),
    ] {
        let name = port_name(text(rec, key), ports);
        let port = ports.get(&name).and_then(|p| p.get("cable_port")).and_then(|c| c.get("xyz_mm")).and_then(parse_vec3);
        let (Some(port), Some(end)) = (port, pt.and_then(parse_vec3)) else { continue };
        let allowed = PORT_GAP_MM + rec.get(offset).and_then(|v| v.as_f64()).unwrap_or(0.0).abs();
        let gap = dist3(port, end);
        if gap > allowed {
            out.push(format!("케이블 끝이 {name} 포트에서 {gap:.0}mm 떨어짐"));
        }
    }
    out
}

/// 저장된 하네스를 심선 단위로 펼칩니다. `bodies`가 있으면 3D 형상이 남아 있는지도 확인합니다.
fn collect_cores(
    map: &Map<String, Value>,
    ports: &Map<String, Value>,
    bodies: Option<&HashSet<String>>,
) -> (Vec<Harness>, Vec<Core>) {
    let mut ids: Vec<&String> = map.keys().collect();
    ids.sort();
    let (mut harnesses, mut cores) = (Vec::new(), Vec::new());
    for id in ids {
        let rec = &map[id];
        // 다중 배선을 합친 외피는 원본 하네스가 남아 있는 동안 같은 전선을 두 번 세게 되므로 뺍니다.
        let merged = rec.get("merged_from").and_then(|v| v.as_array());
        if merged.is_some_and(|m| m.iter().filter_map(|s| s.as_str()).any(|s| map.contains_key(s))) {
            continue;
        }
        let (from, to) = harness_ends(id, map, ports, 0);
        let spec_key = crate::specs::record_wire_spec_key(rec, "");
        let custom = text(rec, "sizing_mode") == "custom" || spec_key.is_empty();
        let resolved = find_wire_resolved(spec_key);
        let parent = Some(text(rec, "parent_harness_id")).filter(|p| !p.is_empty()).map(String::from);
        let num = |key: &str| rec.get(key).and_then(|v| v.as_f64()).filter(|v| *v > 0.0);
        let mut notes = port_gap_notes(rec, ports);
        if let Some(bodies) = bodies {
            let mut names = rec.get("all_bodies").and_then(|v| v.as_array()).into_iter().flatten().chain(rec.get("body"));
            if !names.any(|n| n.as_str().is_some_and(|n| bodies.contains(n))) {
                notes.push("3D 형상이 없고 기록만 남아 있음".to_string());
            }
        }
        let harness = harnesses.len();
        harnesses.push(Harness {
            id: id.clone(),
            label: harness_display_label(id, rec),
            from,
            to,
            spec: (!custom).then(|| spec_id(spec_key)),
            spec_label: if custom {
                format!("Ø{:.1}mm 직접 입력", num("bundle_od_mm").unwrap_or(0.0))
            } else {
                resolved.map(|w| w.label).unwrap_or_else(|| spec_key.to_string())
            },
            lengths: num("measured_length_mm").filter(|_| parent.is_none()).map(|m| {
                let slack = rec.get("end_slack_mm").and_then(|v| v.as_f64()).unwrap_or(50.0);
                (m, num("estimated_cut_length_mm").unwrap_or(m + 2.0 * slack))
            }),
            parent,
            notes,
        });
        let count = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).clamp(1, 1000) as usize;
        let assigned = rec.get("core_assignments").and_then(|v| v.as_array());
        for ci in 0..count {
            let a = assigned.and_then(|a| a.get(ci)).unwrap_or(&Value::Null);
            cores.push(Core {
                harness,
                wire_id: text(a, "wire_id").to_string(),
                from_pin: text(a, "from_pin").to_string(),
                to_pin: text(a, "to_pin").to_string(),
                signal: text(a, "signal").to_string(),
                color: text(a, "color_tag").to_string(),
                used: false,
            });
        }
    }
    (harnesses, cores)
}

fn has(list: &[String], port: &str) -> bool {
    list.iter().any(|p| same(p, port))
}

/// 전선과 하네스의 방향. 배선한 방향이 넷리스트와 반대여도 같은 연결입니다. 포트가 다르면 None.
fn reversed(w: &Value, h: &Harness) -> Option<bool> {
    let (f, t) = (text(w, "from_port"), text(w, "to_port"));
    if has(&h.from, f) && has(&h.to, t) {
        Some(false)
    } else if has(&h.from, t) && has(&h.to, f) {
        Some(true)
    } else {
        None
    }
}

/// 분기는 메인의 양 끝이 모두 후보이므로, 이 전선이 쓰는 포트가 있으면 그것을 보여 줍니다.
fn shown_port(list: &[String], prefer: &str) -> String {
    list.iter().find(|p| same(p, prefer)).cloned().unwrap_or_else(|| list.join("/"))
}

fn route_3d(w: Option<&Value>, h: &Harness, c: &Core) -> String {
    let (f, t) = w.map(|w| (text(w, "from_port"), text(w, "to_port"))).unwrap_or(("", ""));
    let swap = w.and_then(|w| reversed(w, h)).unwrap_or(false);
    let (a, b) = if swap { (&h.to, &h.from) } else { (&h.from, &h.to) };
    let (pa, pb) = if swap { (&c.to_pin, &c.from_pin) } else { (&c.from_pin, &c.to_pin) };
    format!("{} → {}", endpoint(&shown_port(a, f), pa), endpoint(&shown_port(b, t), pb))
}

fn spec_diff(w: &Value, h: &Harness) -> Option<String> {
    let spec = h.spec.as_ref()?;
    (!same(spec, &spec_id(text(w, "wire_spec")))).then(|| format!("규격이 다름: 3D는 {}", h.spec_label))
}

/// 전선 번호가 기록된 심선과 넷리스트의 차이. 넷리스트에서 비워 둔 항목은 비교하지 않습니다.
fn differences(w: &Value, h: &Harness, c: &Core) -> Vec<String> {
    let mut out = Vec::new();
    match reversed(w, h) {
        None => out.push("연결 포트가 다름".to_string()),
        Some(swap) => {
            let (pf, pt) = if swap { (&c.to_pin, &c.from_pin) } else { (&c.from_pin, &c.to_pin) };
            for (port, want, got) in [
                (text(w, "from_port"), text(w, "from_pin"), pf),
                (text(w, "to_port"), text(w, "to_pin"), pt),
            ] {
                if !want.is_empty() && !same(want, got) {
                    out.push(format!("{port} 핀이 다름: 3D는 {}", if got.is_empty() { "없음" } else { got.as_str() }));
                }
            }
        }
    }
    out.extend(spec_diff(w, h));
    let color = text(w, "color");
    if !color.is_empty() && !same(&color_tag(color), &color_tag(&c.color)) {
        out.push(format!("색이 다름: 3D는 {}", if c.color.is_empty() { "없음" } else { c.color.as_str() }));
    }
    if !text(w, "signal").is_empty() && !same(text(w, "signal"), &c.signal) {
        out.push(format!("신호가 다름: 3D는 {}", if c.signal.is_empty() { "없음" } else { c.signal.as_str() }));
    }
    out
}

fn compare(
    wires: &[Value],
    map: &Map<String, Value>,
    ports: &Map<String, Value>,
    bodies: Option<&HashSet<String>>,
    tolerance_pct: f64,
) -> Vec<Row> {
    let (harnesses, mut cores) = collect_cores(map, ports, bodies);
    // 전선마다 (심선, 차이). 확실한 짝부터 정해서 중복된 전선 번호가 서로의 짝을 빼앗지 않게 합니다.
    let mut matched: Vec<Option<(usize, Vec<String>)>> = wires.iter().map(|_| None).collect();

    // 1) 전선 번호가 같은 심선: 차이가 없는 짝 먼저, 다음은 차이가 가장 적은 짝
    for exact in [true, false] {
        for (wi, w) in wires.iter().enumerate() {
            if matched[wi].is_some() || text(w, "wire_id").is_empty() {
                continue;
            }
            let best = cores
                .iter()
                .enumerate()
                .filter(|(_, c)| !c.used && same(&c.wire_id, text(w, "wire_id")))
                .map(|(ci, c)| (ci, differences(w, &harnesses[c.harness], c)))
                .min_by_key(|(_, d)| d.len());
            if let Some((ci, diffs)) = best.filter(|(_, d)| !exact || d.is_empty()) {
                cores[ci].used = true;
                matched[wi] = Some((ci, diffs));
            }
        }
    }
    // 2) 포트와 양쪽 핀이 같은데 전선 번호만 바뀐 심선
    for (wi, w) in wires.iter().enumerate() {
        if matched[wi].is_some() || text(w, "from_pin").is_empty() || text(w, "to_pin").is_empty() {
            continue;
        }
        let found = cores.iter().position(|c| {
            let h = &harnesses[c.harness];
            let pins = match reversed(w, h) {
                Some(false) => (&c.from_pin, &c.to_pin),
                Some(true) => (&c.to_pin, &c.from_pin),
                None => return false,
            };
            !c.used && !c.wire_id.is_empty() && same(pins.0, text(w, "from_pin")) && same(pins.1, text(w, "to_pin"))
        });
        if let Some(ci) = found {
            let mut diffs = vec![format!("전선 번호가 다름: 3D는 {}", cores[ci].wire_id)];
            diffs.extend(differences(w, &harnesses[cores[ci].harness], &cores[ci]));
            cores[ci].used = true;
            matched[wi] = Some((ci, diffs));
        }
    }
    // 3) 전선 번호 기록이 없는 하네스(직접 그렸거나 이전 버전에서 배선): 포트와 규격으로 심선 수만큼 짝짓기
    for same_spec in [true, false] {
        for (wi, w) in wires.iter().enumerate() {
            if matched[wi].is_some() {
                continue;
            }
            let found = cores.iter().position(|c| {
                let h = &harnesses[c.harness];
                !c.used && c.wire_id.is_empty() && reversed(w, h).is_some() && (!same_spec || spec_diff(w, h).is_none())
            });
            if let Some(ci) = found {
                cores[ci].used = true;
                matched[wi] = Some((ci, spec_diff(w, &harnesses[cores[ci].harness]).into_iter().collect()));
            }
        }
    }

    let mut rows = Vec::new();
    for (w, m) in wires.iter().zip(&matched) {
        let mut row = Row {
            status: MISSING,
            wire_id: text(w, "wire_id").to_string(),
            signal: text(w, "signal").to_string(),
            net_route: format!(
                "{} → {}",
                endpoint(text(w, "from_port"), text(w, "from_pin")),
                endpoint(text(w, "to_port"), text(w, "to_pin"))
            ),
            net_spec: find_wire_resolved(text(w, "wire_spec")).map(|s| s.label).unwrap_or_else(|| text(w, "wire_spec").to_string()),
            net_color: color_tag(text(w, "color")),
            length_hint: w.get("length_hint_mm").and_then(|v| v.as_f64()).filter(|v| *v > 0.0),
            ..Row::default()
        };
        let Some((ci, diffs)) = m else {
            let absent: Vec<&str> =
                [text(w, "from_port"), text(w, "to_port")].into_iter().filter(|p| !ports.contains_key(*p)).collect();
            row.detail = if !absent.is_empty() {
                format!("3D 배선 없음. 등록되지 않은 포트: {}", absent.join(", "))
            } else if find_wire_resolved(text(w, "wire_spec")).is_none() {
                "3D 배선 없음. 등록되지 않은 규격".to_string()
            } else {
                "3D 배선 없음".to_string()
            };
            rows.push(row);
            continue;
        };
        let core = &cores[*ci];
        let h = &harnesses[core.harness];
        let mut details = diffs.clone();
        let mut notes = h.notes.clone();
        if let (Some(hint), Some((measured, cut))) = (row.length_hint, h.lengths) {
            let tol = tolerance_pct / 100.0;
            if tol > 0.0 && cut < hint * (1.0 - tol) {
                notes.push(format!("절단 길이가 넷리스트보다 {:.0}mm 짧음", hint - cut));
            } else if tol > 0.0 && measured > hint * (1.0 + tol) {
                notes.push(format!("경로가 넷리스트보다 {:.0}mm 긺", measured - hint));
            }
        }
        row.status = if !diffs.is_empty() {
            DIFF
        } else if !notes.is_empty() {
            CAUTION
        } else if core.wire_id.is_empty() {
            LINK_ONLY
        } else {
            OK
        };
        details.extend(notes);
        if core.wire_id.is_empty() {
            details.push(if h.spec.is_some() {
                "3D에 전선 번호·핀·색 기록이 없음".to_string()
            } else {
                "3D에 전선 번호·핀·색·규격 기록이 없음".to_string()
            });
        }
        row.harness = h.label.clone();
        row.route_3d = route_3d(Some(w), h, core);
        row.spec_3d = h.spec_label.clone();
        row.color_3d = core.color.clone();
        (row.measured, row.cut) = h.lengths.unzip();
        row.detail = details.join("; ");
        rows.push(row);
    }

    // 4) 짝이 없는 3D 심선
    let used_in = |id: &str| cores.iter().filter(|c| c.used && harnesses[c.harness].id == id).count();
    for (hi, h) in harnesses.iter().enumerate() {
        let base = |status: &'static str| Row {
            status,
            harness: h.label.clone(),
            spec_3d: h.spec_label.clone(),
            measured: h.lengths.map(|l| l.0),
            cut: h.lengths.map(|l| l.1),
            ..Row::default()
        };
        let left: Vec<&Core> = cores.iter().filter(|c| c.harness == hi && !c.used).collect();
        for c in left.iter().filter(|c| !c.wire_id.is_empty()) {
            let listed = wires.iter().any(|w| same(text(w, "wire_id"), &c.wire_id));
            rows.push(Row {
                wire_id: c.wire_id.clone(),
                signal: c.signal.clone(),
                route_3d: route_3d(None, h, c),
                color_3d: c.color.clone(),
                detail: if listed {
                    "같은 전선 번호가 3D에 두 번 이상 배선됨".to_string()
                } else {
                    "넷리스트에서 빠졌거나 지워진 전선".to_string()
                },
                ..base(if listed { DUPLICATE } else { EXTRA })
            });
        }
        // 메인 하네스의 심선은 분기로 이어져 나가므로 분기에서 짝지은 수만큼 뺍니다.
        let through: usize = harnesses
            .iter()
            .filter(|o| descends_from(o, &h.id, &harnesses))
            .map(|o| used_in(&o.id))
            .sum();
        let unnamed: Vec<&&Core> = left.iter().filter(|c| c.wire_id.is_empty()).collect();
        let extra = unnamed.len().saturating_sub(through);
        if extra > 0 {
            let no_port = h.from.is_empty() || h.to.is_empty();
            rows.push(Row {
                route_3d: route_3d(None, h, unnamed[0]),
                detail: format!("{extra}심{}", if no_port { ", 양 끝이 포트에 연결되지 않음" } else { "가 넷리스트보다 많음" }),
                ..base(EXTRA)
            });
        }
    }
    rows
}

fn descends_from(h: &Harness, ancestor: &str, all: &[Harness]) -> bool {
    let mut parent = h.parent.as_deref();
    for _ in 0..16 {
        match parent {
            Some(p) if p == ancestor => return true,
            Some(p) => parent = all.iter().find(|o| o.id == p).and_then(|o| o.parent.as_deref()),
            None => return false,
        }
    }
    false
}

fn count_by_status(rows: &[Row]) -> BTreeMap<&'static str, usize> {
    let mut counts: BTreeMap<&'static str, usize> = STATUSES.iter().map(|s| (*s, 0)).collect();
    for r in rows {
        *counts.entry(r.status).or_default() += 1;
    }
    counts
}

fn summary_text(wire_count: usize, rows: &[Row]) -> String {
    let counts = count_by_status(rows);
    let parts: Vec<String> =
        STATUSES.iter().rev().filter(|s| counts[*s] > 0).map(|s| format!("{s} {}", counts[s])).collect();
    format!("넷리스트 전선 {wire_count}개: {}", parts.join(", "))
}

fn mm(v: Option<f64>) -> String {
    v.map(|v| format!("{v:.0}")).unwrap_or_default()
}

fn render_csv(rows: &[Row]) -> String {
    let mut out = String::from(
        "판정,전선번호,신호,넷리스트 연결,3D 연결,넷리스트 규격,3D 규격,넷리스트 색,3D 색,하네스,넷리스트 길이(mm),3D 실측(mm),3D 절단(mm),내용\r\n",
    );
    for r in rows {
        let cells = [
            r.status, &r.wire_id, &r.signal, &r.net_route, &r.route_3d, &r.net_spec, &r.spec_3d, &r.net_color,
            &r.color_3d, &r.harness, &mm(r.length_hint), &mm(r.measured), &mm(r.cut), &r.detail,
        ];
        out.push_str(&cells.iter().map(|c| csv_escape(c)).collect::<Vec<_>>().join(","));
        out.push_str("\r\n");
    }
    out
}

fn render_html(wire_count: usize, rows: &[Row], warnings: &[String], body_note: &str) -> String {
    let class = |s: &str| match s {
        MISSING | DIFF | DUPLICATE | EXTRA => "bad",
        CAUTION => "warn",
        LINK_ONLY => "info",
        _ => "ok",
    };
    let counts = count_by_status(rows);
    let tiles: String = STATUSES
        .iter()
        .map(|s| format!("<li class=\"{}\"><b>{}</b> {s}</li>", if counts[s] > 0 { class(s) } else { "none" }, counts[s]))
        .collect();
    let mut ordered: Vec<&Row> = rows.iter().collect();
    ordered.sort_by_key(|r| STATUSES.iter().position(|s| *s == r.status));
    // 넷리스트와 3D 값을 한 칸에 위아래로 두고, 다를 때만 둘 다 보여 줍니다.
    let pair = |net: &str, real: &str| {
        let (net, real) = (xml_escape(net), xml_escape(real));
        match (net.is_empty(), real.is_empty()) {
            (true, true) => "-".to_string(),
            (false, true) => net,
            (true, false) => format!("<i>3D</i> {real}"),
            _ if same(&net, &real) => net,
            _ => format!("{net}<br><i>3D</i> {real}"),
        }
    };
    let dash = |s: &str| if s.is_empty() { "-".to_string() } else { xml_escape(s) };
    let body: String = ordered
        .iter()
        .map(|r| {
            format!(
                "<tr class=\"{}\"><td class=\"st\">{}</td><td><b>{}</b></td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td>{}</td></tr>\n",
                class(r.status),
                r.status,
                dash(&r.wire_id),
                dash(&r.signal),
                pair(&r.net_route, &r.route_3d),
                pair(&r.net_spec, &r.spec_3d),
                pair(&r.net_color, &r.color_3d),
                dash(&r.harness),
                dash(&mm(r.length_hint)),
                dash(&mm(r.measured)),
                dash(&mm(r.cut)),
                xml_escape(&r.detail),
            )
        })
        .collect();
    let mut notes: Vec<String> = warnings.iter().map(|w| format!("넷리스트 {w}")).collect();
    if !body_note.is_empty() {
        notes.insert(0, body_note.to_string());
    }
    let notes = if notes.is_empty() {
        String::new()
    } else {
        format!("<ul class=\"notes\">{}</ul>", notes.iter().map(|n| format!("<li>{}</li>", xml_escape(n))).collect::<String>())
    };
    format!(
        r#"<!DOCTYPE html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>넷리스트와 3D 배선 대조표</title>
<style>
@page {{ size: A4 landscape; margin: 10mm; }}
body {{ font: 13px/1.45 "Malgun Gothic", "Apple SD Gothic Neo", sans-serif; color: #1c2430; background: #fff; margin: 20px; }}
h1 {{ font-size: 20px; margin: 0 0 4px; }}
p {{ margin: 0 0 12px; }}
.sum {{ list-style: none; display: flex; flex-wrap: wrap; gap: 6px 18px; padding: 0; margin: 0 0 12px; }}
.sum b {{ font-size: 18px; }}
.sum .none {{ color: #6b7480; }}
.sum .bad {{ color: #b3261e; }} .sum .warn {{ color: #8a5300; }} .sum .info {{ color: #1f5f99; }} .sum .ok {{ color: #1f6b35; }}
.notes {{ margin: 0 0 12px; padding-left: 18px; color: #8a5300; }}
.wrap {{ overflow-x: auto; }}
table {{ border-collapse: collapse; width: 100%; }}
th, td {{ border: 1px solid #cdd3da; padding: 4px 7px; text-align: left; vertical-align: top; }}
th {{ background: #eef1f4; white-space: nowrap; }}
.n {{ text-align: right; font-variant-numeric: tabular-nums; }}
.st {{ font-weight: bold; white-space: nowrap; }}
i {{ font-style: normal; font-size: 11px; color: #5a6470; }}
tr.bad td {{ background: #fdeeed; }} tr.bad .st {{ color: #b3261e; }}
tr.warn td {{ background: #fff6e5; }} tr.warn .st {{ color: #8a5300; }}
tr.info .st {{ color: #1f5f99; }} tr.ok .st {{ color: #1f6b35; }}
thead {{ display: table-header-group; }} tr {{ break-inside: avoid; }}
@media print {{ body {{ margin: 0; font-size: 10px; -webkit-print-color-adjust: exact; print-color-adjust: exact; }} }}
</style></head><body>
<h1>넷리스트와 3D 배선 대조표</h1>
<p>넷리스트 전선 {wire_count}개를 저장된 3D 하네스와 비교했습니다. 문제가 있는 줄이 먼저 나옵니다.</p>
<ul class="sum">{tiles}</ul>
{notes}
<div class="wrap"><table><thead><tr><th>판정</th><th>전선</th><th>신호</th><th>연결</th><th>규격</th><th>색</th><th>하네스</th><th>넷리스트 길이(mm)</th><th>3D 실측(mm)</th><th>3D 절단(mm)</th><th>내용</th></tr></thead>
<tbody>
{body}</tbody></table></div>
</body></html>
"#
    )
}

pub(crate) fn update_compare_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let wires = match text(&vals, "source_mode") {
        "file_csv" => None,
        "paste_csv" => Some(parse_netlist_json(text(&vals, "netlist_text"))),
        _ => Some(load_stored_netlist()),
    };
    let msg = match wires {
        None => format!("bom-export/{} 파일과 비교합니다.", text(&vals, "csv_filename")),
        Some(w) if w.is_empty() => "비교할 넷리스트가 없습니다. 먼저 넷리스트를 가져오거나 CSV를 붙여넣어 주세요.".to_string(),
        Some(w) => {
            let tol = vals.get("length_tolerance_pct").and_then(|v| v.as_f64()).unwrap_or_else(default_tolerance);
            summary_text(w.len(), &compare(&w, &load_harness_records(), &load_connector_ports(), None, tol))
        }
    };
    Ok(json!({ "compare_summary": { "value": sanitize_dialog_text(&msg, 280) } }).to_string())
}

pub(crate) fn execute_compare_netlist(params: &str) -> Result<String, PluginError> {
    let p: CompareParams =
        serde_json::from_str(params).map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;
    let wires = if p.source_mode == "stored" {
        load_stored_netlist()
    } else {
        parse_netlist_json(&read_netlist_source(&p.source_mode, &p.csv_filename, &p.netlist_text)?)
    };
    if wires.is_empty() {
        return Err(invalid_input(
            if p.source_mode == "stored" { "source_mode" } else { "netlist_text" },
            "비교할 넷리스트가 없습니다. 먼저 '넷리스트 CSV 일괄배선'으로 가져오거나 CSV를 지정해 주세요.",
        ));
    }

    let map = load_harness_records();
    let bodies: Option<HashSet<String>> = run_cmd("document.inspect", json!({ "timeline": false, "bodies": "names" }))
        .ok()
        .and_then(|d| d.get("bodies").and_then(|v| v.as_array()).cloned())
        .map(|a| a.iter().filter_map(|b| b.as_str().or_else(|| b["name"].as_str())).map(String::from).collect());
    // 하네스 바디가 하나도 안 보이면 목록을 못 읽은 것일 수 있으므로, 줄마다 경고하는 대신 따로 알립니다.
    let visible = |set: &HashSet<String>| {
        map.values().any(|r| {
            r["all_bodies"].as_array().into_iter().flatten().chain(r.get("body")).any(|b| b.as_str().is_some_and(|b| set.contains(b)))
        })
    };
    let bodies = bodies.filter(|set| visible(set));
    let body_note = if bodies.is_none() && !map.is_empty() {
        "3D 바디 목록에서 하네스를 찾지 못해 저장된 기록만으로 비교했습니다."
    } else {
        ""
    };

    let rows = compare(&wires, &map, &load_connector_ports(), bodies.as_ref(), p.length_tolerance_pct.clamp(0.0, 100.0));
    let warnings = netlist_warnings(&wires);
    let counts = count_by_status(&rows);
    let problems: usize = [MISSING, DIFF, DUPLICATE, EXTRA].iter().map(|s| counts[s]).sum();
    let overall = if problems > 0 {
        "MISMATCH"
    } else if counts[CAUTION] + counts[LINK_ONLY] > 0 || !body_note.is_empty() {
        "CHECK"
    } else {
        "MATCH"
    };

    let mut written: Vec<String> = Vec::new();
    if !is_preview_mode() {
        let prefix = sanitize_file_prefix(&p.file_prefix, "netlist_check");
        if matches!(p.output_mode.as_str(), "write_all" | "write_csv") {
            let mut bytes = if p.excel_utf8_bom { vec![0xEF, 0xBB, 0xBF] } else { Vec::new() };
            bytes.extend_from_slice(render_csv(&rows).as_bytes());
            written.push(format!("{prefix}.csv"));
            host::write_file("bom-export", &written[0], &bytes)?;
        }
        if matches!(p.output_mode.as_str(), "write_all" | "write_html") {
            let name = format!("{prefix}.html");
            host::write_file("bom-export", &name, render_html(wires.len(), &rows, &warnings, body_note).as_bytes())?;
            written.push(name);
        }
    }

    let summary = summary_text(wires.len(), &rows);
    log_msg(
        if problems > 0 { Level::Warn } else { Level::Info },
        &format!(
            "[Harness-Compare] {summary}{}",
            if written.is_empty() { String::new() } else { format!(" | 파일: {}", written.join(", ")) }
        ),
    );
    if !body_note.is_empty() {
        log_msg(Level::Warn, &format!("[Harness-Compare] ⚠ {body_note}"));
    }
    for r in rows.iter().filter(|r| !matches!(r.status, OK | LINK_ONLY)).take(50) {
        let who = [&r.wire_id, &r.harness].into_iter().filter(|s| !s.is_empty()).cloned().collect::<Vec<_>>().join(" / ");
        log_msg(Level::Warn, &format!("[Harness-Compare] {}: {who}: {}", r.status, r.detail));
    }

    let rows_json: Vec<Value> = rows
        .iter()
        .map(|r| {
            json!({
                "status": r.status,
                "wire_id": r.wire_id,
                "signal": r.signal,
                "netlist_route": r.net_route,
                "route_3d": r.route_3d,
                "netlist_spec": r.net_spec,
                "spec_3d": r.spec_3d,
                "netlist_color": r.net_color,
                "color_3d": r.color_3d,
                "harness": r.harness,
                "length_hint_mm": r.length_hint,
                "measured_length_mm": r.measured,
                "cut_length_mm": r.cut,
                "detail": r.detail
            })
        })
        .collect();
    Ok(json!({
        "status": "ok",
        "mode": "compare_netlist",
        "overall_status": overall,
        "summary": summary,
        "wire_count": wires.len(),
        "counts": counts.into_iter().collect::<HashMap<_, _>>(),
        "rows": rows_json,
        "warnings": warnings,
        "body_note": body_note,
        "written_files": written
    })
    .to_string())
}
