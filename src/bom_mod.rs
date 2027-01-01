//! SolidCraft 와이어 하네스 BOM · 절단 길이표 · 중량/전오 JOR·JOP·VG95234·개별심선 단자 집계 모듈 (v0.6.0)
//! - 디자인 내 `storage@0.1`에 저장된 모든 표준 하네스(`harnesses`), 극성 분리 하네스(`polarity_harnesses`),
//!   및 임포트된 From-To 넷리스트(`netlist`)를 집계합니다.
//! - 전선 규격별 단위 중량(g/m), 예상 총 중량(g), 허용 전류(A), From/To 포트, 분기/피복 개수를 포함합니다.

use std::collections::BTreeMap;
use serde::Deserialize;
use serde_json::{json, Value};

use crate::formboard_mod::load_stored_netlist;
use crate::harness_mod::{
    invalid_input, load_harness_records, load_polarity_records, log_msg,
    resolve_any_harness_selection, run_cmd, sanitize_dialog_text,
};
use crate::host::{self, Level, PluginError};
use crate::specs::{
    estimate_area_sq, estimate_harness_weight_g, find_wire_resolved, format_terminal_label,
    is_vg95234_finish, resolve_effective_end_finish,
};
use crate::strip_engine::CORE_PALETTE;

#[derive(Debug, Deserialize)]
struct ExportBomParams {
    #[serde(default)]
    target_harness: Vec<Value>,
    #[serde(default)]
    harness_id: String,
    #[serde(default = "default_true")]
    include_polarity: bool,
    #[serde(default = "default_output_mode")]
    output_mode: String,
    #[serde(default = "default_file_prefix")]
    file_prefix: String,
    #[serde(default = "default_true")]
    excel_utf8_bom: bool,
}

fn default_true() -> bool { true }
fn default_output_mode() -> String { "summary_and_blob".to_string() }
fn default_file_prefix() -> String { "harness_bom".to_string() }

#[derive(Debug, Clone)]
struct BomRow {
    /// 저장소 키. 화면에 보이는 `harness_id`는 표시 이름이 있으면 그 이름입니다.
    record_id: String,
    core_color: Option<String>,
    /// 넷리스트에서 배선한 심선별 전선 번호·핀·신호·색
    cores: Vec<Value>,
    harness_id: String,
    category: String,
    from_port: String,
    to_port: String,
    signal_name: String,
    wire_spec_label: String,
    wire_count: u32,
    jacket_od_mm: f64,
    core_od_mm: f64,
    harness_style: String,
    strip_start_mm: f64,
    strip_end_mm: f64,
    terminal_finish: String,
    terminal_qty: u32,
    end_slack_mm: f64,
    measured_length_mm: f64,
    cut_length_mm: f64,
    total_core_cut_mm: f64,
    unit_weight_g_per_m: f64,
    est_weight_g: f64,
    ampacity_a: f64,
    clamp_count: u32,
    branch_count: u32,
    sleeve_count: u32,
    status: String,
}

#[derive(Debug, Clone, Default)]
struct SpecRollup {
    harness_count: u32,
    total_cores: u32,
    total_measured_mm: f64,
    total_cut_mm: f64,
    total_core_cut_mm: f64,
    total_weight_g: f64,
    total_terminals: u32,
}

fn build_bom_rows(
    include_polarity: bool,
    filter_id: Option<&str>,
) -> Vec<BomRow> {
    let mut rows: Vec<BomRow> = Vec::new();

    let hmap = load_harness_records();
    let mut h_ids: Vec<String> = hmap.keys().cloned().collect();
    h_ids.sort();

    for hid in h_ids {
        let Some(rec) = hmap.get(&hid) else { continue };
        if let Some(fid) = filter_id {
            let disp = rec.get("display_name").and_then(|v| v.as_str()).unwrap_or("").trim();
            if !hid.eq_ignore_ascii_case(fid) && !disp.eq_ignore_ascii_case(fid) {
                continue;
            }
        }
        let sizing_mode = rec.get("sizing_mode").and_then(|v| v.as_str()).unwrap_or("wire");
        let wire_spec = crate::specs::record_wire_spec_key(rec, "custom");
        let wire_count = rec.get("wire_count").and_then(|v| v.as_u64()).unwrap_or(1).max(1) as u32;
        let jacket_od = rec.get("bundle_od_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let spec_resolved = find_wire_resolved(wire_spec);
        let core_od = rec
            .get("single_core_od_mm")
            .and_then(|v| v.as_f64())
            .or_else(|| spec_resolved.as_ref().map(|w| w.od_mm))
            .unwrap_or(jacket_od);
        let ampacity_a = spec_resolved.as_ref().map(|w| w.ampacity_a).unwrap_or(0.0);
        let wire_spec_label = if sizing_mode == "custom" {
            format!("Custom Ø{jacket_od:.1}mm")
        } else {
            spec_resolved
                .as_ref()
                .map(|w| w.label.clone())
                .unwrap_or_else(|| wire_spec.to_string())
        };
        let style = rec.get("harness_style").and_then(|v| v.as_str()).unwrap_or("solid");
        let strip_on = rec.get("strip_jacket").and_then(|v| v.as_bool()).unwrap_or(false);
        let strip_s = if strip_on {
            rec.get("strip_start_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
        } else {
            0.0
        };
        let strip_e = if strip_on {
            rec.get("strip_end_mm").and_then(|v| v.as_f64()).unwrap_or(0.0)
        } else {
            0.0
        };
        let start_term = rec.get("terminal_finish").and_then(|v| v.as_str()).unwrap_or("none");
        let end_term_raw = rec.get("terminal_end_finish").and_then(|v| v.as_str()).unwrap_or("same");
        let end_term = resolve_effective_end_finish(start_term, end_term_raw);
        let bolt_size = rec.get("ring_bolt_size").and_then(|v| v.as_str()).unwrap_or("auto");
        let area_sq = estimate_area_sq(wire_spec, core_od);

        let start_is_vg = is_vg95234_finish(start_term);
        let end_is_vg = is_vg95234_finish(end_term);
        let multi_mode = rec
            .get("multi_core_end_mode")
            .and_then(|v| v.as_str())
            .unwrap_or("per_core");
        let is_common_crimp = multi_mode == "common_crimp" && strip_on && wire_count > 1;
        let start_core_fins: Vec<String> = rec
            .get("start_core_finishes")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default();
        let end_core_fins: Vec<String> = rec
            .get("end_core_finishes")
            .and_then(|v| v.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default();

        let vg_s_shell = rec.get("vg95234_start_shell").and_then(|v| v.as_str());
        let vg_e_shell = rec.get("vg95234_end_shell").and_then(|v| v.as_str());
        let mil_s_part = rec.get("mil_start_part").and_then(|v| v.as_str());
        let mil_e_part = rec.get("mil_end_part").and_then(|v| v.as_str());
        let s_gender = rec.get("start_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");
        let e_gender = rec.get("end_conn_gender").and_then(|v| v.as_str()).unwrap_or("auto");

        let summarize_end = |default_fin: &str,
                             is_vg: bool,
                             vg_shell: Option<&str>,
                             mil_part: Option<&str>,
                             gender: &str,
                             strip_len: f64,
                             core_fins: &[String]|
         -> (u32, Option<String>) {
            if is_vg {
                let lbl = if let Some(sh) = vg_shell.filter(|s| !s.is_empty()) {
                    let style = if default_fin == "vg95234_angle90" { "90°앵글" } else { "스트레이트" };
                    format!("VG95234-{sh}({style})")
                } else {
                    format_terminal_label(default_fin, area_sq, core_od, bolt_size)
                };
                return (1, Some(lbl));
            }
            if let Some(code) = mil_part
                .filter(|s| !s.is_empty())
                .map(String::from)
                .or_else(|| crate::specs::format_military_part_code(default_fin, gender, jacket_od, wire_count))
            {
                let base_lbl = format_terminal_label(default_fin, area_sq, core_od, bolt_size);
                return (1, Some(format!("{base_lbl} [{code}]")));
            }
            if strip_on && strip_len <= 0.2 {
                return (0, None);
            }
            if is_common_crimp && default_fin != "none" && !default_fin.is_empty() {
                let comb_area = area_sq * (wire_count as f64);
                let lbl = format_terminal_label(default_fin, comb_area, jacket_od, bolt_size);
                return (1, Some(format!("{lbl}(공압착)")));
            }
            if strip_on && !core_fins.is_empty() {
                let mut counts: BTreeMap<String, u32> = BTreeMap::new();
                let mut total = 0u32;
                for ci in 0..(wire_count as usize) {
                    let f = core_fins
                        .get(ci)
                        .map(|s| s.as_str())
                        .filter(|s| !s.is_empty() && !s.eq_ignore_ascii_case("same"))
                        .unwrap_or(default_fin);
                    if f.is_empty() || f == "none" {
                        continue;
                    }
                    total += 1;
                    let lbl = format_terminal_label(f, area_sq, core_od, bolt_size);
                    *counts.entry(lbl).or_insert(0) += 1;
                }
                if total == 0 {
                    return (0, None);
                }
                if counts.len() == 1 {
                    let only_lbl = counts.into_keys().next().unwrap();
                    return (total, Some(only_lbl));
                }
                let joined = counts
                    .into_iter()
                    .map(|(k, c)| format!("{k}×{c}"))
                    .collect::<Vec<_>>()
                    .join("+");
                return (total, Some(joined));
            }
            if default_fin.is_empty() || default_fin == "none" {
                return (0, None);
            }
            let is_conn_end = default_fin.starts_with("conn_")
                || crate::specs::is_military_connector_finish(default_fin)
                || crate::specs::is_builtin_connector_finish(default_fin);
            let qty = if strip_on && !is_conn_end { wire_count } else { 1 };
            (qty, Some(format_terminal_label(default_fin, area_sq, core_od, bolt_size)))
        };

        let (start_qty, start_lbl) = summarize_end(start_term, start_is_vg, vg_s_shell, mil_s_part, s_gender, strip_s, &start_core_fins);
        let (end_qty, end_lbl) = summarize_end(end_term, end_is_vg, vg_e_shell, mil_e_part, e_gender, strip_e, &end_core_fins);
        let term_qty = start_qty + end_qty;
        let term_finish = match (start_lbl, end_lbl) {
            (None, None) => "없음".to_string(),
            (Some(s), None) => s,
            (None, Some(e)) => e,
            (Some(s), Some(e)) => {
                if s == e { s } else { format!("{s} / {e}") }
            }
        };
        let measured = rec.get("measured_length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
        let end_slack = rec.get("end_slack_mm").and_then(|v| v.as_f64()).unwrap_or(50.0);
        let cut = rec
            .get("estimated_cut_length_mm")
            .and_then(|v| v.as_f64())
            .unwrap_or(measured + 2.0 * end_slack);
        let is_twin_built = rec
            .get("twin_polarized_built")
            .and_then(|v| v.as_bool())
            .unwrap_or_else(|| {
                rec.get("all_bodies")
                    .and_then(|v| v.as_array())
                    .map(|a| a.iter().any(|x| x.as_str().map(|s| s.ends_with("_Pos_Red")).unwrap_or(false)))
                    .unwrap_or(false)
            });
        let (unit_g_per_m, est_weight_g) = estimate_harness_weight_g(
            wire_spec,
            wire_count,
            jacket_od,
            core_od,
            cut,
            strip_on || (wire_count > 1 && !is_twin_built),
        );
        let clamp_count = rec
            .get("clamps")
            .and_then(|v| v.as_array())
            .map(|a| a.len() as u32)
            .unwrap_or_else(|| {
                if rec.get("add_clamps").and_then(|v| v.as_bool()).unwrap_or(false) {
                    if rec.get("clamp_mode").and_then(|v| v.as_str()) == Some("ends_and_mid") { 3 } else { 2 }
                } else {
                    0
                }
            });
        let branch_count = rec
            .get("branches")
            .and_then(|v| v.as_array())
            .map(|a| a.len() as u32)
            .unwrap_or(0);
        let sleeve_count = rec
            .get("sleeves")
            .and_then(|v| v.as_array())
            .map(|a| a.len() as u32)
            .unwrap_or(0);
        let from_port = rec.get("from_port").and_then(|v| v.as_str()).unwrap_or("-").to_string();
        let to_port = rec.get("to_port").and_then(|v| v.as_str()).unwrap_or("-").to_string();
        let signal_name = rec.get("signal_name").and_then(|v| v.as_str()).unwrap_or("").to_string();
        let category = if rec.get("parent_harness_id").and_then(|v| v.as_str()).is_some() {
            "Branch".to_string()
        } else {
            "Standard".to_string()
        };
        let status = rec.get("overall_status").and_then(|v| v.as_str()).unwrap_or("PASS").to_string();

        rows.push(BomRow {
            harness_id: crate::harness_mod::harness_display_label(&hid, rec),
            record_id: hid.clone(),
            core_color: rec
                .get("core_color")
                .and_then(|v| v.as_str())
                .filter(|s| !s.is_empty())
                .map(String::from),
            cores: rec.get("core_assignments").and_then(|v| v.as_array()).cloned().unwrap_or_default(),
            category,
            from_port,
            to_port,
            signal_name,
            wire_spec_label,
            wire_count,
            jacket_od_mm: jacket_od,
            core_od_mm: core_od,
            harness_style: style.to_string(),
            strip_start_mm: strip_s,
            strip_end_mm: strip_e,
            terminal_finish: term_finish,
            terminal_qty: term_qty,
            end_slack_mm: end_slack,
            measured_length_mm: measured,
            cut_length_mm: cut,
            total_core_cut_mm: cut * (wire_count as f64),
            unit_weight_g_per_m: unit_g_per_m,
            est_weight_g,
            ampacity_a,
            clamp_count,
            branch_count,
            sleeve_count,
            status,
        });
    }

    if include_polarity {
        let pmap = load_polarity_records();
        let mut p_ids: Vec<String> = pmap.keys().cloned().collect();
        p_ids.sort();
        for hid in p_ids {
            if let Some(fid) = filter_id {
                if !hid.eq_ignore_ascii_case(fid) {
                    continue;
                }
            }
            let Some(rec) = pmap.get(&hid) else { continue };
            // +/- 심선이 없는 기록은 표준 하네스에 덧붙인 가닥뿐이므로, 실제 가닥마다 한 줄씩 집계합니다.
            if rec.get("plus").is_none() && rec.get("minus").is_none() {
                let owner = hmap
                    .get(&hid)
                    .map(|h| crate::harness_mod::harness_display_label(&hid, h))
                    .unwrap_or_else(|| hid.clone());
                push_added_core_rows(&mut rows, &hid, &owner, rec);
                continue;
            }
            let core_od = rec.get("core_od_mm").and_then(|v| v.as_f64()).unwrap_or(2.4);
            let jacket_od = rec.get("jacket_od_mm").and_then(|v| v.as_f64()).unwrap_or(core_od * 2.5);
            let strip_s = rec.get("strip_start_mm").and_then(|v| v.as_f64()).unwrap_or(12.0);
            let strip_e = rec.get("strip_end_mm").and_then(|v| v.as_f64()).unwrap_or(12.0);
            let plus_len = rec.get("plus").and_then(|p| p.get("length_mm")).and_then(|v| v.as_f64()).unwrap_or(0.0);
            let minus_len = rec.get("minus").and_then(|p| p.get("length_mm")).and_then(|v| v.as_f64()).unwrap_or(0.0);
            let branches = rec.get("branches").and_then(|v| v.as_array()).cloned().unwrap_or_default();
            let branch_len_sum: f64 = branches
                .iter()
                .filter_map(|b| b.get("length_mm").and_then(|v| v.as_f64()))
                .sum();
            let core_cnt = (2 + branches.len()) as u32;
            let avg_len = if core_cnt > 0 {
                (plus_len + minus_len + branch_len_sum) / (core_cnt as f64)
            } else {
                0.0
            };
            let cut_avg = avg_len + strip_s + strip_e;
            let cut_sum = (plus_len + strip_s + strip_e) + (minus_len + strip_s + strip_e) + branch_len_sum;
            let (unit_g, est_g) = estimate_harness_weight_g("custom", core_cnt, jacket_od, core_od, cut_avg, true);
            rows.push(BomRow {
                harness_id: crate::harness_mod::harness_display_label(&hid, rec),
                record_id: hid.clone(),
                core_color: None,
                cores: Vec::new(),
                category: "Polarity".to_string(),
                from_port: "-".to_string(),
                to_port: "-".to_string(),
                signal_name: "+/-".to_string(),
                wire_spec_label: format!("SplitCore Ø{core_od:.1}mm"),
                wire_count: core_cnt,
                jacket_od_mm: jacket_od,
                core_od_mm: core_od,
                harness_style: "split".to_string(),
                strip_start_mm: strip_s,
                strip_end_mm: strip_e,
                terminal_finish: "없음".to_string(),
                terminal_qty: 0,
                end_slack_mm: 0.0,
                measured_length_mm: avg_len,
                cut_length_mm: cut_avg,
                total_core_cut_mm: cut_sum,
                unit_weight_g_per_m: unit_g,
                est_weight_g: est_g,
                ampacity_a: 0.0,
                clamp_count: 0,
                branch_count: branches.len() as u32,
                sleeve_count: 0,
                status: "PASS".to_string(),
            });
        }
    }

    rows
}

/// 표준 하네스에 `add-branch-core`로 추가한 가닥을 실제 외경·길이로 한 줄씩 집계합니다.
fn push_added_core_rows(rows: &mut Vec<BomRow>, hid: &str, owner: &str, rec: &Value) {
    let branches = rec.get("branches").and_then(|v| v.as_array()).map(Vec::as_slice).unwrap_or(&[]);
    for (idx, b) in branches.iter().enumerate() {
        let num = |key: &str| b.get(key).and_then(|v| v.as_f64()).unwrap_or(0.0);
        let role = b.get("role").and_then(|v| v.as_str()).unwrap_or("").to_string();
        // v1.32.2 이하 기록에는 외경이 없어 당시 기본값을 씁니다.
        let od = b.get("core_od_mm").and_then(|v| v.as_f64()).unwrap_or(2.4);
        let (strip_s, strip_e, len) = (num("strip_start_mm"), num("strip_end_mm"), num("length_mm"));
        let cut = len + strip_s + strip_e;
        let (unit_g, est_g) = estimate_harness_weight_g("custom", 1, od, od, cut, false);
        rows.push(BomRow {
            harness_id: format!("{owner} 추가가닥 {}", idx + 1),
            record_id: hid.to_string(),
            core_color: Some(role.clone()).filter(|s| !s.is_empty()),
            cores: Vec::new(),
            category: "AddedCore".to_string(),
            from_port: "-".to_string(),
            to_port: "-".to_string(),
            signal_name: role,
            wire_spec_label: format!("Core Ø{od:.1}mm"),
            wire_count: 1,
            jacket_od_mm: od,
            core_od_mm: od,
            harness_style: "solid".to_string(),
            strip_start_mm: strip_s,
            strip_end_mm: strip_e,
            terminal_finish: "없음".to_string(),
            terminal_qty: 0,
            end_slack_mm: 0.0,
            measured_length_mm: len,
            cut_length_mm: cut,
            total_core_cut_mm: cut,
            unit_weight_g_per_m: unit_g,
            est_weight_g: est_g,
            ampacity_a: 0.0,
            clamp_count: 0,
            branch_count: 0,
            sleeve_count: 0,
            status: "PASS".to_string(),
        });
    }
}

fn aggregate_rollups(rows: &[BomRow]) -> BTreeMap<String, SpecRollup> {
    let mut map: BTreeMap<String, SpecRollup> = BTreeMap::new();
    for r in rows {
        let entry = map.entry(r.wire_spec_label.clone()).or_default();
        entry.harness_count += 1;
        entry.total_cores += r.wire_count;
        entry.total_measured_mm += r.measured_length_mm;
        entry.total_cut_mm += r.cut_length_mm;
        entry.total_core_cut_mm += r.total_core_cut_mm;
        entry.total_weight_g += r.est_weight_g;
        entry.total_terminals += r.terminal_qty;
    }
    map
}

pub(crate) fn csv_escape(s: &str) -> String {
    let needs_formula_guard = s.len() > 1
        && s.starts_with(['=', '+', '-', '@', '\t', '\r'])
        && s.trim().parse::<f64>().is_err();
    let safe = if needs_formula_guard {
        format!("'{s}")
    } else {
        s.to_string()
    };
    if safe.contains(',') || safe.contains('"') || safe.contains('\n') || safe.contains('\r') {
        format!("\"{}\"", safe.replace('"', "\"\""))
    } else {
        safe
    }
}

fn md_cell(s: &str) -> String {
    s.replace('|', "\\|").replace('\n', " ").replace('\r', "")
}

fn render_csv(rows: &[BomRow], rollups: &BTreeMap<String, SpecRollup>, netlist: &[Value]) -> String {
    let mut out = String::new();
    out.push_str("Harness_ID,Category,From_Port,To_Port,Signal,Wire_Spec,Cores,Jacket_OD_mm,Core_OD_mm,Style,Strip_Start_mm,Strip_End_mm,Terminal_Type,Terminal_Qty,End_Slack_mm,Measured_Length_mm,Cut_Length_mm,Total_Core_Cut_mm,Unit_Weight_g_m,Est_Weight_g,Ampacity_A,Clamps,Branches,Sleeves,Status\r\n");
    for r in rows {
        out.push_str(&format!(
            "{},{},{},{},{},{},{},{:.2},{:.2},{},{:.1},{:.1},{},{},{:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{:.1},{},{},{},{}\r\n",
            csv_escape(&r.harness_id),
            csv_escape(&r.category),
            csv_escape(&r.from_port),
            csv_escape(&r.to_port),
            csv_escape(&r.signal_name),
            csv_escape(&r.wire_spec_label),
            r.wire_count,
            r.jacket_od_mm,
            r.core_od_mm,
            csv_escape(&r.harness_style),
            r.strip_start_mm,
            r.strip_end_mm,
            csv_escape(&r.terminal_finish),
            r.terminal_qty,
            r.end_slack_mm,
            r.measured_length_mm,
            r.cut_length_mm,
            r.total_core_cut_mm,
            r.unit_weight_g_per_m,
            r.est_weight_g,
            r.ampacity_a,
            r.clamp_count,
            r.branch_count,
            r.sleeve_count,
            csv_escape(&r.status),
        ));
    }
    if !rollups.is_empty() {
        out.push_str("\r\n# Material_Summary_By_Spec\r\n");
        out.push_str("Wire_Spec,Harness_Qty,Total_Cores,Total_Harness_Cut_m,Total_Core_Cut_m,Total_Weight_g,Total_Terminals\r\n");
        for (spec, st) in rollups {
            out.push_str(&format!(
                "{},{},{},{:.3},{:.3},{:.1},{}\r\n",
                csv_escape(spec),
                st.harness_count,
                st.total_cores,
                st.total_cut_mm / 1000.0,
                st.total_core_cut_mm / 1000.0,
                st.total_weight_g,
                st.total_terminals
            ));
        }
    }
    if !netlist.is_empty() {
        out.push_str("\r\n# From_To_Wire_Netlist\r\n");
        out.push_str("Wire_ID,From_Port,From_Pin,To_Port,To_Pin,Signal,Wire_Spec,Color,Length_Hint_mm,Current_A\r\n");
        for w in netlist {
            out.push_str(&format!(
                "{},{},{},{},{},{},{},{},{},{}\r\n",
                csv_escape(w.get("wire_id").and_then(|v| v.as_str()).unwrap_or("")),
                csv_escape(w.get("from_port").and_then(|v| v.as_str()).unwrap_or("")),
                csv_escape(w.get("from_pin").and_then(|v| v.as_str()).unwrap_or("")),
                csv_escape(w.get("to_port").and_then(|v| v.as_str()).unwrap_or("")),
                csv_escape(w.get("to_pin").and_then(|v| v.as_str()).unwrap_or("")),
                csv_escape(w.get("signal").and_then(|v| v.as_str()).unwrap_or("")),
                csv_escape(w.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("")),
                csv_escape(w.get("color").and_then(|v| v.as_str()).unwrap_or("")),
                w.get("length_hint_mm").and_then(|v| v.as_f64()).map(|v| v.to_string()).unwrap_or_default(),
                w.get("current_a").and_then(|v| v.as_f64()).map(|v| v.to_string()).unwrap_or_default(),
            ));
        }
    }
    out
}

fn render_markdown(rows: &[BomRow], rollups: &BTreeMap<String, SpecRollup>, netlist: &[Value]) -> String {
    let mut out = String::new();
    out.push_str("# 와이어 하네스 BOM / 절단 길이 · 중량표\n\n");
    out.push_str("| ID | 구분 | From → To | 규격 | 심수 | 외피 OD(mm) | 탈피(S/E mm) | 단자 | 실측(mm) | 절단(mm) | 예상중량(g) | 분기/피복 | 클램프 | 판정 |\n");
    out.push_str("|---|---|---|---|---:|---:|---|---|---:|---:|---:|---|---:|---|\n");
    for r in rows {
        out.push_str(&format!(
            "| {} | {} | {} → {} | {} | {} | {:.1} | {:.0}/{:.0} | {}×{} | {:.1} | {:.1} | {:.1} | {}/{} | {} | {} |\n",
            md_cell(&r.harness_id),
            md_cell(&r.category),
            md_cell(&r.from_port),
            md_cell(&r.to_port),
            md_cell(&r.wire_spec_label),
            r.wire_count,
            r.jacket_od_mm,
            r.strip_start_mm,
            r.strip_end_mm,
            md_cell(&r.terminal_finish),
            r.terminal_qty,
            r.measured_length_mm,
            r.cut_length_mm,
            r.est_weight_g,
            r.branch_count,
            r.sleeve_count,
            r.clamp_count,
            md_cell(&r.status),
        ));
    }
    if !rollups.is_empty() {
        out.push_str("\n## 규격별 자재 소요량 · 총 중량 요약\n\n");
        out.push_str("| 전선 규격 | 하네스 수 | 총 심수 | 총 외피 절단(m) | 총 심선 절단(m) | 예상 중량(g) | 총 단자/페룰(개) |\n");
        out.push_str("|---|---:|---:|---:|---:|---:|---:|\n");
        for (spec, st) in rollups {
            out.push_str(&format!(
                "| {} | {} | {} | {:.3} | {:.3} | {:.1} | {} |\n",
                md_cell(spec),
                st.harness_count,
                st.total_cores,
                st.total_cut_mm / 1000.0,
                st.total_core_cut_mm / 1000.0,
                st.total_weight_g,
                st.total_terminals
            ));
        }
    }
    if !netlist.is_empty() {
        out.push_str("\n## From-To 와이어 넷리스트\n\n");
        out.push_str("| Wire ID | From | Pin | To | Pin | Signal | Spec | Color |\n");
        out.push_str("|---|---|---|---|---|---|---|---|\n");
        for w in netlist {
            out.push_str(&format!(
                "| {} | {} | {} | {} | {} | {} | {} | {} |\n",
                md_cell(w.get("wire_id").and_then(|v| v.as_str()).unwrap_or("")),
                md_cell(w.get("from_port").and_then(|v| v.as_str()).unwrap_or("")),
                md_cell(w.get("from_pin").and_then(|v| v.as_str()).unwrap_or("")),
                md_cell(w.get("to_port").and_then(|v| v.as_str()).unwrap_or("")),
                md_cell(w.get("to_pin").and_then(|v| v.as_str()).unwrap_or("")),
                md_cell(w.get("signal").and_then(|v| v.as_str()).unwrap_or("")),
                md_cell(w.get("wire_spec").and_then(|v| v.as_str()).unwrap_or("")),
                md_cell(w.get("color").and_then(|v| v.as_str()).unwrap_or("")),
            ));
        }
    }
    out
}

pub(crate) fn sanitize_file_prefix(raw: &str, fallback: &str) -> String {
    let clean: String = raw
        .trim()
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == '-')
        .take(64)
        .collect();
    if clean.is_empty() {
        fallback.to_string()
    } else {
        clean
    }
}

pub(crate) fn update_bom_dialog_fields(values_str: &str) -> Result<String, PluginError> {
    let vals: Value = serde_json::from_str(values_str).unwrap_or_else(|_| json!({}));
    let target_harness: Vec<Value> = vals
        .get("target_harness")
        .and_then(|v| v.as_array())
        .cloned()
        .unwrap_or_default();
    let manual_id = vals.get("harness_id").and_then(|v| v.as_str()).unwrap_or("");
    let include_pol = vals.get("include_polarity").and_then(|v| v.as_bool()).unwrap_or(true);

    let mut patch = serde_json::Map::new();
    let filter_id = if let Some((hid, _, _)) = resolve_any_harness_selection(&target_harness, manual_id) {
        if hid.chars().count() <= 120 {
            patch.insert("harness_id".to_string(), json!({ "value": hid }));
        }
        Some(hid)
    } else if !manual_id.trim().is_empty() {
        Some(manual_id.trim().to_string())
    } else {
        None
    };

    let rows = build_bom_rows(include_pol, filter_id.as_deref());
    let summary = if rows.is_empty() {
        "집계할 하네스가 없습니다. 먼저 하네스를 생성해 주세요.".to_string()
    } else {
        let total_meas: f64 = rows.iter().map(|r| r.measured_length_mm).sum();
        let total_cut: f64 = rows.iter().map(|r| r.cut_length_mm).sum();
        let total_wt_g: f64 = rows.iter().map(|r| r.est_weight_g).sum();
        let total_terms: u32 = rows.iter().map(|r| r.terminal_qty).sum();
        let warn_or_ng = rows.iter().filter(|r| r.status != "PASS").count();
        format!(
            "총 {}개 | 실측 {:.1}mm | 절단 {:.1}mm ({:.2}m) | 총중량 {:.1}g | 단자 {}개 | 주의/NG {}건",
            rows.len(),
            total_meas,
            total_cut,
            total_cut / 1000.0,
            total_wt_g,
            total_terms,
            warn_or_ng
        )
    };
    patch.insert(
        "bom_summary".to_string(),
        json!({ "value": sanitize_dialog_text(&summary, 280) }),
    );
    Ok(Value::Object(patch).to_string())
}

fn select_marker_tube_id_mm(wire_od_mm: f64) -> f64 {
    if wire_od_mm <= 2.2 {
        3.2
    } else if wire_od_mm <= 3.4 {
        4.8
    } else if wire_od_mm <= 4.8 {
        6.4
    } else if wire_od_mm <= 7.5 {
        9.5
    } else if wire_od_mm <= 11.0 {
        12.7
    } else if wire_od_mm <= 16.0 {
        19.0
    } else {
        25.4
    }
}

/// 현장 열전사 튜브 마킹기(캐논/맥스/브라더 등) 임포트용 와이어 라벨 CSV를 생성합니다.
/// 심선마다 양단에 하나씩 만들며, 넷리스트로 배선한 심선은 전선 번호·핀·신호·색을 그대로 씁니다.
fn render_wire_marker_csv(rows: &[BomRow]) -> String {
    let mut out = String::from(
        "Marker_No,Harness_ID,End_Side,Label_Text,Signal,Wire_Spec,Core_Color,Tube_ID_mm,Marker_Length_mm,Qty,Wire_ID,From_Pin,To_Pin\n",
    );
    let mut seq = 1usize;
    for r in rows {
        let single = r.wire_count <= 1;
        let tube_id = select_marker_tube_id_mm(r.core_od_mm);
        for ci in 0..r.wire_count.max(1) as usize {
            let core = r.cores.get(ci);
            let text = |key: &str| core.and_then(|c| c.get(key)).and_then(|v| v.as_str()).unwrap_or("");
            let palette = CORE_PALETTE[ci % CORE_PALETTE.len()].0;
            let col = match text("color_tag") {
                "" if single => r.core_color.as_deref().unwrap_or("BLK"),
                "" => palette,
                tag => tag,
            };
            let (wire_id, from_pin, to_pin) = (text("wire_id"), text("from_pin"), text("to_pin"));
            let (lbl_from, lbl_to) = if !wire_id.is_empty() {
                let end = |port: &str, pin: &str| if pin.is_empty() { port.to_string() } else { format!("{port}-{pin}") };
                let (from, to) = (end(&r.from_port, from_pin), end(&r.to_port, to_pin));
                (format!("{wire_id}[{col}] {from}->{to}"), format!("{wire_id}[{col}] {to}<-{from}"))
            } else if single {
                (
                    format!("{}-{}({col})", r.harness_id, r.from_port),
                    format!("{}-{}({col})", r.harness_id, r.to_port),
                )
            } else {
                (
                    format!("{}#{}[{col}]->{}", r.harness_id, ci + 1, r.to_port),
                    format!("{}#{}[{col}]<-{}", r.harness_id, ci + 1, r.from_port),
                )
            };
            let sig = [text("signal"), if core.is_some() { "" } else { r.signal_name.as_str() }, "-"]
                .into_iter()
                .find(|s| !s.is_empty())
                .unwrap_or("-");
            for (side, lbl) in [("FROM", &lbl_from), ("TO", &lbl_to)] {
                out.push_str(&format!(
                    "M{seq:03},{},{side},{},{},{},{},{tube_id:.1},20.0,1,{},{},{}\n",
                    csv_escape(&r.harness_id),
                    csv_escape(lbl),
                    csv_escape(sig),
                    csv_escape(&r.wire_spec_label),
                    csv_escape(col),
                    csv_escape(wire_id),
                    csv_escape(from_pin),
                    csv_escape(to_pin),
                ));
                seq += 1;
            }
        }
    }
    out
}

pub(crate) fn execute_bom_entry(params: &str) -> Result<String, PluginError> {
    let p: ExportBomParams = serde_json::from_str(params)
        .map_err(|e| invalid_input("params", format!("입력 파라미터 오류: {e}")))?;

    let in_preview = run_cmd("plugin.preview", json!({}))
        .ok()
        .and_then(|v| v.get("preview").and_then(|b| b.as_bool()))
        .unwrap_or(false);

    let filter_id = resolve_any_harness_selection(&p.target_harness, &p.harness_id)
        .map(|(hid, _, _)| hid)
        .or_else(|| {
            let t = p.harness_id.trim();
            if t.is_empty() { None } else { Some(t.to_string()) }
        });

    let rows = build_bom_rows(p.include_polarity, filter_id.as_deref());
    if rows.is_empty() {
        return Err(invalid_input(
            "harness_id",
            "BOM으로 집계할 저장된 하네스가 없습니다. 먼저 하네스를 생성해 주세요.",
        ));
    }

    let rollups = aggregate_rollups(&rows);
    let netlist = load_stored_netlist();
    let hmap = load_harness_records();
    let csv_text = render_csv(&rows, &rollups, &netlist);
    let md_text = render_markdown(&rows, &rollups, &netlist);
    let markers_csv = render_wire_marker_csv(&rows);
    let prefix = sanitize_file_prefix(&p.file_prefix, "harness_bom");

    // 스플라이스 · 관통 그로밋 · 케이블타이/테이핑 부자재 집계
    let mut splice_count = 0u32;
    let mut grommet_count = 0u32;
    let mut tie_count = 0u32;
    for r in rows.iter().filter(|r| !matches!(r.category.as_str(), "Polarity" | "AddedCore")) {
        if let Some(rec) = hmap.get(&r.record_id) {
            if rec.get("is_splice").and_then(|v| v.as_bool()).unwrap_or(false) {
                splice_count += 1;
            }
            if let Some(arr) = rec.get("sleeves").and_then(|v| v.as_array()) {
                for sl in arr {
                    if sl.get("kind").and_then(|v| v.as_str()) == Some("panel_grommet") {
                        grommet_count += 1;
                    }
                    tie_count += sl.get("tie_count").and_then(|v| v.as_u64()).unwrap_or(0) as u32;
                }
            }
        }
    }

    let with_bom = |s: &str| -> Vec<u8> {
        if p.excel_utf8_bom {
            let mut b = vec![0xEF, 0xBB, 0xBF];
            b.extend_from_slice(s.as_bytes());
            b
        } else {
            s.as_bytes().to_vec()
        }
    };
    let csv_bytes: Vec<u8> = with_bom(&csv_text);
    let markers_bytes: Vec<u8> = with_bom(&markers_csv);
    let md_bytes: Vec<u8> = md_text.as_bytes().to_vec();

    let mut saved_blobs: Vec<String> = Vec::new();
    let mut written_files: Vec<String> = Vec::new();

    if !in_preview {
        let blob_csv = format!("{prefix}.csv");
        let blob_md = format!("{prefix}.md");
        let blob_mk = format!("{prefix}_markers.csv");
        if host::put_blob(&blob_csv, &csv_bytes, false, false).is_ok() {
            saved_blobs.push(blob_csv.clone());
        }
        if host::put_blob(&blob_md, &md_bytes, false, false).is_ok() {
            saved_blobs.push(blob_md.clone());
        }
        if matches!(p.output_mode.as_str(), "write_markers" | "write_all" | "summary_and_blob") {
            if host::put_blob(&blob_mk, &markers_bytes, false, false).is_ok() {
                saved_blobs.push(blob_mk.clone());
            }
        }

        let want_csv = matches!(p.output_mode.as_str(), "write_csv" | "write_both" | "write_all");
        let want_md = matches!(p.output_mode.as_str(), "write_markdown" | "write_both" | "write_all");
        let want_mk = matches!(p.output_mode.as_str(), "write_markers" | "write_all");
        if want_csv {
            let fname = format!("{prefix}.csv");
            host::write_file("bom-export", &fname, &csv_bytes)?;
            written_files.push(fname);
        }
        if want_md {
            let fname = format!("{prefix}.md");
            host::write_file("bom-export", &fname, &md_bytes)?;
            written_files.push(fname);
        }
        if want_mk {
            let fname = format!("{prefix}_markers.csv");
            host::write_file("bom-export", &fname, &markers_bytes)?;
            written_files.push(fname);
        }
    }

    let total_meas: f64 = rows.iter().map(|r| r.measured_length_mm).sum();
    let total_cut: f64 = rows.iter().map(|r| r.cut_length_mm).sum();
    let total_core_cut: f64 = rows.iter().map(|r| r.total_core_cut_mm).sum();
    let total_weight_g: f64 = rows.iter().map(|r| r.est_weight_g).sum();
    let total_terms: u32 = rows.iter().map(|r| r.terminal_qty).sum();
    let total_clamps: u32 = rows.iter().map(|r| r.clamp_count).sum();

    log_msg(
        Level::Info,
        &format!(
            "[Harness-BOM] 총 {}개 하네스 | 실측={total_meas:.1}mm | 절단={total_cut:.1}mm | 총중량={total_weight_g:.1}g ({:.3}kg) | 단자={total_terms}개 | 클램프={total_clamps}개 | 파일저장={}",
            rows.len(),
            total_weight_g / 1000.0,
            if written_files.is_empty() { "디자인내부(blob)".to_string() } else { written_files.join(", ") }
        ),
    );
    for r in &rows {
        log_msg(
            Level::Info,
            &format!(
                "[BOM] {} ({}→{}) | {} × {}심 (OD {:.1}mm) | 실측 {:.1}mm → 절단 {:.1}mm | {:.1}g | {}",
                r.harness_id,
                r.from_port,
                r.to_port,
                r.wire_spec_label,
                r.wire_count,
                r.jacket_od_mm,
                r.measured_length_mm,
                r.cut_length_mm,
                r.est_weight_g,
                r.status
            ),
        );
    }

    let rows_json: Vec<Value> = rows
        .iter()
        .map(|r| {
            json!({
                "harness_id": r.harness_id,
                "record_id": r.record_id,
                "category": r.category,
                "from_port": r.from_port,
                "to_port": r.to_port,
                "signal_name": r.signal_name,
                "wire_spec": r.wire_spec_label,
                "wire_count": r.wire_count,
                "jacket_od_mm": r.jacket_od_mm,
                "core_od_mm": r.core_od_mm,
                "harness_style": r.harness_style,
                "strip_start_mm": r.strip_start_mm,
                "strip_end_mm": r.strip_end_mm,
                "terminal_finish": r.terminal_finish,
                "terminal_qty": r.terminal_qty,
                "end_slack_mm": r.end_slack_mm,
                "measured_length_mm": r.measured_length_mm,
                "cut_length_mm": r.cut_length_mm,
                "total_core_cut_mm": r.total_core_cut_mm,
                "unit_weight_g_per_m": r.unit_weight_g_per_m,
                "est_weight_g": r.est_weight_g,
                "ampacity_a": r.ampacity_a,
                "clamp_count": r.clamp_count,
                "branch_count": r.branch_count,
                "sleeve_count": r.sleeve_count,
                "status": r.status
            })
        })
        .collect();

    let rollup_json: Vec<Value> = rollups
        .iter()
        .map(|(spec, st)| {
            json!({
                "wire_spec": spec,
                "harness_count": st.harness_count,
                "total_cores": st.total_cores,
                "total_measured_m": (st.total_measured_mm / 1000.0 * 1000.0).round() / 1000.0,
                "total_cut_m": (st.total_cut_mm / 1000.0 * 1000.0).round() / 1000.0,
                "total_core_cut_m": (st.total_core_cut_mm / 1000.0 * 1000.0).round() / 1000.0,
                "total_weight_g": (st.total_weight_g * 10.0).round() / 10.0,
                "total_terminals": st.total_terminals
            })
        })
        .collect();

    Ok(json!({
        "status": "ok",
        "mode": "export_harness_bom",
        "preview": in_preview,
        "harness_count": rows.len(),
        "netlist_count": netlist.len(),
        "totals": {
            "measured_length_mm": total_meas,
            "cut_length_mm": total_cut,
            "total_core_cut_mm": total_core_cut,
            "total_weight_g": (total_weight_g * 10.0).round() / 10.0,
            "total_weight_kg": (total_weight_g / 1000.0 * 1000.0).round() / 1000.0,
            "terminal_qty": total_terms,
            "clamp_count": total_clamps,
            "splice_count": splice_count,
            "grommet_count": grommet_count,
            "tie_count": tie_count
        },
        "material_summary": rollup_json,
        "rows": rows_json,
        "saved_blobs": saved_blobs,
        "written_files": written_files,
        "csv": csv_text,
        "markdown": md_text,
        "markers_csv": markers_csv
    })
    .to_string())
}
