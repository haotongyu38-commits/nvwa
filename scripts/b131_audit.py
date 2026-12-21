#!/usr/bin/env python3
"""Stream one B130/B131 session. Counts are observations, not ground truth."""
import argparse
import csv
import gzip
import json
import math
from collections import Counter, defaultdict
from contextlib import ExitStack
from pathlib import Path

TRACE = "/br/diagnostics/b54_trace"
GEOM = "b54/trace/geometry"
FRAME = ("session stamp_ns sequence detail geometry_ms geometry_age_ms depth_delta_ns info_delta_ns "
         "geometry_skipped geometry_expired geometry_errors pose_count seg_count seg_total roi_stage_ms "
         "tower_gravity_valid rgbd_sync geom_audit_candidates geom_audit_cad_available "
         "b56_upper_verified_count b56_upper_partial_count b56_upper_inferred_count "
         "tower_display_count tower_current_cards tower_display_complete tower_pose_valid_count execution_authorized "
         "b131_mode b131_proposal b131_low_conf_crop b131_proposal_decode b131_proposal_count b131_proposal_decode_ms "
         "b131_pair_indices b131_pair_admitted b131_pair_contact_refit b131_pair_independent_fit_missing b131_pair_masks_source b131_pair_roi b131_pair_train b131_pair_held b131_pair_corners b131_pair_support b131_pair_single b131_pair_top b131_pair_volume_trials b131_pair_volume_reason "
         "b131_second_pair_indices b131_second_pair_result b131_second_pair_volume_trials b131_second_pair_volume_reason b131_second_pair_support b131_second_pair_corners b131_second_pair_ms b131_second_pair_admitted "
         "b131_parent b131_parent_z_m b131_parent_h_m b131_crop_pass "
         "b131_crop_detect b131_crop_seg b131_children b131_coverage b131_child_pose b131_kpts "
         "b131_lower_points b131_upper_points b131_child_cad b131_child_contact b131_volume "
         "b131_iou b131_holdout_points b131_seam_both b131_seam_hits b131_extent_m b131_offset_m "
         "b131_partial_top_drawn b131_filtered_wires b131_overlap_retries b131_overlap_recovered "
         "b131_unverified_display b131_red_pairs b131_blue_pairs b131_component_masks b131_isolated_hidden b131_seam_pairs b131_seam_masks b131_pair_parent b131_pair_masks b131_filtered_px b131_scan_ms b131_scan_count b131_scan_rois b131_scan_added b131_scan_drawn b131_visible_hints "
         "b131_single_attempts b131_single_ready b131_single_drawn b131_single_checks "
         "b131_result b131_ms b131_local_attempts b131_local_queued b131_local_total_ms "
         "b131_view b131_view_color b131_view_z b131_band_step b131_material_band_layers "
         "b131_replaced_placeholders b131_capture_enqueued b131_capture_dropped layer_results").split()
PARENT = ("session stamp_ns sequence index seg_class box score geom_mask_source size_audit_median_z_m "
          "range_m pose_class geom_attempted geom_fit_input geom_plane_measured geom_fail_reason "
          "geom_cad_available coast_applied upper_evidence_level upper_evidence_reason "
          "b131_top_state span_lattice_cells size_reject_reason outline_mm supported_span_mm size_audit_top_veto "
          "size_audit_top_requested size_audit_clipped size_audit_span_rejects_top "
          "far_mask_reason far_mask_350 far_mask_200 far_mask_top_from_base "
          "far_mask_top_from_base_metrics far_mask_top_from_base_visible far_mask_quad far_mask_quad_iou "
          "far_mask_rectified_iou far_mask_distance_m far_mask_band_mm far_mask_rms_mm "
          "far_mask_inlier_fraction b128_metric_rect_reason b128_metric_rect_mask_iou "
          "b128_metric_rect_mask_coverage b128_metric_rect_plane_cover b128_metric_rect_foreign "
          "b128_metric_rect_budget b130_pnp_result b131_result layer_results").split()
MATCH = ("session stamp_ns sequence source index class score box pose matched iou coverage "
         "match_score seg_gap pose_gap reason").split()
LOCAL = ("session stamp_ns sequence index b131_local_source b131_local_class b131_local_box "
         "b131_local_roi b131_local_decode b131_local_kpts b131_local_reused b131_local_quad_iou "
         "b131_local_350 b131_local_200 b131_local_best_support b131_local_depth_pass b131_local_mask_pass "
         "b131_local_points b131_local_z_m b131_local_mask_fit b131_local_pnp b131_local_support "
         "b131_local_foreign b131_local_free b131_local_result range_m outcome").split()


def bucket(z):
    if not z or not math.isfinite(float(z)) or float(z) <= 0:
        return "unknown"
    v = float(z)
    for limit, label in [(1.5, "<1.5"), (2, "1.5-2"), (2.5, "2-2.5"), (3, "2.5-3")]:
        if v < limit:
            return label
    return "3-4" if v <= 4 else ">4"


def percentiles(data):
    data = sorted(data)
    return {f"p{q}": data[math.ceil(len(data)*q/100)-1] for q in (50, 95, 99)} if data else {}


def stream(path, errors):
    session = path.name
    try:
        with gzip.open(path, "rb") as f:
            for line in f:
                if b'"kind":"session"' in line or b'"kind": "session"' in line:
                    session = str(json.loads(line).get("start_unix_ns", session))
                if b"b53/frame" not in line or b"b54/trace/geometry" not in line:
                    continue
                msg = json.loads(line)
                if msg.get("topic") != TRACE:
                    continue
                rows = [(r["name"], dict(r["values"]), r.get("message", "")) for r in msg["rows"]]
                header = next((v for n, v, _ in rows if n == "b53/frame"), None)
                geom = next((v for n, v, _ in rows if n == GEOM), None)
                if header is not None and geom is not None:
                    yield session, msg["stamp_ns"], header, geom, rows
    except (OSError, EOFError, ValueError, KeyError) as e:
        errors.append(f"{path.name}: {e}")


def write_overview(path, stats, root):
    c = stats["counts"]
    raw = sum(1 for _ in (root/"frames").glob("frame_*/COMPLETE"))
    marks = root/"frames/marks.tsv"
    lines = [
        "NVWA B131 远景诊断",
        f"有效几何帧 {c['geometry_frames']}，完整 RGB-D 样本 {raw} 帧。",
        f"缺分割单块复核 {c.get('b131_single_attempts', 0)} 次，通过 {c.get('b131_single_ready', 0)} 次，显示 {c.get('b131_single_drawn', 0)} 次。",
        f"滤波 CAD 线框 {c.get('b131_filtered_wires', 0)} 个，重叠复核 {c.get('b131_overlap_retries', 0)} 次，进入几何恢复 {c.get('b131_overlap_recovered', 0)} 次。",
        f"双层大框分离新增 {c.get('b131_pair_masks', 0)} 个掩膜，塔卡片有无切换 {c.get('tower_transitions', 0)} 次。",
        f"分层候选中红 {c.get('b131_red_pairs', 0)} 对，蓝 {c.get('b131_blue_pairs', 0)} 对。连通区域补测新增 {c.get('b131_component_masks', 0)} 个待拟合掩膜。",
        f"隐藏孤立色块 {c.get('b131_isolated_hidden', 0)} 个。同色层缝候选 {c.get('b131_seam_pairs', 0)} 对，其中新增待拟合掩膜 {c.get('b131_seam_masks', 0)} 个。候选不计为实测。",
        f"独立 RGB-D 扫描找到 {c.get('b131_scan_count', 0)} 个候选，新增搜索区 {c.get('b131_scan_rois', 0)} 个，最终补显 {c.get('b131_scan_drawn', 0)} 个。",
        f"高框目标 {c['target_frames']} 帧，局部重推调度 {c['crop_frames']} 帧，找到子掩膜对 {c['pair_frames']} 帧。",
        f"双实例请求 {c.get('pair_shadow_requests', 0)} 帧，重推 {c.get('pair_shadow_crops', 0)} 帧，Detect 双匹配 {c.get('pair_shadow_matched', 0)} 帧，两层角点就绪 {c.get('pair_shadow_kpt_ready', 0)} 帧，独立验证通过 {c.get('pair_shadow_supported', 0)} 帧。低置信补层请求 {c.get('weak_pair_requests', 0)} 帧，通过 {c.get('weak_pair_verified', 0)} 帧。",
        f"裁片独立找回双层 {c.get('crop_discovered_pairs', 0)} 帧，通过验证 {c.get('crop_discovered_verified', 0)} 帧。",
        f"有当帧塔卡 {c.get('current_tower_frames', 0)} 帧，当前塔数变化 {c.get('current_count_transitions', 0)} 次。双层当帧补入 {c.get('pair_preview_admitted', 0)} 帧，联合拟合通过 {c.get('pair_contact_refit', 0)} 帧，其中补回某层独立拟合失败 {c.get('pair_independent_fit_recovered', 0)} 帧。",
        f"几何候选 {c['candidates']} 个，平面 {c['plane']} 个，CAD 可用 {c['cad']} 个，其中历史保持 {c['cad_coast']} 个。",
        f"画面中累计 L3 {c['b56_upper_verified_count']} 个，塔卡片 {c['tower_display_count']} 个，严格位姿 {c['tower_pose_valid_count']} 个。",
        f"抓帧队列累计丢弃的最大读数 {c.get('b131_capture_dropped_max', '未知')}。",
        "计数包含同一物体的多次观测。未提供人工真值，不能据此计算识别准确率。",
        "", "每帧复测结果",
    ]
    lines.extend(f"  {k}  {v}" for k, v in stats["results"].most_common())
    lines.append("新增层最终显示等级和去重结果")
    lines.extend(f"  {k}  {v}" for k, v in stats["layer_levels"].most_common())
    lines.append("独立局部复测（候选次数，非物理物体数）")
    lines.extend(f"  {k}  {v}" for k, v in stats["local_results"].most_common())
    if c["view_frames"]:
        lines.append(f"远景预览 {c['view_frames']} 帧，其中双层跨度通过 {c['pair_spans_frames']}，"
                     f"体积推断 {c['pair_inferred_frames']}，未分层 {c['unsplit_frames']}。均不计入实测塔。")
    if c["band_parent_frames"] or c["band_material_layers"] or c["replaced_placeholders"]:
        lines.append(f"宽带层缝检出于父框 {c['band_parent_frames']} 帧，材质路径跨度通过 {c['band_material_layers']} 层。"
                     f"局部复测替代同位推断或保持格 {c['replaced_placeholders']} 个。")
    lines.append("独立局部结果最终显示等级")
    lines.extend(f"  {k}  {v}" for k, v in stats["local_levels"].most_common())
    lines.append("局部 ROI 来源 / 关键点解码 / 复测结果")
    lines.extend(f"  {k}  {v}" for k, v in stats["local_roi_results"].most_common())
    lines.append("入队后的去向（按 ROI 来源分组，补充面证据不新增方块）")
    lines.extend(f"  {k}  {v}" for k, v in stats["local_outcomes"].most_common())
    lines.append("每帧裁剪提议结果（非逐候选拒因）")
    lines.extend(f"  {k}  {v}" for k, v in stats["proposal_results"].most_common())
    lines.append("逐候选平面后无 CAD 拒因（按类别/距离；CAD 包含历史保持）")
    for key, values in sorted(stats["class_range_m"].items()):
        fail = stats["class_range_failures"].get(key, {})
        fail_text = ", ".join(f"{k}={v}" for k, v in sorted(fail.items()) if k != "OK") or "无拒绝"
        lines.append(
            f"  {key}: candidate={values['candidates']} plane={values['plane']} "
            f"CAD={values['cad']} coast={values['cad_coast']} direct={values['cad_without_coast']} "
            f"post_plane_no_cad={values['post_plane_no_cad']} no_plane_no_cad={values['no_plane_no_cad']} "
            f"fail[{fail_text}]")
        detail = stats["class_range_details"].get(key, {})
        for field in ("far_mask_quad", "far_mask_350", "far_mask_200", "far_mask_top_from_base",
                      "size_reject_reason", "b128_metric_rect_reason"):
            if field in detail:
                counts_text = ", ".join(f"{k}={v}" for k, v in sorted(detail[field].items()))
                lines.append(f"    {field}: {counts_text}")
    lines.append("关联结果")
    lines.extend(f"  {k}  {v}" for k, v in stats["association"].most_common())
    lines.append("耗时分位数（毫秒）")
    lines.extend(f"  {k}  {v}" for k, v in stats["timing"].items())
    if marks.exists():
        lines.extend(["", "窗口手动标记（按键时间 ns、显示帧号、显示帧采集时间 ns）",
                      marks.read_text(encoding="utf-8", errors="replace")])
    for session, meta in stats["sessions"].items():
        lines.append(f"会话 {session}，保留序号 {meta['first']}–{meta['last']}，区间内缺号 {meta['sequence_gaps']}。")
    lines.extend(["", "缺号可能来自限频、过期、队列跳过或日志丢失。原始帧按事件采样。",
                  "详见 frames.csv、parents.csv、matches.csv、local.csv 和 summary.json。"])
    lines.extend("读取警告  "+e for e in stats["errors"])
    path.write_text("\n".join(lines)+"\n", encoding="utf-8")


def audit(root, output=None, start=0, end=None):
    trace = next((p for p in (root/"frames/trace", root/"trace") if p.is_dir()), root)
    files = [trace] if trace.is_file() else sorted(p for p in trace.glob("*.jsonl.gz") if not p.is_symlink())
    errors, seen, sequences = [], set(), defaultdict(set)
    counts, results, levels, matches = Counter(), Counter(), Counter(), Counter()
    local_results, local_levels = Counter(), Counter()
    local_roi_results, local_outcomes = Counter(), Counter()
    previous_tower = {}
    previous_current = {}
    bins, timings = defaultdict(Counter), defaultdict(list)
    failure_bins = defaultdict(Counter)
    proposal_results = Counter()
    detail_bins = defaultdict(lambda: defaultdict(Counter))
    with ExitStack() as stack:
        writers = {}
        if output:
            output.mkdir(parents=True, exist_ok=True)
            for name, fields in (("frames", FRAME), ("parents", PARENT), ("matches", MATCH), ("local", LOCAL)):
                f = stack.enter_context((output/(name+".csv")).open("w", encoding="utf-8-sig", newline=""))
                writers[name] = csv.DictWriter(f, fields, extrasaction="ignore")
                writers[name].writeheader()
        for path in files:
            for session, stamp, header, geom, rows in stream(path, errors):
                seq = int(geom["sequence"])
                if seq < start or (end is not None and seq > end):
                    continue
                key = session, stamp, seq
                if key in seen:
                    counts["duplicate_frames"] += 1
                    continue
                seen.add(key)
                sequences[session].add(seq)
                ids = dict(session=session, stamp_ns=stamp, sequence=seq)
                frame = {**header, **geom, **ids}
                counts["geometry_frames"] += 1
                if frame.get("tower_display_count", "").isdigit():
                    present = int(frame["tower_display_count"]) > 0
                    last = previous_tower.get(session)
                    if last and last[0]+1 == seq and last[1] != present:
                        counts["tower_transitions"] += 1
                    previous_tower[session] = seq, present
                if "tower_display_count" in frame:
                    current = sum(v == "true" for k, v in header.items() if k.startswith("tower_card_current_"))
                    frame["tower_current_cards"] = current
                    last = previous_current.get(session)
                    if last and last[0]+1 == seq and last[1] != current:
                        counts["current_count_transitions"] += 1
                    previous_current[session] = seq, current
                    counts["current_tower_frames"] += current > 0
                counts["pair_preview_admitted"] += header.get("b131_pair_admitted") == "true"
                counts["pair_independent_fit_recovered"] += header.get("b131_pair_independent_fit_missing") == "true"
                counts["pair_contact_refit"] += header.get("b131_pair_contact_refit") == "true"
                pair_states = header.get("b131_pair_roi", "").split(",")
                counts["pair_scale_retry_layers"] += sum(
                    state in ("PAIR_SCALE_RETRY", "PAIR_SCALE_RECOVERED") for state in pair_states)
                counts["pair_scale_recovered_layers"] += pair_states.count("PAIR_SCALE_RECOVERED")
                counts["pair_scale_recovered_and_verified_frames"] += (
                    "PAIR_SCALE_RECOVERED" in pair_states and
                    header.get("b131_result") in ("CURRENT_RGBD_PAIR", "SHADOW_PAIR_SUPPORTED"))
                counts["pair_reused_roi_layers"] += pair_states.count("PAIR_GLOBAL_MASK_KPT8")
                counts["no_pose_frames"] += geom.get("pose_count") == "0"
                counts["no_input_seg_frames"] += header.get("seg_total") == "0"
                counts["target_frames"] += int(header.get("b131_parent", -1)) >= 0
                counts["crop_frames"] += header.get("b131_crop_pass") == "true"
                counts["pair_frames"] += header.get("b131_children") in ("CURRENT_LOCAL_MASK_PAIR", "PAIR_DET_SEG")
                if header.get("b131_proposal") in ("RAW_SEG_PAIR", "RAW_WEAK_SEG_PAIR", "CROP_SEG_PAIR", "GLOBAL_CROP_SEG_PAIR"):
                    counts["weak_pair_requests"] += header.get("b131_proposal") == "RAW_WEAK_SEG_PAIR"
                    counts["weak_pair_verified"] += header.get("b131_proposal") == "RAW_WEAK_SEG_PAIR" and \
                        header.get("b131_result") in ("SHADOW_PAIR_SUPPORTED", "CURRENT_RGBD_PAIR")
                    if header.get("b131_proposal") == "CROP_SEG_PAIR":
                        counts["crop_discovered_pairs"] += 1
                        counts["crop_discovered_verified"] += header.get("b131_result") in (
                            "SHADOW_PAIR_SUPPORTED", "CURRENT_RGBD_PAIR")
                    counts["pair_shadow_requests"] += 1
                    counts["pair_shadow_crops"] += header.get("b131_crop_pass") == "true"
                    counts["pair_shadow_matched"] += header.get("b131_children") == "PAIR_DET_SEG"
                    corners = header.get("b131_kpts", "").split(",")
                    counts["pair_shadow_kpt_ready"] += len(corners) == 2 and all(
                        part.isdigit() and int(part) >= 4 for part in corners)
                    counts["pair_shadow_supported"] += header.get("b131_result") in ("SHADOW_PAIR_SUPPORTED", "CURRENT_RGBD_PAIR")
                counts["authorized_frames"] += header.get("execution_authorized") == "true"
                for k in ("b56_upper_verified_count", "tower_display_count", "tower_pose_valid_count"):
                    counts[k] += int(header.get(k, 0))
                for k in ("geometry_skipped", "geometry_expired", "geometry_errors", "b131_capture_dropped"):
                    if k in frame:
                        counts[k+"_max"] = max(counts[k+"_max"], int(frame[k]))
                for k in ("geometry_ms", "geometry_age_ms", "b131_scan_ms", "b131_ms", "b131_local_total_ms", "roi_stage_ms"):
                    if frame.get(k) not in (None, "--"):
                        timings[k].append(float(frame[k]))
                results[header.get("b131_result", "NO_TRACE_FIELD")] += 1
                proposal_results[header.get("b131_proposal") or "NO_TRACE_FIELD"] += 1
                for k in ("b131_local_attempts", "b131_local_queued", "b131_single_attempts", "b131_single_ready", "b131_single_drawn",
                          "b131_partial_top_drawn", "b131_filtered_wires", "b131_overlap_retries", "b131_overlap_recovered",
                          "b131_component_masks", "b131_red_pairs", "b131_blue_pairs", "b131_isolated_hidden", "b131_seam_pairs", "b131_seam_masks", "b131_pair_masks", "b131_scan_count", "b131_scan_rois", "b131_scan_added", "b131_scan_drawn"):
                    if k in header:
                        counts[k] += int(header[k])
                parents, boxes, primary, layers = {}, {}, {}, []
                local_rows, outcomes = [], {}
                view = header.get("b131_view")
                if view in ("UNSPLIT", "PAIR_INFERRED", "PAIR_SPANS"):
                    counts["view_frames"] += 1
                    counts[view.lower()+"_frames"] += 1
                counts["band_parent_frames"] += header.get("b131_band_step") == "true"
                frame["b131_material_band_layers"] = sum(
                    v.get("b131_band_step") == "true" and v.get("b130_seam_result") == "CURRENT_PARTIAL"
                    for _, v, _ in rows)
                frame["b131_replaced_placeholders"] = sum(int(v.get("b131_replaced_placeholders", 0))
                                                           for _, v, _ in rows)
                counts["band_material_layers"] += frame["b131_material_band_layers"]
                counts["replaced_placeholders"] += frame["b131_replaced_placeholders"]
                for name, v, message in rows:
                    if name == GEOM+"_audit":
                        parents.setdefault(v["index"], v)
                    elif name == GEOM+"_seg_input":
                        boxes[v["index"]] = v
                    elif name == "b131/association":
                        matches[v["source"]+"/"+message] += 1
                        if output:
                            writers["matches"].writerow({**v, **ids, "reason": message})
                    elif name.startswith("b54/b131_local/"):
                        result = v.get("b131_local_result", "UNKNOWN")
                        local_results[result] += 1
                        roi = v.get("b131_local_roi", "LEGACY")
                        decode = v.get("b131_local_decode", "UNKNOWN")
                        local_roi_results[f"{roi}/{decode}/{result}"] += 1
                        local_rows.append((name.rsplit("/", 1)[-1], v))
                    elif message == "B131_LOCAL_RGBD_DISPLAY_ONLY":
                        tier = v.get("upper_evidence_level", v.get("geometry_use", "UNRATED"))
                        local_levels[tier] += 1
                        outcome = tier
                        if "b130_pnp_face_evidence_for" in v:
                            outcome = "FACE_UPDATE"
                        elif "b130_pnp_conflict_row" in v:
                            outcome = "CONFLICT"
                        local_outcomes[v.get("b131_local_roi", "LEGACY")+"/"+outcome] += 1
                        if "b131_local_index" in v:
                            outcomes[v["b131_local_index"]] = outcome
                    elif v.get("b130_stack_source") == "B131_RAW_PARENT":
                        tier = v.get("upper_evidence_level", v.get("geometry_use", "UNRATED"))
                        levels[tier] += 1
                        layers.append(v["b130_stack_layer"]+"="+tier)
                    elif "size_audit_median_z_m" in v and "span_lattice_cell" not in v:
                        primary.setdefault(name.rsplit("/", 1)[-1], v)
                if output:
                    for index, values in local_rows:
                        writers["local"].writerow({**values, **ids, "index": index,
                            "range_m": bucket(values.get("b131_local_z_m")),
                            "outcome": outcomes.get(index, "")})
                frame["layer_results"] = "|".join(layers)
                if output:
                    writers["frames"].writerow(frame)
                for i, a in parents.items():
                    row = {**boxes.get(i, {}), **primary.get(i, {}), **a, **ids}
                    row["range_m"] = bucket(row.get("size_audit_median_z_m"))
                    if i == header.get("b131_parent"):
                        row.update(b131_result=header.get("b131_result", ""), layer_results=frame["layer_results"])
                    cad, coast = a.get("geom_cad_available") == "true", a.get("coast_applied") == "true"
                    group_key = a["seg_class"]+"/"+row["range_m"]
                    group = bins[group_key]
                    plane = a.get("geom_plane_measured") == "true"
                    # Keep frame-level events separate from candidate-level post-plane failures.
                    if plane and not cad:
                        failure_bins[group_key][a.get("geom_fail_reason") or "UNKNOWN"] += 1
                        for field in ("far_mask_quad", "far_mask_350", "far_mask_200",
                                      "far_mask_top_from_base",
                                      "size_reject_reason", "b128_metric_rect_reason"):
                            value = row.get(field, "")
                            if value not in ("", "--"):
                                detail_bins[group_key][field][value] += 1
                    for c in (counts, group):
                        c["candidates"] += 1
                        c["plane"] += plane
                        c["post_plane_no_cad"] += plane and not cad
                        c["no_plane_no_cad"] += not plane and not cad
                        c["cad"] += cad
                        c["cad_coast"] += cad and coast
                        c["cad_without_coast"] += cad and not coast
                    if output:
                        writers["parents"].writerow(row)
    if not seen:
        errors.append("No geometry records found. Check console.log and frames/trace/capture_status.log.")
    stats = dict(files=[p.name for p in files], errors=errors, counts=counts,
                 sessions={s: dict(first=min(q), last=max(q), sequence_gaps=max(q)-min(q)+1-len(q))
                           for s, q in sequences.items()}, results=results, layer_levels=levels,
                 association=matches, class_range_m=bins,
                 class_range_failures=failure_bins, class_range_details=detail_bins,
                 proposal_results=proposal_results,
                 local_results=local_results, local_levels=local_levels,
                 local_roi_results=local_roi_results, local_outcomes=local_outcomes,
                 timing={k: percentiles(v) for k, v in timings.items()})
    if output:
        write_overview(output/"诊断总结.txt", stats, root)
        (output/"summary.json").write_text(json.dumps(stats, indent=2, ensure_ascii=False)+"\n", encoding="utf-8")
    return stats


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--out", type=Path)
    p.add_argument("--start", type=int, default=0)
    p.add_argument("--end", type=int)
    args = p.parse_args()
    result = audit(args.root, args.out, args.start, args.end)
    print(json.dumps(result, indent=2, ensure_ascii=False))
    raise SystemExit(1 if result["errors"] else 0)
