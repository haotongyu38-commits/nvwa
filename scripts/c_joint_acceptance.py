"""Desktop acceptance is deliberately tiered; no topic-only fusion PASS."""
def assess(sensor_counts, vision_rc=None, live=None, physical=None, streams=None, window_seconds=None):
    required=("rgb","depth","imu","raw_lio","lidar")
    missing=[k for k in required if sensor_counts.get(k,0)<2]
    rates={"rgb":10,"depth":10,"imu":50,"raw_lio":5,"lidar":5}
    unstable=[]
    if streams is not None:
        for k,min_hz in rates.items():
            s=streams.get(k,{})
            if (s.get("arrival_hz") or 0)<min_hz or (s.get("window_span_s") or 0)<.8*(window_seconds or 0) or s.get("end_gap_s",99)>.5:
                unstable.append(k)
    else: unstable=list(required)
    l1={"status":"PASS" if not missing and not unstable and vision_rc==0 else "NOT_RUN" if vision_rc is None else "FAIL",
        "missing_streams":missing,"unstable_streams":unstable,"vision_rc":vision_rc,"scope":"concurrent sensor/vision transport only"}
    l2={"status":"NOT_RUN","reason":"NO_LIVE_FUSION_EVIDENCE"}
    if live is not None:
        total=live.get("rgb_total",0)
        valid=live.get("rgb_valid",0)
        covered=valid/total if total>0 and 0<=valid<=total else None
        l2={"status":"FAIL","coverage":covered,"reason":"COVERAGE_OR_EVIDENCE_INSUFFICIENT"}
        if live.get("calibration_valid") is not True:
            l2.update(status="NOT_RUN",reason="CALIBRATION_UNKNOWN")
        elif l1["status"]=="PASS" and total>=30 and covered is not None and covered>=.9 and live.get("spatial_valid",0)>0 and live.get("healthy_at_end") is True and live.get("wait_p95_ms",float("inf"))<=150:
            l2.update(status="PASS",reason="LIVE_BOUNDED_FUSION")
    # Physical certification requires independent real observations and review.
    # No automated runtime check or synthetic fixture may issue this PASS.
    l3={"status":"NOT_RUN","reason":"INDEPENDENT_PHYSICAL_REFERENCE_REQUIRED"}
    if physical is not None:
        l3={"status":"REVIEW_REQUIRED","reason":"INDEPENDENT_REPORT_REQUIRES_HUMAN_VERIFICATION"}
    return {"L1_concurrent":l1,"L2_live_fusion":l2,"L3_spatial_accuracy":l3}
