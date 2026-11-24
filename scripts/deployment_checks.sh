#!/usr/bin/env bash
# Source from launch/preflight scripts; no writes or hardware control.
die(){ echo "Preflight: $*" >&2; exit 1; }
require_file(){ [[ -f "$1" && -r "$1" && -s "$1" ]] || die "Missing/unreadable file: $1"; }
require_exec(){ [[ -x "$1" ]] || die "Missing executable: $1"; }
check_bool(){ [[ "$1" == true || "$1" == false ]] || die "Expected true or false, got $1"; }
check_radius(){ python3 -c 'import sys,math; r=float(sys.argv[1]); sys.exit(0 if math.isfinite(r) and .03<=r<=.25 else 1)' "$1" || die "Measured Mustika radius must be 0.03..0.25 m"; }
check_optional_hash(){
  if [[ -f "$1" ]];then
    sha256sum --check --strict "$1" || die "Checksum failed: $1"
  else
    echo "WARN: no export checksum: $1" >&2
  fi
}
check_role_domain(){
  [[ "${ROS_DOMAIN_ID:-}" =~ ^(0|[1-9][0-9]{0,2})$ ]] || die "Set ROS_DOMAIN_ID explicitly for $1 (different domains for BR/TR)"
  (( ROS_DOMAIN_ID <= 101 )) || die "Use ROS_DOMAIN_ID 0..101"
  export ROS_DOMAIN_ID
  echo "$1 ROS_DOMAIN_ID=$ROS_DOMAIN_ID; verify the other robot uses a different domain"
}
check_tr_model(){
  local model="$1" device="$2" classes="$3"
  [[ "$device" == CPU ]] || die "TR must use OpenVINO CPU"
  [[ "$classes" =~ ^[1-9][0-9]{0,2}$ ]] && (( classes <= 128 )) || die "TR class_count must be 1..128"
  [[ "$model" == *.xml ]] || die "TR model must be an OpenVINO XML"
  require_file "$model"
  require_file "${model%.xml}.bin"
  check_optional_hash "${model%.xml}.sha256"
}
