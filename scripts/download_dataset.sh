#!/usr/bin/env bash
# Sourced by run.sh. Downloads only the selected public recording and calibration.
download_rtk_slam() (
  set -euo pipefail
  local destination="$1"
  command -v curl >/dev/null || { echo 'curl is required for dataset downloads' >&2; exit 2; }
  command -v flock >/dev/null || { echo 'flock (util-linux) is required' >&2; exit 2; }
  mkdir -p -- "$destination/bag"
  exec 9>"$destination/.download.lock"
  flock 9
  local dataset_revision=87619d2da3f345109b9a2b0d3a192a8596b4d2d3
  local calibration_revision=f2921a58caf5a87c1f4f73b48c6f2a5e35f92924
  local dataset_url="https://huggingface.co/datasets/Willyzw/rtk-slam-dataset/resolve/$dataset_revision"
  fetch() {
    local url="$1" target="$2" expected_bytes="$3" expected_sha="$4"
    local partial="$target.part"
    if [[ -f "$target" && $(stat -c %s -- "$target") -eq "$expected_bytes" ]]; then
      if [[ $(sha256sum -- "$target" | cut -d ' ' -f 1) == "$expected_sha" ]]; then
        printf 'Using verified cached file: %s\n' "$target"
        return
      fi
    fi
    if [[ -f "$partial" && $(stat -c %s -- "$partial") -ge "$expected_bytes" ]]; then
      if [[ $(stat -c %s -- "$partial") -eq "$expected_bytes" && $(sha256sum -- "$partial" | cut -d ' ' -f 1) == "$expected_sha" ]]; then
        mv -f -- "$partial" "$target"
        return
      fi
      rm -f -- "$partial"
    fi
    local have=0 available
    if [[ -f "$partial" ]]; then have=$(stat -c %s -- "$partial"); fi
    available=$(df -PB1 -- "$destination" | awk 'NR==2 {print $4}')
    if (( available < expected_bytes-have+1073741824 )); then
      echo "Insufficient download space under $destination. Use --data-dir on a larger disk." >&2
      exit 2
    fi
    printf 'Downloading %s (%s bytes; resume supported)\n' "$target" "$expected_bytes"
    curl --fail --location --retry 5 --retry-delay 3 --continue-at - --output "$partial" "$url"
    [[ $(stat -c %s -- "$partial") -eq "$expected_bytes" ]] || { echo "Incomplete download: $partial" >&2; exit 1; }
    [[ $(sha256sum -- "$partial" | cut -d ' ' -f 1) == "$expected_sha" ]] || { echo "Checksum mismatch: $partial" >&2; exit 1; }
    mv -f -- "$partial" "$target"
  }
  fetch "$dataset_url/ros2/construction_seq2/construction_seq2.db3?download=true" \
    "$destination/bag/construction_seq2.db3" 10656112640 \
    9e808703a57d7be6afa6a37abb8f5d65c6566f71f4864cd4c24cb01f6ab82af5
  fetch "$dataset_url/ros2/construction_seq2/metadata.yaml?download=true" \
    "$destination/bag/metadata.yaml" 1930 \
    2cc6cb1e4a53b2d1c371499e489582b88737b1dbce79f01df4b6c811e43db8ff
  fetch "https://raw.githubusercontent.com/Willyzw/rtk-slam-eval/$calibration_revision/calib/calib.yaml" \
    "$destination/calib.yaml" 1088 \
    5122c12b6fff44cf6ebea2e41f9ad80e1d24b342dce3e6966e69f8ebf63bb9c7
  cat > "$destination/SOURCE.txt" <<ATTRIBUTION
RTK-SLAM Dataset — Wei Zhang, Vincent Ress, David Skuddis, Uwe Soergel, Norbert Haala
University of Stuttgart. License: CC BY 4.0.
https://huggingface.co/datasets/Willyzw/rtk-slam-dataset
Dataset revision: $dataset_revision
Calibration: https://github.com/Willyzw/rtk-slam-eval/tree/$calibration_revision
Sequence: Construction Hall 2. Recording size: 10,656,112,640 bytes.
Released camera timestamps already include the camera/IMU timing correction.
ATTRIBUTION
)
