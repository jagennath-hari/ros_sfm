#!/usr/bin/env bash
# Sourced by run.sh. Downloads only the selected public recording and calibration.
sfm_dataset_catalog="$(dirname -- "${BASH_SOURCE[0]}")/../sfm_bringup/sfm_bringup/rtk_sequences.tsv"

rtk_dataset_row() {
  local row trial identifier rest
  while IFS= read -r row; do
    [[ "$row" == \#* || -z "$row" ]] && continue
    IFS=$'\t' read -r trial identifier rest <<< "$row"
    if [[ "$1" == "$trial" || "$1" == "$identifier" ]]; then printf '%s\n' "$row"; return; fi
  done < "$sfm_dataset_catalog"
  return 2
}

list_rtk_datasets() {
  local trial identifier sequence title duration bytes rest
  printf '%-8s %-26s %-22s %-9s %s\n' 'Trial' 'Dataset' 'Recording' 'Bag time' 'Download (bytes)'
  while IFS=$'\t' read -r trial identifier sequence title duration bytes rest; do
    [[ "$trial" == \#* || -z "$trial" ]] && continue
    printf '%-8s %-26s %-22s %-9s %s\n' "$trial" "$identifier" "$title" "$duration" "$bytes"
  done < "$sfm_dataset_catalog"
}

download_rtk_slam() (
  set -euo pipefail
  local destination="$2" row trial identifier sequence title duration bag_bytes bag_sha metadata_bytes metadata_sha
  row="$(rtk_dataset_row "$1")" || { echo "Unknown dataset: $1" >&2; exit 2; }
  IFS=$'\t' read -r trial identifier sequence title duration bag_bytes bag_sha metadata_bytes metadata_sha <<< "$row"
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
  fetch "$dataset_url/ros2/$sequence/$sequence.db3?download=true" \
    "$destination/bag/$sequence.db3" "$bag_bytes" "$bag_sha"
  fetch "$dataset_url/ros2/$sequence/metadata.yaml?download=true" \
    "$destination/bag/metadata.yaml" "$metadata_bytes" "$metadata_sha"
  fetch "https://raw.githubusercontent.com/Willyzw/rtk-slam-eval/$calibration_revision/calib/calib.yaml" \
    "$destination/calib.yaml" 1088 \
    5122c12b6fff44cf6ebea2e41f9ad80e1d24b342dce3e6966e69f8ebf63bb9c7
  cat > "$destination/SOURCE.txt" <<ATTRIBUTION
RTK-SLAM Dataset — Wei Zhang, Vincent Ress, David Skuddis, Uwe Soergel, Norbert Haala
University of Stuttgart. License: CC BY 4.0.
https://huggingface.co/datasets/Willyzw/rtk-slam-dataset
Dataset revision: $dataset_revision
Calibration: https://github.com/Willyzw/rtk-slam-eval/tree/$calibration_revision
Sequence: $title ($sequence). Recording size: $bag_bytes bytes.
Released camera timestamps already include the camera/IMU timing correction.
ATTRIBUTION
)
