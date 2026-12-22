#!/usr/bin/env bash
# Downloads sequences of the SeDAR dataset and unpacks them into <data>/seq<N>.
#
# SeDAR is copyright of the Centre for Vision, Speech and Signal Processing, University of Surrey. It may be used
# for ACADEMIC PURPOSES ONLY, and publications that use it must cite (https://www.cvssp.org/data/sedar/license.txt):
#   O. Mendez, S. Hadfield, N. Pugeault, R. Bowden, "SeDAR: Reading Floorplans Like a Human - Using Deep Learning
#   to Enable Human-Inspired Localisation", International Journal of Computer Vision, 2019.
#   O. Mendez, S. Hadfield, N. Pugeault, R. Bowden, "SeDAR - Semantic Detection and Ranging: Humans can localise
#   without LiDAR, can robots?", IEEE International Conference on Robotics and Automation (ICRA), 2018.
#
# Usage: fetch_data.sh <data> [sequence ...]     sequences 0-5, default 0 (2.1 GB; the others 1.1-1.6 GB)
set -euo pipefail
data=${1:?usage: fetch_data.sh <data> [sequence ...]}
shift
[ $# -gt 0 ] || set -- 0
for s in "$@"; do
  case "$s" in
    0) name=train ;;
    [1-5]) name=test$s ;;
    *) echo "no sequence $s" >&2; exit 2 ;;
  esac
  if [ -n "$(find "$data/seq$s" -name '*.bag' 2>/dev/null)" ]; then echo "seq$s: already there"; continue; fi
  mkdir -p "$data/seq$s"
  # resumes a partial download; the server refuses to resume a complete one, so accept it if it is intact
  curl -fL -C - -o "$data/$name.tar.gz" "https://www.cvssp.org/data/sedar/$name.tar.gz" || gzip -t "$data/$name.tar.gz"
  tar xzf "$data/$name.tar.gz" -C "$data/seq$s"
done
