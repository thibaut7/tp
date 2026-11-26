#!/bin/bash
cd "$(dirname "$0")"

for i in 1 2 3 4; do
  ./forward.sh
  ./left_or_right.sh left
done
