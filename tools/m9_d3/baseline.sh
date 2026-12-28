#!/bin/bash
set -eo pipefail
find tools/calibration output/m9-d{1,1.1,2} ~/ESO-m9-d0/src docs/m9_d{1,2}*report.md docs/m9_c2_k_m0_seal.md ~/ESO-m9-d0/docs/m9_d0_shadow_report.md '/mnt/c/Users/LENOVO/Desktop/新建 XLS 工作表.xls' ~/px4-hil-artifacts/m9-c2-k-m0-seal-20261227-1206/raw/params-final.json -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum
