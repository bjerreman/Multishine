#!/usr/bin/env bash
# Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later
# Host test of nic_scan (place classification, pick order, no writes to memory cards) with the real W5x00 / ENC28J60 probes.
set -euo pipefail
d=$(cd "$(dirname "$0")" && pwd)
cc_bin="${CC:-cc}"
out="${TMPDIR:-/private/tmp}/nic-scan-tests"; mkdir -p "$out"
src=("$d/nic_scan.c" "$d/nic_w5x00.c" "$d/nic_enc28j60.c" "$d/../net/sdnet.c" "$d/tests/nic_scan_host_test.c")
"$cc_bin" -std=gnu99 -O2 -Wall -Wextra -Werror -I"$d" "${src[@]}" -o "$out/t"; "$out/t"
"$cc_bin" -std=gnu99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined -Wall -Wextra -Werror -I"$d" "${src[@]}" -o "$out/t_asan"; "$out/t_asan"
