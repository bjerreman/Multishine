#!/usr/bin/env bash
# Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
# Host-only tests for nic_w5x00 (driver + simulated W5500 / W6100 + scripted network + sdnet).
set -euo pipefail
d=$(cd "$(dirname "$0")" && pwd)
cc_bin="${CC:-cc}"
out="${TMPDIR:-/private/tmp}/w5x00-host-tests"; mkdir -p "$out"
src=("$d/nic_w5x00.c" "$d/../net/sdnet.c" "$d/tests/w5x00_host_test.c")
defs=(-DSDNET_SOCK_PAYLOAD=1472)       # UDP echo up to 1400 bytes needs socket slots that large
"$cc_bin" -std=gnu99 -O2 -Wall -Wextra -Werror "${defs[@]}" -I"$d" "${src[@]}" -o "$out/t"; "$out/t"
"$cc_bin" -std=gnu99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -Wall -Wextra -Werror "${defs[@]}" -I"$d" "${src[@]}" -o "$out/t_asan"; "$out/t_asan"
# immediate transfers only (no DMA bounce buffer compiled in)
"$cc_bin" -std=gnu99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -Wall -Wextra -Werror "${defs[@]}" -DW5X00_DMA_BUF=0 -I"$d" "${src[@]}" -o "$out/t_nodma"; "$out/t_nodma"
printf 'w5x00 host tests passed.\n'
