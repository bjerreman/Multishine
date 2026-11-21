#!/usr/bin/env bash
# Copyright (C) 2026 Nigzel / Bjerreman. SPDX-License-Identifier: GPL-3.0-or-later OR GPL-2.0-only
# Host-only tests for offline/bba/nic_enc28j60.c (driver + simulated ENC28J60 + sdnet).
set -euo pipefail
d=$(cd "$(dirname "$0")" && pwd)
cc_bin="${CC:-cc}"
out="${TMPDIR:-/private/tmp}/enc28j60-host-tests"; mkdir -p "$out"
src=("$d/nic_enc28j60.c" "$d/../net/sdnet.c" "$d/tests/enc28j60_host_test.c")
def=(-DSDNET_SOCK_PAYLOAD=1472)        # UDP echo up to 1400 bytes
"$cc_bin" -std=gnu99 -O2 -Wall -Wextra -Werror "${def[@]}" -I"$d" "${src[@]}" -o "$out/t"; "$out/t"
"$cc_bin" -std=gnu99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -Wall -Wextra -Werror "${def[@]}" -I"$d" "${src[@]}" -o "$out/t_asan"; "$out/t_asan"
# the same with the datasheet dummy-byte rule (MAC/MII registers only)
"$cc_bin" -std=gnu99 -O2 -Wall -Wextra -Werror "${def[@]}" -DENC28J60_DUMMY_DATASHEET -I"$d" "${src[@]}" -o "$out/t_ds"; "$out/t_ds"
"$cc_bin" -std=gnu99 -O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined \
    -Wall -Wextra -Werror "${def[@]}" -DENC28J60_DUMMY_DATASHEET -I"$d" "${src[@]}" -o "$out/t_ds_asan"; "$out/t_ds_asan"
printf 'enc28j60 host tests passed.\n'
