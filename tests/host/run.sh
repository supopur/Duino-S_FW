#!/bin/sh
# Host unit tests for firmware modules that have no hardware dependencies.
# usage: tests/host/run.sh        (needs a C compiler: cc / clang / gcc)
set -e
ROOT=$(cd "$(dirname "$0")/../.." && pwd)
OUT=${TMPDIR:-/tmp}/f407plc-host-tests
mkdir -p "$OUT"
CC=${CC:-cc}
CFLAGS="-std=c11 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-sanitize-recover=all -I$ROOT/Core/Inc"
fail=0
run() {
    name=$1; shift
    echo "== $name"
    $CC $CFLAGS "$@" -o "$OUT/$name" -lm && "$OUT/$name" || fail=1
}
run test_eth_link_wd "$ROOT/tests/host/test_eth_link_wd.c" "$ROOT/Core/Src/eth_link_wd.c"
run test_num_fmt     "$ROOT/tests/host/test_num_fmt.c"     "$ROOT/Core/Src/num_fmt.c"
run test_ds18b20_bus "$ROOT/tests/host/test_ds18b20_bus.c" "$ROOT/Core/Src/ds18b20_bus.c"
run test_us_clock    "$ROOT/tests/host/test_us_clock.c"
run test_mara_prot    "$ROOT/tests/host/test_mara_prot.c"    "$ROOT/Core/Src/mara_crypto.c"
run test_mara_prot_v2 "$ROOT/tests/host/test_mara_prot_v2.c" "$ROOT/Core/Src/mara_crypto.c"
run test_mara_crypto "$ROOT/tests/host/test_mara_crypto.c" "$ROOT/Core/Src/mara_crypto.c"
run test_modbus_rtu  "$ROOT/tests/host/test_modbus_rtu.c"  "$ROOT/Core/Src/modbus_rtu.c"
run test_net_parse   "$ROOT/tests/host/test_net_parse.c"   "$ROOT/Core/Src/net_parse.c"
run test_mara_vm     "$ROOT/tests/host/test_mara_vm.c"     "$ROOT/Core/Src/mara_vm.c"
run test_tz          "$ROOT/tests/host/test_tz.c"          "$ROOT/Core/Src/tz.c" "$ROOT/Core/Src/mara_vm.c"
run test_http_auth   "$ROOT/tests/host/test_http_auth.c"   "$ROOT/Core/Src/http_auth.c" "$ROOT/Core/Src/mara_crypto.c"
run test_unit_cfg_ext "$ROOT/tests/host/test_unit_config_ext.c" "$ROOT/Core/Src/mara_crypto.c"
[ $fail -eq 0 ] && echo "ALL HOST TESTS PASSED" || { echo "HOST TESTS FAILED"; exit 1; }
