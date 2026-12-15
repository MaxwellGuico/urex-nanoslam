#!/bin/sh
# Two simulated drones run the real main/team_task.c with 20% radio loss, and
# the real laptop/team_receive.py records them. Takes about 70 s.
#   sh sim/firmware_host/run.sh [python]
set -e
here=$(cd "$(dirname "$0")" && pwd); root=$(cd "$here/../.." && pwd); py=${1:-python3}
out=$(mktemp -d)
for slot in 0 1; do
    ${CC:-cc} -std=gnu11 -O2 -Wall -DCONFIG_TEAMMERGE_SLOT=$slot -DSELFTEST_BIN="\"$root/main/team_selftest.bin\"" \
        -I"$here/stubs" -I"$root/main" -I"$root/config" -I"$root/components/teammerge/include" -I"$root/components/teammerge" \
        -I"$root/components/nanoslam" -I"$root/components/nanoslam/icp" -I"$root/components/nanoslam/ls-slam" \
        "$here/drone_host.c" "$root/main/team_task.c" "$root"/components/teammerge/*.c \
        "$root/components/nanoslam/scan.c" "$root/components/nanoslam/icp/icp_line.c" -lm -lpthread -o "$out/drone$slot"
done
"$py" -u "$root/laptop/team_receive.py" --port 5909 --out "$out/rec" >"$out/receive.log" 2>&1 &
rx=$!
"$out/drone0" 0.2 400 >"$out/drone0.log" & a=$!
"$out/drone1" 0.2 400 15 >"$out/drone1.log" & b=$!
wait $a; wait $b
kill $rx; wait $rx || true
grep -v "^[0-9]" "$out/receive.log" | sed -n "2,3p;20,21p;60,61p"
"$py" "$root/laptop/team_receive.py" --replay "$out/rec/packets.bin"
grep -h "SELF-TEST" "$out"/drone?.log
echo "logs and pictures: $out"
