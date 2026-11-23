#!/bin/sh
# Unattended "cold start" of the Pluto without unplugging it (the laptop can't cut USB power without root):
# stop the HackRF, put the AD9361 to sleep (ENSM), wait until it stops cooling, reboot the Pluto, then start
# pluto_health.sh + df_live.py at once and the HackRF CW (gain 47 + amp) from the phone, as in the 22 Oct cold test.
# The Zynq stays on while the AD9361 sleeps, so the board doesn't get as cold as unplugged.
# The AD9361 temp sensor freezes in sleep: every 2 min the chip is put in alert for 2 s to read it.
# Usage: bench/cold_cycle.sh <name> [qtrack 1|0, default 1] [max cooling min, default 60]
#   qtrack 0 turns the RX quadrature tracking off right after boot (tests the "freeze" option).
# Output: logs/cold_cycle_<name>.log (cooling curve, steps), logs/pluto_health_<name>.csv, logs/df_live_<name>.out,
# df_live label "cable pad20 phone cw g47 amp <name>".
name=${1:?name}
qtrack=${2:-1}
maxmin=${3:-60}
cd "$(dirname "$0")/.."                # repo root
log=logs/cold_cycle_$name.log
S="sshpass -p analog ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=5 root@192.168.2.1"
P=/sys/bus/iio/devices/iio:device0
X=/sys/bus/iio/devices/iio:device1
ADB="$HOME/Android/Sdk/platform-tools/adb -s ${PHONE:-192.168.0.103:5555}"
say() { echo "$(date +%T) $*" | tee -a "$log"; }

$ADB shell am start -n mavicfinder.hackrftx/.MainActivity --es tx stop >/dev/null 2>&1 && say "hackrf stopped" || say "adb FAILED"
timeout 10 $S "echo sleep > $P/ensm_mode" 2>/dev/null && say "ad9361 sleep" || { say "ssh FAILED"; exit 1; }

# Cool until the AD9361 drops < 0.5 °C in 10 min, or maxmin.
best=999999; since=0; t=0
while [ $t -lt $maxmin ]; do
  r=$(timeout 15 $S "echo alert > $P/ensm_mode; sleep 2; echo \$(cat $P/in_temp0_input) \$(cat $X/in_temp0_raw); echo sleep > $P/ensm_mode" 2>/dev/null)
  say "t=${t}min ad9361_mC zynq_raw: $r"
  a=${r%% *}
  if [ -n "$a" ] && [ "$a" -lt $((best - 500)) ]; then best=$a; since=0; else since=$((since + 2)); fi
  [ $since -ge 10 ] && break
  sleep 118; t=$((t + 2))
done

say "rebooting pluto"
timeout 10 $S "reboot" >/dev/null 2>&1
sleep 15
i=0; until timeout 2 ping -c1 -W1 192.168.2.1 >/dev/null 2>&1; do i=$((i + 1)); [ $i -gt 120 ] && { say "pluto not back"; exit 1; }; sleep 1; done
until timeout 5 $S true 2>/dev/null; do sleep 1; done
say "pluto up: $(timeout 5 $S "cut -d' ' -f1 /proc/uptime; cat $P/in_temp0_input" 2>/dev/null | tr '\n' ' ')"
if [ "$qtrack" = 0 ]; then
  timeout 5 $S "echo 0 > $P/in_voltage_quadrature_tracking_en; cat $P/in_voltage_quadrature_tracking_en" 2>/dev/null | sed 's/^/qtrack now /' | tee -a "$log"
fi

bench/pluto_health.sh "logs/pluto_health_$name.csv" 500 &
timeout 1600 python src/df_live.py --fc 5819.0 --tone 0.35 --search 0.2 --gain 50 --count 2600 \
  --label "cable pad20 phone cw g47 amp $name" > "logs/df_live_$name.out" 2>&1 &
sleep 4
$ADB shell am start -n mavicfinder.hackrftx/.MainActivity --es tx cw --ei gain 47 --ez amp true >/dev/null 2>&1 \
  && say "hackrf cw g47 amp on" || say "hackrf start FAILED"
wait
say "done"
