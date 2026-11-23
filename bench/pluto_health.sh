#!/bin/sh
# Log Pluto health every 3 s to a CSV, alongside a df_live.py run (both can run at once).
# Usage: bench/pluto_health.sh logs/pluto_health_<name>.csv [samples, default 400 = 20 min]
# Columns: laptop time, Pluto uptime s, AD9361 temp m°C, XADC temp raw (°C = (raw - 2219) * 0.123),
# vccint, vccaux, vccpint, vccoddr raw (V = raw * 0.732e-3), RSSI RX1, RSSI RX2, gain RX1, gain RX2,
# AD9361 regs 0x170-0x178 (0x170-0x173 = quadrature-tracking phase/gain corrections, one pair per RX channel;
# they dither by 1 LSB normally and ramp when the tracking walks away, see docs/plans/prototype_plan.md "Cold-start test").
out=${1:?output csv}
n=${2:-400}
sshpass -p analog ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ServerAliveInterval=5 root@192.168.2.1 "
D=/sys/bus/iio/devices; P=\$D/iio:device0; X=\$D/iio:device1; F=/sys/kernel/debug/iio/iio:device0/direct_reg_access
i=0
while [ \$i -lt $n ]; do
  l=\"\$(cut -d' ' -f1 /proc/uptime),\$(cat \$P/in_temp0_input),\$(cat \$X/in_temp0_raw)\"
  for v in voltage0_vccint voltage1_vccaux voltage3_vccpint voltage5_vccoddr; do l=\"\$l,\$(cat \$X/in_\${v}_raw)\"; done
  l=\"\$l,\$(cut -d' ' -f1 \$P/in_voltage0_rssi),\$(cut -d' ' -f1 \$P/in_voltage1_rssi)\"
  l=\"\$l,\$(cut -d' ' -f1 \$P/in_voltage0_hardwaregain),\$(cut -d' ' -f1 \$P/in_voltage1_hardwaregain)\"
  for r in 0x170 0x171 0x172 0x173 0x174 0x175 0x176 0x177 0x178; do echo \$r > \$F; l=\"\$l,\$(cat \$F)\"; done
  echo \"\$l\"; i=\$((i+1)); sleep 3
done" 2>/dev/null | while IFS= read -r line; do echo "$(date +%T.%3N),$line"; done > "$out"
