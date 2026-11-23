#!/bin/bash
# Two-transmitter test: HackRF replay (target, E3 5665 MHz at the 500 m level) + real drone on a neighbouring channel.
#   bench/cotest.sh ref            target alone (drone off): reference SNR + video sync
#   bench/cotest.sh <label>        drone on, e.g. "R1 25mW 0.5m": drone alone, then drone + target
# Results: logs/hackrf_cal.jsonl (pluto_band labels "cotest ...") and logs/cotest.log (summary lines).
set -u
cd "$(dirname "$0")/.."                # repo root
LABEL="$1"
FILE=captures/fpv_2026-11-12/E3_500mW_2m_clean17s_x3.cs8
TXARGS="-f 5665000000 -s 20000000 -x 45 -a 1 -R"
GAIN=50
BG=bg_cotest

tx_on()  { (timeout 60 hackrf_transfer -t $FILE $TXARGS > logs/cotest_tx.log 2>&1 &); sleep 3; }
tx_off() { pkill -INT hackrf_transfer; sleep 2; }
video()  {  # ~10 s headless live decode -> sync share per update
  MPLBACKEND=Agg timeout 10 python3 src/pluto_video_live.py --gain $GAIN 2>/dev/null | grep -o "sync [0-9]* %\|NO FIELD" |
    awk '{ if ($1=="NO") s=0; else s=$2; n++; t+=s; if (s>=90) g++ } END { printf "video: %d updates, mean sync %.0f %%, clean (>=90 %%) %d/%d\n", n, t/n, g, n }'
}

pkill -INT hackrf_transfer 2>/dev/null; sleep 1
if [ "$LABEL" = "ref" ]; then
  python3 src/pluto_band.py --label $BG --gain $GAIN | head -1 | sed 's/^/background (all off): /'
  tx_on
  python3 src/pluto_band.py --label "cotest ref target" --gain $GAIN --bg $BG | head -1 | sed 's/^/target alone: /'
  V=$(video); echo "$V"; tx_off
  echo "$(date +%T) ref: $V" >> logs/cotest.log
  exit
fi
D=$(python3 src/pluto_band.py --label "cotest $LABEL drone" --gain $GAIN --bg $BG | head -1)
echo "drone alone: $D"
tx_on
B=$(python3 src/pluto_band.py --label "cotest $LABEL both" --gain $GAIN --bg $BG | head -1)
echo "drone+target: $B"
# real SINR: target power (both minus drone-alone band) against the drone-alone band (noise + interference)
SINR=$(python3 - "$D" "$B" <<'EOF'
import re, sys, math
d = float(re.search(r"band\s+(-?[\d.]+)", sys.argv[1]).group(1))
b = float(re.search(r"band\s+(-?[\d.]+)", sys.argv[2]).group(1))
s = 10 ** (b / 10) - 10 ** (d / 10)
print(f"SINR {10 * math.log10(s / 10 ** (d / 10)):.1f} dB (target {10 * math.log10(s):.1f} dBFS vs drone-alone band {d:.1f})" if s > 0 else "SINR < 0 dB")
EOF
)
echo "$SINR"; B="$B | $SINR"
V=$(video); echo "$V"; tx_off
echo "$(date +%T) $LABEL | drone: $D | both: $B | $V" >> logs/cotest.log
