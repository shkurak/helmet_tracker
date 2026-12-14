#!/bin/sh
# Helmet boot service (user, 25 Nov 2026): scan mode with the radio buttons on the OSD, started by
# systemd (src/helmet-scan.service) when the Pi powers up, so a replug needs nothing else. Waits for the Pluto, takes
# its usb: address from iio_info (it can change after a replug) and the newest azimuth curve, then runs head_app scan.
#   install:  sudo cp src/helmet-scan.service /etc/systemd/system/ && sudo systemctl daemon-reload
#             sudo systemctl enable --now helmet-scan
#   watch:    journalctl -u helmet-scan -f          stop (before any other head_app run): sudo systemctl stop helmet-scan
cd "$(dirname "$0")/.." || exit 1
n=0
until URI=$(iio_info -s 2>/dev/null | grep -o 'usb:[0-9.]*' | head -1) && [ -n "$URI" ]; do
    [ $n -eq 0 ] && echo "waiting for the Pluto"
    n=1
    sleep 2
done
# the curve files of the current cal (head_curve_<date>_<time>.json), not the old _sw0 / _sw1 / _switch ones
CAL=$(ls cal/head_curve_[0-9]*_[0-9][0-9][0-9][0-9].json 2>/dev/null | sort | tail -1)
[ -n "$CAL" ] || { echo "no cal/head_curve_<date>_<time>.json"; exit 1; }
# the elevation curve of the same cal (head_el_<date>_<time>.json): elevation in the lock, every 2nd update
EL=$(echo "$CAL" | sed 's/head_curve_/head_el_/')
ELARGS=""
[ -f "$EL" ] && ELARGS="--el-cal $EL --el-every 2" || EL=none
# helmet_scan.args (optional, next to src/, not in git): more head_app options, one line, after these ones so they win,
# e.g. "--brg-avg 1 --el-avg 1" for no smoothing. Change it, then: sudo systemctl restart helmet-scan
EXTRA=$(cat helmet_scan.args 2>/dev/null)
# If --pluto-snr is configured in helmet_scan.args, ensure pluto_snr_arm is running on the PlutoSky R2 (192.168.2.1)
case " $EXTRA " in
    *" --pluto-snr "*)
        PLUTO_HOST=$(echo "$EXTRA" | sed -n 's/.*--pluto-snr[[:space:]]\+\([^[:space:]:]*\).*/\1/p')
        PLUTO_HOST=${PLUTO_HOST:-192.168.2.1}
        if [ -x src/pluto_snr/pluto_snr_arm ] && command -v sshpass >/dev/null 2>&1; then
            echo "waiting for Pluto RNDIS $PLUTO_HOST"
            w=0
            until ping -c1 -W1 "$PLUTO_HOST" >/dev/null 2>&1 || [ $w -ge 15 ]; do
                w=$((w + 1))
                sleep 1
            done
            echo "deploying/starting pluto_snr on $PLUTO_HOST"
            sshpass -p analog scp -O -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
                src/pluto_snr/pluto_snr_arm "root@${PLUTO_HOST}:/tmp/pluto_snr" || true
            sshpass -p analog ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null \
                "root@${PLUTO_HOST}" 'killall pluto_snr 2>/dev/null || true; nohup /tmp/pluto_snr --port 5800 --pipe >/tmp/pluto_snr.log 2>&1 </dev/null &' 2>/dev/null || true
            sleep 0.5
        fi
        ;;
esac
# If --switch-sp4t is set in helmet_scan.args, drop the legacy 3-antenna cascaded switch flags
SWARGS="--switch-rx1 17 --switch-az 24 --el-ctrl 0"
case " $EXTRA " in
    *" --switch-sp4t "*) SWARGS="" ;;
esac
echo "Pluto $URI, curve $CAL, elevation $EL, extra: ${EXTRA:-none}"
exec python3 -u src/head_app.py scan --uri "$URI" --cal "$CAL" $ELARGS --panel /dev/serial0 \
    $SWARGS --gain 56 --brg-avg 3 --imu $EXTRA
