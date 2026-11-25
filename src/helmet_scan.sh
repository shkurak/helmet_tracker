#!/bin/sh
# Helmet boot service (user, 25 Nov 2026): scan mode with the radio buttons on the OSD flight controller, started by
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
echo "Pluto $URI, curve $CAL"
exec python3 -u src/head_app.py scan --uri "$URI" --cal "$CAL" --panel /dev/serial0 \
    --switch-rx1 17 --switch-az 24 --el-ctrl 0 --gain 56
