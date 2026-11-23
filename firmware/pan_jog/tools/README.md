# pan_jog bench tools

Small scripts used on 7 Nov 2026 to test the head through the `pan_jog` firmware. All of them open the first
`/dev/ttyACM*` at 115200. Results and what they showed are in `docs/hardware/helmet_wiring.md`.

| Script | What it does |
|---|---|
| `pan_send.py "cmd" ... ` | Send firmware commands one by one and print the replies; `wN` waits N s. E.g. `pan_send.py e1 "h 1" w2 "h 2"` |
| `rec_tilt.py N out.csv` | Record the `D` debug stream for N s: t, pitch, tilt command. Prints moments with motion |
| `rec_pan.py N out.csv` | Record the `D` stream for N s: t, pitch, tilt command, yaw, pan |
| `pan_yaw_check.py` | Open-loop pan jogs with yaw logged: checks the IMU heading against the step count (and its sign) |
| `accel_check.py [a ...]` | Jogs +90 / −180 / +90 at each acceleration (default 1000 2000); leaves a at 500 afterwards, set it back with `a 1000` and compares IMU yaw with steps: lost-step check. Hold or tape the base |
| `enc_turn.py` | 0 → 360 → 0 with the MT6701 stream; table and linear fit of encoder vs steps |

Typical runs:

```
python3 tools/pan_send.py e1 z "h 1" w2 "h 2"     # driver on, zero, tilt hold, pan hold
python3 tools/rec_pan.py 30 run.csv                # record while turning the base
python3 tools/pan_send.py "h 1" "g 0"              # pan hold off, back to centre
```

Flash by cable: `arduino-cli compile --upload -p /dev/ttyACM0 --fqbn esp32:esp32:esp32c3:CDCOnBoot=cdc,PartitionScheme=no_fs firmware/pan_jog`
(needs `wifi_secrets.h`: copy `wifi_secrets.example.h`). Over Wi-Fi: send `U`, then
`espota.py -i <ip> -a <OTA_PASS> -f <build>/pan_jog.ino.bin` from the same network (see docs/hardware/helmet_wiring.md).
(after a reboot the driver is off and the servo has no pulse).
