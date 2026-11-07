# usage: pan_send.py "cmd1" "cmd2" ...   (each followed by a pause; "wN" = wait N s)
import serial, sys, time
s = serial.Serial(__import__('glob').glob('/dev/ttyACM*')[0], 115200, timeout=0.2)
time.sleep(0.3); s.read(4000)
for c in sys.argv[1:]:
    if c.startswith('w') and c[1:].replace('.','').isdigit():
        time.sleep(float(c[1:])); continue
    s.write((c + '\n').encode()); print('>', c)
    t = time.time()
    while time.time() - t < 2.5:
        r = s.read(4000).decode(errors='replace')
        if r: print(r, end='')
s.write(b'?\n'); time.sleep(0.3); print(s.read(4000).decode(errors='replace'), end='')
