# open-loop pan jogs at several accelerations; compare IMU yaw with step count at each stop
import serial,time,glob,re,sys
s=serial.Serial(glob.glob('/dev/ttyACM*')[0],115200,timeout=0.05); time.sleep(0.2); s.read(5000)
def cmd(c): s.write((c+'\n').encode())
for c in ['e1','z','h 1']: cmd(c); time.sleep(0.3)
time.sleep(2); s.read(20000)
cmd('D'); buf=''; rows=[]; t0=time.time()
def run(sec):
    global buf
    end=time.time()+sec
    while time.time()<end:
        buf+=s.read(5000).decode(errors='replace')
        while '\n' in buf:
            line,buf=buf.split('\n',1)
            m=re.search(r'yaw\s+([-+\d.]+)\s+pan\s+([-+\d.]+)',line)
            if m: rows.append((time.time()-t0,float(m.group(1)),float(m.group(2))))
run(1); y0=rows[-1][1]
accs=[float(a) for a in sys.argv[1:]] or [1000,2000]
for a in accs:
    cmd(f'a {a:g}'); run(0.5)
    for j in ['j 90','j -180','j 90']:
        cmd(j); run(2.5)
        t,y,p=rows[-1]
        print(f'a {a:5.0f}  {j:7s} -> pan {p:+7.2f}  yaw {y-y0:+7.2f}  diff {y-y0-p:+5.2f}')
cmd('D'); time.sleep(0.3); s.read(5000)
cmd('a 500')
open('accel_check.csv','w').write('t,yaw,pan\n'+''.join(f'{a:.3f},{b},{c}\n' for a,b,c in rows))
