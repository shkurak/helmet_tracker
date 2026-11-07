# record the D stream for N s with yaw and pan
import serial,time,glob,re,sys
N=float(sys.argv[1]); out=sys.argv[2]
s=serial.Serial(glob.glob('/dev/ttyACM*')[0],115200,timeout=0.05); time.sleep(0.2); s.read(5000)
s.write(b'D\n'); t0=time.time(); buf=''; rows=[]
while time.time()-t0<N:
    buf+=s.read(5000).decode(errors='replace')
    while '\n' in buf:
        line,buf=buf.split('\n',1)
        m=re.search(r'pitch\s+([-+\d.]+)\s+tiltcmd\s+([-+\d.]+)\s+yaw\s+([-+\d.]+)\s+pan\s+([-+\d.]+)',line)
        if m: rows.append((time.time()-t0,)+tuple(float(g) for g in m.groups()))
s.write(b'D\n'); time.sleep(0.3); s.read(5000)
open(out,'w').write('t,pitch,tiltcmd,yaw,pan\n'+''.join(','.join(f'{v:.3f}' for v in r)+'\n' for r in rows))
print(len(rows),'rows ->',out)
