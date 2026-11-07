# record the D stream for N s, save CSV, summarise oscillation after fast moves
import serial,time,glob,re,sys
N=float(sys.argv[1]) if len(sys.argv)>1 else 15
out=sys.argv[2] if len(sys.argv)>2 else 'tilt_rec.csv'
s=serial.Serial(glob.glob('/dev/ttyACM*')[0],115200,timeout=0.05); time.sleep(0.2); s.read(5000)
s.write(b'D\n'); t0=time.time(); buf=''; rows=[]
while time.time()-t0<N:
    buf+=s.read(5000).decode(errors='replace')
    while '\n' in buf:
        line,buf=buf.split('\n',1)
        m=re.search(r'pitch\s+([-+\d.]+)\s+tiltcmd\s+([-+\d.]+)',line)
        if m: rows.append((time.time()-t0,float(m.group(1)),float(m.group(2))))
s.write(b'D\n'); time.sleep(0.3); s.read(5000)
open(out,'w').write('t,pitch,tiltcmd\n'+''.join(f'{a:.3f},{b},{c}\n' for a,b,c in rows))
print(len(rows),'rows ->',out)
# print compact trace where something happens
for i,(t,p,c) in enumerate(rows):
    if abs(p)>0.4 or (i and abs(c-rows[i-1][2])>0.3): print(f'{t:6.2f} pitch {p:+6.1f} cmd {c:+6.1f}')
