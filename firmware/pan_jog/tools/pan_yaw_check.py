# jog the pan open loop and log IMU yaw alongside the pan position
import serial,time,glob,re
s=serial.Serial(glob.glob('/dev/ttyACM*')[0],115200,timeout=0.05); time.sleep(0.2); s.read(5000)
def cmd(c): s.write((c+'\n').encode())
for c in ['e1','z','h 1']: cmd(c); time.sleep(0.3)
time.sleep(2); s.read(20000)
cmd('D'); t0=time.time(); buf=''; rows=[]
plan=[(1,'j 30'),(4,'j -60'),(8,'j 30'),(11,None)]
i=0
while True:
    t=time.time()-t0
    if i<len(plan) and t>=plan[i][0]:
        if plan[i][1] is None: break
        cmd(plan[i][1]); i+=1
    buf+=s.read(5000).decode(errors='replace')
    while '\n' in buf:
        line,buf=buf.split('\n',1)
        m=re.search(r'yaw\s+([-+\d.]+)\s+pan\s+([-+\d.]+)',line)
        if m: rows.append((t,float(m.group(1)),float(m.group(2))))
cmd('D'); time.sleep(0.3); s.read(5000)
y0=rows[0][1]
for t,y,p in rows[::5]: print(f'{t:5.1f}  pan {p:+6.1f}  yaw change {y-y0:+6.1f}')
