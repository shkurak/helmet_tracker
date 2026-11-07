# 0 -> 360 -> 0 with the encoder stream; prints a table and a linear fit of encoder vs steps
import serial,time,re
s=serial.Serial(__import__('glob').glob('/dev/ttyACM*')[0],115200,timeout=0.2); time.sleep(0.3); s.read(5000)
def cmd(c,wait=0.5):
    s.write((c+'\n').encode()); time.sleep(wait); return s.read(20000).decode(errors='replace')
cmd('e1'); cmd('g 0',4); cmd('z')
s.write(b'M\n'); buf=''
for c in ('g 360','g 0'):
    s.write((c+'\n').encode()); t=time.time()
    while time.time()-t<15: buf+=s.read(5000).decode(errors='replace')
s.write(b'M\n'); time.sleep(0.3); s.read(5000)
pts=[(float(a),float(b)) for a,b in re.findall(r'steps (-?[\d.]+)\s+enc (-?[\d.]+)',buf)]
print(len(pts),'samples, fails',sum(1 for p in pts if p[1]<0))
pts=[p for p in pts if p[1]>=0]
for st,en in pts[::4]: print(f'{st:7.1f} {en:7.1f}')
u=[pts[0][1]]
for (_,x),(_,y) in zip(pts,pts[1:]): u.append(u[-1]+((y-x+180)%360-180))
n=len(pts); sx=sum(p[0] for p in pts); sy=sum(u); sxx=sum(p[0]**2 for p in pts); sxy=sum(p[0]*v for p,v in zip(pts,u))
k=(n*sxy-sx*sy)/(n*sxx-sx*sx); c=(sy-k*sx)/n
res=[v-(k*p[0]+c) for p,v in zip(pts,u)]
print('encoder span %.1f deg; slope enc/steps %.4f; residual max %.2f rms %.2f deg'%(max(u)-min(u),k,max(abs(r) for r in res),(sum(r*r for r in res)/n)**.5))
