import math, sys
MOUNT = (0.130, -0.040, math.pi/2.0)
def load(path):
    rows=[]
    for ln in open(path):
        p=[x for x in ln.strip().split(',') if x]
        if len(p)<2: continue
        try: vals=[float(x) for x in p]
        except ValueError: continue
        rs=sorted(v for v in vals[1:] if math.isfinite(v))
        if rs: rows.append((math.radians(vals[0]), rs[len(rs)//2]))
    return rows
def to_field(rows, pose):
    cm,sm=math.cos(MOUNT[2]),math.sin(MOUNT[2])
    c,s=math.cos(pose[2]),math.sin(pose[2])
    out=[]
    for a,r in rows:
        if not math.isfinite(r) or r<0.28 or r>3.40: continue
        px,py=r*math.cos(a),r*math.sin(a)
        bx=cm*px-sm*py+MOUNT[0]; by=sm*px+cm*py+MOUNT[1]; by=-by
        out.append((pose[0]+c*bx-s*by, pose[1]+s*bx+c*by))
    return out
rows=load(sys.argv[1]); pose=(2.80,1.81,math.radians(-179.2))
pts=to_field(rows,pose)
ins=[p for p in pts if 0<=p[0]<=3.02 and 0<=p[1]<=2.00]
print('usable %d, inside field %d'%(len(pts),len(ins)))
near_n=sum(1 for p in ins if p[1]>1.90); near_s=sum(1 for p in ins if p[1]<0.10)
near_e=sum(1 for p in ins if p[0]>2.92); near_w=sum(1 for p in ins if p[0]<0.10)
print('on north y>1.90: %d | south y<0.10: %d | east x>2.92: %d | west x<0.10: %d'%(near_n,near_s,near_e,near_w))
mid=[p for p in ins if 0.3<p[0]<2.7 and 0.3<p[1]<1.7]
print('mid-field %d, e.g. %s'%(len(mid), ['(%.2f,%.2f)'%p for p in mid[:6]]))
