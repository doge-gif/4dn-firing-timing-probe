import csv, sys
M=[tuple(map(float,x[:3])) for x in csv.reader(open('/home/subaru/projects/4dn-firing-timing-probe/CLONE_MAP.csv')) if x and x[0][0].isdigit()]
def mapadv(rpm,cyl):
    if rpm<=M[0][0]: return M[0][1+cyl]
    for a,b in zip(M,M[1:]):
        if a[0]<=rpm<=b[0]: return a[1+cyl]+(b[1+cyl]-a[1+cyl])*(rpm-a[0])/(b[0]-a[0])
    return M[-1][1+cyl]
def bins(p, step=1000, top=9700):
    rows=[]
    for x in csv.reader(open(p)):
        if not x or not x[0][0].isdigit() or float(x[2])<=0: continue
        rows.append((int(x[1]),60e6/float(x[2]),float(x[3])))
    rows=[r for r in rows if r[1]<top]
    out={}
    for lo in range(0,10000,step):
        for cyl in (0,1):
            e=[r[2]-mapadv(r[1],cyl) for r in rows if r[0]==cyl and lo<=r[1]<lo+step]
            if e: out[(lo,cyl)]=(sum(e)/len(e),max(e,key=abs),len(e))
    return out
if __name__=="__main__":
    for p in sys.argv[1:]:
        b=bins(p); print(p.split('/')[-1])
        for lo in range(0,10000,1000):
            s=f"  {lo:>4}-{lo+999:<5}"
            for cyl in (0,1):
                if (lo,cyl) in b: m,w,n=b[(lo,cyl)]; s+=f"  cyl{cyl} {m:+6.2f} / {w:+6.2f} (n={n:3d})"
            print(s)
