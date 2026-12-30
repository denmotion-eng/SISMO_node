import re,sys
A=re.compile(rb"\x1b\[[0-9;]*[A-Za-z]")
R=re.compile(r"PULSE (\d+) tick (\d+) local (-?\d+) frac (\d+) ns utc (-?\d+) on 1")
t0,t1=int(sys.argv[2]),int(sys.argv[3])
pts=[]
for ln in A.sub(b"",open(sys.argv[1],"rb").read()).decode("ascii","replace").splitlines():
    m=R.search(ln)
    if m:
        loc=int(m.group(3))+int(m.group(4))/1000; utc=int(m.group(5))+int(m.group(4))/1000
        if t0<=utc<t1: pts.append((loc,utc-loc))
# receiver offset (utc - local) relative to a straight line at the rate of the first 16 s
x0,d0=pts[0]; x1,d1=pts[16]; r=(d1-d0)/(x1-x0)
for i in range(0,len(pts),25):
    x,d=pts[i]; print(f"{(x-x0)/1e6:6.0f} s  receiver off its start rate by {d-(d0+r*(x-x0)):8.2f} us")
