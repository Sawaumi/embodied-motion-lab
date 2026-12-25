"""Sagittal point mass, two massless extensible supports. SI, stdlib only."""

import sys
TRACK = '--no-track' not in sys.argv
G,M,H,X,T=9.81,70,.98,.24,1.6
def smooth(u):
    u=min(1,max(0,u))
    return u**3*(10-15*u+6*u*u)

def sample(t,start,dip,land,step,load):
    D=T-start
    u=max(0,(t-start)/D)
    b=u*(1-u)
    x=X*smooth(u)
    v=30*X*b*b/D
    a=60*X*b*(1-2*u)/D**2
    h=H-dip*64*b**3
    w=-dip*192*b*b*(1-2*u)/D
    j=-dip*384*b*((1-2*u)**2-b)/D**2
    p=x-h*a/(G+j)
    # Sagittal model starts on one support, with the other foot unloaded.
    r=X/step*smooth((t-land)/load)
    off=p-r*step
    P=brake=drive=0
    for fraction,foot in ((1-r,off),(r,step+off)):
        fz=M*(G+j)*fraction
        fx=fz*(x-foot)/h
        power=fx*v+fz*w
        P+=power
        drive+=max(0,power)
        brake+=max(0,-power)
    assert abs(P-M*(a*v+(G+j)*w))<1e-8
    return x,v,a,h,w,j,p,r,off,P,drive,brake

def evaluate(args,n=80,report=False):
    start,dip,land,step,load=args

    score=.03*(step/.40)**2
    pos=neg=0
    rows=[]
    for i in range(n+1):
        t=T*i/n
        row=sample(t,*args)
        x,v,a,h,w,j,p,r,off,P,drive,brake=row
        if not (-.075<=off<=.135 and G+j>0 and abs(a)<.55*(G+j)):return None
        # Both forces point toward CoM. Friction bound for each loaded foot.
        if max(abs(x-off),abs(x-off-step) if r else 0)>.55*h:return None
        err=.55+X*smooth(t/T)-x-.55
        score+=T/n*(TRACK*(err/.12)**2+.08*(off/.08)**2+.1*(j/2)**2+
                    (drive/60)**2+.5*(brake/60)**2)
        pos+=drive*T/n
        neg+=brake*T/n
        rows.append(row)
    if report:
        print('score, positive J, negative magnitude J',score,pos,neg)
        print('t x v a height_mm p load% support_W gravity_W')
        for i,(x,v,a,h,w,j,p,r,off,P,*_) in enumerate(rows):
            if i%(n//16)==0:
                print(' '.join(f'{z:.3f}' for z in (i*T/n,x,v,a,(h-H)*1000,p,r*100,P,-M*G*w)))
    return score

if __name__=='__main__':
    results=[]
    for start in (0,.1,.2,.3,.4,.5):
        for mm in range(-4,21,2):
            for land in (.7,.8,.9,1.):
                for step in (.26,.30,.35,.40,.45):
                    for load in (.4,.6,.8):
                        if land+load>T:continue
                        args=start,mm/1000,land,step,load
                        cost=evaluate(args)
                        if cost is not None:results.append((cost,args))
    for name,valid in [('free',lambda s,d,l,k,r:True),('level',lambda s,d,l,k,r:d==0),
                       ('wait',lambda s,d,l,k,r:s>=l-.40-1e-8)]:
        feasible=[v for v in results if valid(*v[1])]
        if not feasible:print(name,'none');continue
        cost,args=min(feasible)
        print(name,args)
        assert evaluate(args,800,True) is not None



