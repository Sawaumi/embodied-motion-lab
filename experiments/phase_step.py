"""Forward-axis illustration of a right step. Metres and seconds. No external packages."""

T, H, N = 1., .065, 12


def ease(u):
    u = max(0., min(1., u))
    return u**3 * (10 - 15*u + 6*u*u)


def foot(t, x):
    landing, lift, swing = x[:3]
    u = max(0., min(1., (t-lift)/swing))
    return landing*ease(u), 64*H*u**3*(1-u)**3


def body(t, x):
    # Cubic COM travel with fixed initial speed and free terminal speed.
    _,_,_,end,speed = x
    a, b = 3*end-speed, speed-2*end  # T = 1, initial velocity zero
    return a*t*t+b*t**3, 2*a*t+3*b*t*t, 2*a+6*b*t


def evaluate(x, v, detail=False, n=N):
    L, lift, swing, end, speed = x
    land = lift+swing
    # Fixed time horizon. Account for the changing time scale of each phase.
    cost = ((lift-.22)/.10)**2 + ((swing-.38)/.14)**2 + ((L-.28)/.19)**2
    cost += 0.25*((speed-v)/.2)**2
    # Exact integrated squared horizontal velocity of the quintic foot path.
    cost += .7*(10/7)*L*L/swing
    peak_gap = peak_over = 0.
    for start, duration in [(0.,lift),(lift,swing),(land,T-land)]:
        for i in range(n+1):
            t = start + duration*i/n
            dt = duration/n * (.5 if i in (0,n) else 1)
            c,dc,ddc = body(t,x)
            # Prescribed load share with a 10 cm sole margin on either side.
            load = .5*(1-ease(t/lift)) if t<lift else .65*ease((t-land)/.16)
            center = load*L if t>=land else 0.
            pressure = c - .90/9.81*ddc
            over = max(0.,abs(pressure-center)-.10)
            # Ball travels forward. Remaining reach from the moving body is 14 cm.
            arm = v*t-c
            gap = max(0.,arm-.14)
            peak_gap, peak_over = max(peak_gap,gap), max(peak_over,over)
            cost += dt*((arm/.042)**2+(gap/.004)**2+(over/.006)**2+
                        (ddc/1.4)**2+(dc/.65)**2+9*(load-.5)**2)
    return (cost,peak_gap,peak_over) if detail else cost


def optimize(v):
    # Joint pattern search, including a coupled step that preserves landing time.
    bounds = [(.12,.48),(.10,.32),(.25,.55),(.02,.37),(0.,.57)]
    x = [.28,.22,.38,.20,.24]
    def score(y):
        if any(not lo<=z<=hi for z,(lo,hi) in zip(y,bounds)):
            return float('inf')
        if y[1]+y[2]>.82 or 1.875*y[0]/y[2]>1.8:
            return float('inf')
        return evaluate(y,v)
    dirs = [[int(i==j) for i in range(5)] for j in range(5)]
    dirs += [[0,1,-1,0,0],[0,0,0,1,2],[1,0,0,.5,1]]
    for h in [.04,.02,.01,.005,.0025,.00125]:
        for _ in range(30):
            choices = [x]+[[a+s*h*b for a,b in zip(x,d)] for d in dirs for s in (-1,1)]
            best = min(choices,key=score)
            if best == x:
                break
            x=best
    return x


if __name__=='__main__':
    for v in (.18,.24,.30):
        x = optimize(v)
        L,lift,swing,end,speed = x
        cost,gap,over = evaluate(x,v,True,600)
        print(f'v={v} lift={lift:.4f} land={lift+swing:.4f} L={L:.4f} '
              f'body={end:.4f} vfoot={1.875*L/swing:.3f} '
              f'gap={gap*1000:.2f}mm support excess={over*1000:.2f}mm')
        assert 1.875*L/swing<=1.8
        for frame in range(61):
            t=frame/60
            z,h=foot(t,x)
            if t<=lift or t>=lift+swing:
                assert h<1e-10 and abs(z-(0 if t<=lift else L))<1e-10
