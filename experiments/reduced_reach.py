"""Compare full and reduced coordinates for the same fixed-contact problem."""
from math import acos, atan2, cos, degrees, sin, sqrt
from contact_trajectory import (
    N, FRAMES, FEET, SCALE, START, targets, errors, step, linear_solve, sample
)

TIMES = [(k+1)/N for k in range(N)]


def expand(root, u):
    x, y, b = root
    px, py = targets(u)[:2]
    dx, dy = px-x-.54*sin(b), py-y-.54*cos(b)
    # Use the branch matching START. acos raises for unreachable candidates.
    elbow = acos((dx*dx+dy*dy-.32**2-.33**2)/(2*.32*.33))
    arm = b+atan2(dy,dx)-atan2(.33*sin(elbow),.32+.33*cos(elbow))
    q = [x,y,b,arm,elbow]
    for fx,fy in FEET:
        dx,dy = fx-x,y-fy
        knee = acos((dx*dx+dy*dy)/(2*.44**2)-1)
        q.extend([atan2(dx,dy)+knee/2,knee])
    return q


def residuals(poses, include_elbow=True):
    out = []
    prev2 = prev = START
    for q in poses:
        for j, scale in enumerate(SCALE):
            if j == 4 and not include_elbow:
                continue
            out.extend([(q[j]-START[j])/scale, (q[j]-prev[j])/scale,
                        sqrt(3)*(q[j]-2*prev[j]+prev2[j])/scale])
        prev2, prev = prev, q
    return out


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def decode(z):
    return [expand(z[3*i:3*i+3],u) for i,u in enumerate(TIMES)]


def reduced(include_elbow):
    # Feasible starting guess for this particular path, not a constraint.
    z = [v for t in TIMES for v in (0.,.86,.38*t*t*(3-2*t))]
    def evaluate(z):
        return residuals(decode(z),include_elbow)
    for _ in range(60):
        r = evaluate(z)
        cols = []
        for j in range(len(z)):
            p = z.copy()
            p[j] += 1e-7
            cols.append([(a-b)/1e-7 for a,b in zip(evaluate(p),r)])
        dz = linear_solve([[dot(a,b) for b in cols] for a in cols],
                          [-dot(a,r) for a in cols])
        if max(map(abs,dz)) < 1e-7:
            return decode(z)
        for i in range(24):
            trial = [a+b*0.5**i for a,b in zip(z,dz)]
            try:
                rt = evaluate(trial)
            except ValueError:
                continue
            if dot(rt,rt) < dot(r,r):
                z = trial
                break
        else:
            raise RuntimeError('No feasible descent step')
    raise RuntimeError('Iteration limit')


def full():
    poses = [START.copy() for _ in TIMES]
    for _ in range(40):
        if step(poses,TIMES,True) < 1e-9:
            return poses
    raise RuntimeError('Iteration limit')


if __name__ == '__main__':
    direct, ik, dropped = full(), reduced(True), reduced(False)
    for label, poses in [('direct',direct),('IK',ik),('IK without elbow terms',dropped)]:
        r = residuals(poses)
        peak = max(max(errors(q,u)) for q,u in zip(poses,TIMES))
        print(label,'full cost',dot(r,r),'node peak mm',peak)
        print('hip forward cm, lean deg, elbow deg')
        for q in poses:
            print('  %.5f %.5f %.5f'%(100*q[0],degrees(q[2]),degrees(q[4])))
        assert peak < .001
    diff = max(abs(a-b)/s for p,q in zip(direct,ik) for a,b,s in zip(p,q,SCALE))
    print('max normalized difference',diff)
    assert diff < 1e-5
    knots = [START]+ik
    peak = 0
    for frame in range(N*FRAMES+1):
        u = frame/(N*FRAMES)
        i = min(int(u*N),N-1)
        root = sample(knots,i,u*N-i)[:3]
        peak = max(peak,*errors(expand(root,u),u))
    print('25 samples, reconstructed contact peak mm',peak)
    assert peak < .001
