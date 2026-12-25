"""Planar, fixed-contact trajectory experiment. Python standard library only."""
from math import sin, cos, acos, atan2, hypot, pi

N, FRAMES = 4, 6  # four 100 ms intervals at 60 Hz
FEET = [(-.09, .08), (.12, .08)]
SCALE = [.10, .10, .45, .9, 1., .65, .9, .65, .9]
D = len(SCALE)


def leg(x, y):
    bend = 2 * acos(hypot(x, y - .86) / .88)
    return [atan2(x, .86 - y) + bend/2, bend]


START = [0., .86, 0., -.83, 1.30, *leg(*FEET[0]), *leg(*FEET[1])]


def fk(q):
    # Hip, trunk lean, upper-arm angle relative to trunk, elbow, two thigh/knee pairs.
    x, y, b, a, e = q[:5]
    a -= b
    result = [x + .54*sin(b) + .32*cos(a) + .33*cos(a+e),
              y + .54*cos(b) + .32*sin(a) + .33*sin(a+e)]
    for i in (5, 7):
        t, k = q[i:i+2]
        # Ankle rotation eliminated analytically: soles always level.
        result.extend([x + .44*(sin(t)+sin(t-k)), y - .44*(cos(t)+cos(t-k))])
    return result


def targets(u):
    x, y = fk(START)[:2]
    f = u*u*(3-2*u)
    return [x+.20*f, y-.21*f+.045*sin(pi*u)**2, *FEET[0], *FEET[1]]


def linear_solve(a, b):
    """Dense elimination with pivoting, only for this small experiment."""
    rows = [r+[v] for r, v in zip(a, b)]
    n = len(rows)
    for i in range(n):
        p = max(range(i, n), key=lambda j: abs(rows[j][i]))
        rows[i], rows[p] = rows[p], rows[i]
        r = rows[i]
        assert abs(r[i]) > 1e-12
        for j in range(i+1, n):
            s = rows[j]
            if not s[i]:
                continue
            ratio = s[i]/r[i]
            for k in range(i, n+1):
                s[k] -= ratio*r[k]
    out = [0.]*n
    for i in reversed(range(n)):
        out[i] = (rows[i][-1]-sum(rows[i][k]*out[k] for k in range(i+1,n)))/rows[i][i]
    return out


def step(poses, times, planning):
    # KKT system for a quadratic cost with linearized contact equalities.
    n = D*len(poses)
    size = n + 6*len(poses)
    mat = [[0.]*size for _ in range(size)]
    rhs = [0.]*size
    for i, (q,u) in enumerate(zip(poses, times)):
        c = n+6*i
        actual = fk(q)
        rhs[c:c+6] = [y-x for x,y in zip(actual,targets(u))]
        for j, scale in enumerate(SCALE):
            col = D*i+j
            probe = q.copy()
            probe[j] += 1e-6
            for k, (x, y) in enumerate(zip(actual, fk(probe))):
                mat[c+k][col] = mat[col][c+k] = (y-x)/1e-6
            mat[col][col] = 1/scale**2
            if not planning:
                continue
            rhs[col] = (START[j]-q[j])/scale**2
            # Uniform time step absorbed into weights. Zero initial velocity.
            for coeff, weight in [([1,-1], 1.), ([1,-2,1], 3.)]:
                residual = sum(v*(poses[i-m][j] if i>=m else START[j])
                               for m,v in enumerate(coeff))
                for m,v in enumerate(coeff[:i+1]):
                    row = col-m*D
                    rhs[row] -= weight*v*residual/scale**2
                    for l,w in enumerate(coeff[:i+1]):
                        mat[row][col-l*D] += weight*v*w/scale**2
    delta = linear_solve(mat, rhs)[:n]
    for i,q in enumerate(poses):
        for j in range(D):
            q[j] += delta[i*D+j]
    return max(map(abs,delta))


def errors(q,u):
    diff = [x-y for x,y in zip(fk(q),targets(u))]
    return [1000*hypot(*diff[i:i+2]) for i in (0,2,4)]


def sample(knots,i,t,stop=False):
    # Cubic Hermite interpolation, initial velocity zero, one-sided end slope.
    a,b = knots[i:i+2]
    prev = knots[max(i-1,0)]
    nxt = knots[min(i+2,N)]
    q = []
    for p,x,y,z in zip(prev,a,b,nxt):
        m = (y-p)/2 if i else 0
        n = (z-x)/2 if i+1<N else (0 if stop else y-x)
        q.append(x+(y-x)*t*t*(3-2*t)+m*t*(1-t)**2-n*t*t*(1-t))
    return q


if __name__ == '__main__':
    poses = [START.copy() for _ in range(N)]
    times = [(i+1)/N for i in range(N)]
    for k in range(40):
        change = step(poses,times,True)
        peak = max(max(errors(q,u)) for q,u in zip(poses,times))
        print(f'iteration {k+1}: contact peak {peak:.6g} mm, raw max update {change:.5g}')
        if change < 1e-7:
            break
    assert peak < .001 and change < 1e-7
    knots = [START]+poses
    for q in knots:
        print('hip x,y (cm); lean, upper arm, elbow (deg)',[round(v,2) for v in
              [100*q[0],100*q[1],*(180*x/pi for x in q[2:5])]])
    before, stopped, after = [], [], []
    for f in range(N*FRAMES+1):
        u = f/(N*FRAMES)
        i = min(f//FRAMES,N-1)
        q = sample(knots,i,u*N-i)
        before.append(errors(q,u))
        stopped.append(errors(sample(knots,i,u*N-i,True),u))
        for _ in range(3):
            step([q],[u],False)
        after.append(errors(q,u))
        if f%3 == 0:
            print(f'{f:2d}  ' + ' '.join(f'{x:.4f}' for x in before[-1]), 'mm before')
    for label, rows in [('before',before),('stop tangent',stopped),('after',after)]:
        print(label,'hand, rear foot, front foot peaks (mm)',list(map(max,zip(*rows))))
    assert max(map(max,after)) < .001
