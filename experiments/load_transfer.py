"""Right step on flat ground. Units m/s, +x to the character's left.
Uses the dense solver from contact_trajectory. No external dependencies.
"""
from contact_trajectory import linear_solve

DT, H, G = .025, .90, 9.81
HALF, STEP = .15, .30
LIFT, LAND, END = 20, 36, 60
FINAL_RIGHT = .60


def lateral():
    # Quadratic problem: c[0..END], right-foot load fraction r[0..END].
    n = END + 1
    size = 2*n
    A = [[0.]*size for _ in range(size)]
    b = [0.]*size

    def square(row, ref=0., weight=1.):
        for i,x in row.items():
            b[i] += weight*x*ref
            for j,y in row.items():
                A[i][j] += weight*x*y

    def pin(row, ref):
        for v in A:
            v.append(0.)
        A.append([0.]*len(A[0]))
        b.append(ref)
        for i,x in row.items():
            A[i][-1] = A[-1][i] = x

    for i in range(n):
        square({i:1},weight=1)
        square({n+i:1},.5,.01)
        if i:
            square({n+i:1,n+i-1:-1},weight=1.)
        if 0<i<END:
            k=H/(G*DT**2)
            # p = c - h/g * c'' = HALF * (1 - 2*r)
            pin({i-1:-k,i:1+2*k,i+1:-k,n+i:2*HALF},HALF)
            square({i-1:1,i:-2,i+1:1},weight=.01/DT**4)
        if LIFT<=i<=LAND:
            pin({n+i:1},0.)
    for i in (0,1):
        pin({i:1},0.)
        pin({END-i:1},HALF*(1-2*FINAL_RIGHT))
    pin({n:1},.5)
    pin({n+END:1},FINAL_RIGHT)
    result=linear_solve(A,b)
    return result[:n], result[n:2*n]


def forward(r):
    # Use the same load schedule on the forward axis. Within-foot CoP
    # offset is determined by the desired forward motion, not a free force.
    z=[]
    for i in range(END+1):
        u=i/END
        z.append(STEP*FINAL_RIGHT*u**3*(10-15*u+6*u*u))
    offset=[0.]
    for i in range(1,END):
        a=(z[i-1]-2*z[i]+z[i+1])/DT**2
        offset.append(z[i]-H/G*a-(r[i]*STEP if i>=LAND else 0.))
    return z,offset+[0.]


if __name__=='__main__':
    c,r=lateral()
    z,d=forward(r)
    print('time  right%   CoP_x_cm   CoM_x_cm  vx_cm/s  ax_m/s2  CoM_z_cm  sole_dz_cm')
    residual=[]
    for i in range(END+1):
        p=HALF*(1-2*r[i])
        v=a=0.
        if 0<i<END:
            v=(c[i+1]-c[i-1])/(2*DT)
            a=(c[i-1]-2*c[i]+c[i+1])/DT**2
            residual.append(abs(c[i]-H/G*a-p))
        if i%4==0 or i==r.index(max(r)):
            print(f'{i*DT:.3f} {100*r[i]:7.2f} {100*p:9.2f} {100*c[i]:9.2f}'
                  f' {100*v:8.2f} {a:8.3f} {100*z[i]:8.2f} {100*d[i]:8.2f}')
    print('max residual m',max(residual),'right range',min(r),max(r),
          'fore-aft offsets m',min(d),max(d))
    assert max(residual)<1e-8 and min(r)>-1e-8 and max(r)<1+1e-8
    assert all(abs(x)<1e-8 for x in r[LIFT:LAND+1])
    assert min(d)>=-.06 and max(d)<=.16
    # Negative controls: freeze CoM, or force the swing foot to unload monotonically.
    frozen_error = max(abs(HALF*(1-2*f)) for f in r[LIFT:LAND+1])
    naive = [0.,0.]
    for i in range(1,LIFT):
        fraction = .5*(1-i/LIFT)
        p = HALF*(1-2*fraction)
        naive.append(2*naive[-1]-naive[-2]+DT**2*G/H*(naive[-1]-p))
    print('frozen CoM pressure mismatch m',frozen_error,
          'linear unloading lateral CoM at lift m',naive[-1])
    assert frozen_error>.14 and naive[-1]<0<c[LIFT]
