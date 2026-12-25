"""One-dimensional Reach example. Distances in cm, time in seconds."""
from math import acos, degrees, isclose

UPPER, FORE = 32.0, 27.0
WRIST_NOW = 57.0
HORIZON = 0.20
FUTURE_SHOULDER_TRAVEL = 1.0


def evaluate(shift, speed):
    # All candidates touch the same current point. Shift is already in place.
    d = WRIST_NOW - shift
    elbow = degrees(acos((d*d - UPPER**2 - FORE**2) / (2*UPPER*FORE)))
    predicted = d + speed * HORIZON
    low = abs(UPPER - FORE) - FUTURE_SHOULDER_TRAVEL
    high = UPPER + FORE + FUTURE_SHOULDER_TRAVEL
    gap = max(0.0, predicted - high, low - predicted)
    cost = (shift / 2.0)**2 + (gap / 0.5)**2
    return cost, gap, elbow


def solve(speed):
    candidates = [i / 100 for i in range(501)]
    shift = min(candidates, key=lambda x: evaluate(x, speed)[0])
    cost, gap, elbow = evaluate(shift, speed)
    return shift, gap, elbow, cost


if __name__ == "__main__":
    print("speed(cm/s)  shift(cm)  gap(cm)  elbow(deg)  cost")
    for speed in (20, 0, -20):
        shift, gap, elbow, cost = solve(speed)
        print(f"{speed:11d} {shift:10.2f} {gap:8.2f} {elbow:11.2f} {cost:6.3f}")
    assert isclose(evaluate(0, 20)[1], 1.0)
    assert isclose(solve(20)[0], 16 / 17, abs_tol=0.005)
    assert solve(0)[0] == solve(-20)[0] == 0
    assert solve(20)[3] < evaluate(0, 20)[0]
