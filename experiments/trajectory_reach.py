"""Compare one-step and horizon planning on a 0.5 cm grid. No dependencies."""
from functools import lru_cache

DT = 0.1


def solve(targets, horizon):
    @lru_cache(None)
    def best(prev, future):
        if not future:
            return (0, 0), ()
        candidates = []
        for i in range(11):
            for j in range(13):
                a, s = state = (i / 2, j / 2)
                da, ds = a - prev[0], s - prev[1]
                if abs(da) > 40 * DT or abs(ds) > 15 * DT:
                    continue
                error = (a+s-future[0])**2
                effort = a*a + 4*s*s + da*da + ds*ds
                rest, path = best(state, future[1:])
                # First minimize tracking error, then break ties by pose and movement.
                candidates.append(((error+rest[0], effort+rest[1]), (state,) + path))
        return min(candidates)

    prev = (0, 0)
    rows = []
    for k, target in enumerate(targets):
        _, path = best(prev, targets[k:k+horizon])
        prev = path[0]
        rows.append((target, *prev, target - sum(prev)))
    return rows


if __name__ == '__main__':
    for targets in [(2, 4, 9), (2, 4, 4)]:
        for horizon in (1, 3):
            rows = solve(targets, horizon)
            print('horizon', horizon, '(target, arm, shoulder, signed error) cm:', rows)
    short = solve((2, 4, 9), 1)
    long = solve((2, 4, 9), 3)
    assert short[-1][-1] > 0
    assert all(r[-1] == 0 for r in long)
    assert long[0][2] > solve((2, 4, 4), 3)[0][2]
