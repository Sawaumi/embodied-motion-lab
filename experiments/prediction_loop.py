"""Two coupled controllers, one forecast endpoint. Units are cm and frames."""
from math import isclose


def refine(old, target, gains, order=(0, 1)):
    # Both controllers read the same snapshot. Never advance the real body here.
    proposals = [0.0, 0.0]
    for i in order:
        proposals[i] = target - old[1-i]
    return tuple(x + g*(p-x) for x, p, g in zip(old, proposals, gains))


def trace(target, gains, initial=(0., 0.)):
    state = initial
    for _ in range(4):
        result = refine(state, target, gains)
        assert result == refine(state, target, gains, (1, 0))
        state = result
        print(f'  arm={state[0]:5.2f} shoulder={state[1]:5.2f} error={target-sum(state):6.2f}')
    return state


if __name__ == '__main__':
    print('Undamped')
    assert trace(6, (1, 1)) == (0, 0)
    print('Relaxed')
    plan = trace(6, (.5, .25))
    assert isclose(sum(plan), 6*(1-.25**4))
    # A linear trajectory only for this toy model. Apply one of 12 steps.
    actual = tuple(v/12 for v in plan)
    remaining = tuple(v-x for v, x in zip(plan, actual))
    print('Executed once:', actual, 'shifted old forecast:', remaining)
    print('Reversal: new target -3 relative to the measured hand')
    reverse = trace(-3, (.5, .25), remaining)
    assert abs(sum(reverse)+3) < .04
