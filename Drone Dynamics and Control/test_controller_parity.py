"""Compare the Python port to generated JS reference fixtures on stdin."""
import math
import sys
from controller import controller, Parameters

count = 0
for line in sys.stdin:
    name, *fields = line.split()
    state = tuple(map(float,fields[:12]))
    m,xRef,yRef,zRef,gammaMax = map(float,fields[12:17])
    params = Parameters(m=m,xRef=xRef,yRef=yRef,zRef=zRef,gammaMax=gammaMax)
    mode,*expected = fields[17:]
    try:
        result = controller(state,params)
    except ValueError:
        if mode != "error":
            raise
    else:
        assert mode == "ok", name
        actual = (*result.gamma,*result.speed)
        assert all(math.isclose(a,float(b),rel_tol=1e-12,abs_tol=1e-8) for a,b in zip(actual,expected[:8])), name
        assert (result.saturated,result.tiltLimited,result.azLimited) == tuple(bool(int(i)) for i in expected[8:]), name
    count += 1
assert count == 9, count
for state,param in [([0]*11,Parameters()),([float("nan")]*12,Parameters()),([0]*12,Parameters(m=0))]:
    try:
        controller(state,param)
    except ValueError:
        pass
    else:
        raise AssertionError("Invalid standalone input accepted")
print(f"Python: {count} JS parity cases and invalid-input checks passed.")
