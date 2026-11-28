"""Longer-horizon mechanical-energy checks with measured numerical margins."""
import pathlib
import sys

sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/"scripts"))
from two_link_reference import Params,energy
from validate_two_link import cpp

exe=sys.argv[1]
initial=(.35,-.5,.2,-.1)
step=.005
for duration in (10.0,20.0):
    for method in ("euler","rk4"):
        for b1,b2 in ((0.0,0.0),(.2,.1)):
            p=Params(b1=b1,b2=b2)
            rows=cpp(exe,p,initial,method,duration,round(duration/step))
            levels=[energy(p,row[1:]) for row in rows]
            change=levels[-1]-levels[0]
            drift=max(abs(value-levels[0]) for value in levels)
            power=[b1*row[3]**2+b2*row[4]**2 for row in rows]
            work=sum((power[i]+power[i+1])*step/2 for i in range(len(rows)-1))
            residual=change+work
            print(f"T={duration:g}s method={method} b1={b1} b2={b2} "
                  f"change_J={change:.9e} max_drift_J={drift:.9e} "
                  f"work_residual_J={residual:.9e}")
            if b1==b2==0:
                # At 20 s and h=.005, measured max drift was .167 J for Euler
                # and 8.92e-8 J for RK4. Euler is not energy-conserving.
                assert drift < (.3 if method=="euler" else 1e-5), (duration,method,p,drift)
            else:
                # Continuous model loses energy; trapezoidal work and fixed-step
                # integration both contribute to the measured balance residual.
                assert change < -.5, (duration,method,p,change)
                assert abs(residual) < (.02 if method=="euler" else 1e-4), (duration,method,p,residual)
print("long_horizon_energy_test passed")
