"""Check experiment repeatability and row-level torque/error consistency."""
import pathlib
import sys

sys.path.insert(0,str(pathlib.Path(__file__).resolve().parents[1]/"scripts"))
from control_experiments import run,summarize

exe=sys.argv[1]
for limits in ((100,100),(.5,.3)):
    a,b=run(exe,limits),run(exe,limits)
    assert a==b
    assert len(a)==401 and abs(a[-1]["time_s"]-2)<1e-12
    for row in a:
        assert abs(row["e1_rad"]-(row["q1_ref_rad"]-row["q1_rad"]))<1e-12
        assert abs(row["e2_rad"]-(row["q2_ref_rad"]-row["q2_rad"]))<1e-12
        assert abs(row["tau1_nm"])<=limits[0]+1e-12
        assert abs(row["tau2_nm"])<=limits[1]+1e-12
    assert summarize(a,limits)==summarize(b,limits)
print("control_experiment_test passed")
