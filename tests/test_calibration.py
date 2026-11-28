import pathlib
import json
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "scripts"))
from calibration import (ROOT, fit, golden_minimum, load_manifest, load_motion,
                         load_split, predict, training_objective)


class CalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.exe = sys.argv[1]
        cls.manifest = load_manifest()
        cls.training = load_split(cls.manifest, "training")
        cls.held_out = load_split(cls.manifest, "held_out")

    def test_synthetic_recovery_and_split(self):
        b1,b2,objective = fit(self.exe,self.manifest,self.training)
        self.assertLess(abs(b1-0.12), 1e-4)
        self.assertLess(abs(b2-0.06), 1e-4)
        self.assertLess(objective, 1e-12)
        with self.assertRaises(ValueError):
            fit(self.exe,self.manifest,self.training+self.held_out)
        with self.assertRaises(ValueError):
            training_objective(self.exe,self.manifest,self.held_out,b1,b2)

    def test_bounds_and_boundary_optima(self):
        motion = self.training[0]
        for b1,b2 in ((-0.01,0.1),(0.1,0.51),(float("nan"),0.1)):
            with self.assertRaises(ValueError):
                predict(self.exe,self.manifest,motion,b1,b2)
        self.assertEqual(golden_minimum(lambda x:x,0,0.5),0)
        self.assertEqual(golden_minimum(lambda x:-x,0,0.5),0.5)

    def test_malformed_csv_rejected(self):
        motion = self.training[0]
        source = (ROOT / "training" / (motion.name+".csv")).read_text()
        bad = (source.replace("time_s", "seconds", 1),
               source.replace("0.050000000000000003", "nan", 1),
               source.replace("0.050000000000000003", "0.07", 1),
               source + "0,0,0,0,0\n",
               source.replace(",", ",", 1).replace("\n", ",extra\n", 1))
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "bad.csv"
            for content in bad:
                path.write_text(content)
                with self.assertRaises(ValueError):
                    load_motion(path,motion.name,"training",motion.initial,self.manifest)

    def test_invalid_manifest_rejected(self):
        source = json.loads((ROOT / "manifest.json").read_text())
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory) / "manifest.json"
            for key,value in (("m1",0),("r2",2),("i1",-1)):
                modified = json.loads(json.dumps(source))
                modified["physical"][key] = value
                path.write_text(json.dumps(modified))
                with self.assertRaises(ValueError):
                    load_manifest(path)
            modified = json.loads(json.dumps(source))
            modified["prediction_dt_s"] = 0.007
            path.write_text(json.dumps(modified))
            with self.assertRaises(ValueError):
                load_manifest(path)


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])
