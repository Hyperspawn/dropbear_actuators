import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
import importlib.util  # noqa: E402

spec = importlib.util.spec_from_file_location("select_motor", ROOT / "select_motor.py")
S = importlib.util.module_from_spec(spec)
spec.loader.exec_module(S)


def test_envelope_shape():
    m = {"ratedNm": 43, "peakNm": 120, "ratedRpm": 127, "noLoadRpm": 158}
    w = np.array([0.0, 127 * S.RPM, 158 * S.RPM, 200 * S.RPM])
    e = S.envelope(m, w)
    assert e[0] == 120 and abs(e[1] - 43) < 1e-6 and abs(e[2]) < 1e-6 and e[3] == 0


def test_final_build_runs():
    models, dem = S.motors(), S.demand()
    assert len(dem) == 17
    for joint, (_, mo) in S.JOINTS.items():
        r = S.score(S.find(models, mo), joint, dem, None)
        assert r["peak_Nm"] > 0 and r["verdict"] in ("ok", "tight", "over")


def test_cli():
    out = subprocess.run([sys.executable, str(ROOT / "select_motor.py"), "--joint", "knee", "--motor", "X10-200"],
                         capture_output=True, text=True, check=True).stdout
    assert "X10-200" in out
