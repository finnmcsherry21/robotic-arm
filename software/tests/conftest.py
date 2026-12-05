import pathlib
import pytest

from fmarm import Arm
from fmarm.transport import SimTransport

REL = pathlib.Path(__file__).resolve().parents[2]      # release/ (when run from the source tree)


@pytest.fixture
def sim_arm():
    t = SimTransport(realtime=False)
    return Arm(t), t.sim, t


@pytest.fixture
def rel():
    if not (REL / "cad" / "fm_params.py").exists():
        pytest.skip("not running inside the release/ tree (CAD files not found)")
    return REL
