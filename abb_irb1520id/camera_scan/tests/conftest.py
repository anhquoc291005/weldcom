import copy
import sys
from pathlib import Path

import pytest

SCAN = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCAN))

from abbscan import config as C, model_builder  # noqa: E402


@pytest.fixture(scope='session')
def cfg():
    return C.load(SCAN / 'config/scan_r328.yaml')


@pytest.fixture
def cfg_copy(cfg):
    return copy.deepcopy(cfg)


@pytest.fixture(scope='session')
def gen(cfg, tmp_path_factory):
    return model_builder.build_all(cfg, tmp_path_factory.mktemp('gen'))
