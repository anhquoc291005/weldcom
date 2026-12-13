"""Section 11: cycle, reproducibility, failed-run diagnosis, regression of the welding demo planner."""
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from abbscan import moveit_bridge as mb

SCAN = Path(__file__).resolve().parents[1]
ABB = SCAN.parent
PY = sys.executable
pytestmark = pytest.mark.skipif(not mb.TOOL.exists(), reason='run camera_scan/build.sh first')

SMALL = ['--set', 'hemisphere.polar_angles_deg=[15, 30]', '--set', 'camera_orientation.roll_candidates_deg=[0, 90, -90, 180]',
         '--set', 'hemisphere.phase_search_fractions=[0.0]', '--set', 'run.name=pytest_small']


def plan(out, extra=()):
    r = subprocess.run([PY, str(SCAN / 'plan_scan.py'), '--out', str(out), *SMALL, *extra, '--workers', '2'],
                       capture_output=True, text=True, env={**os.environ, 'MPLBACKEND': 'Agg'})
    return r, json.loads((out / 'summary.json').read_text())


@pytest.fixture(scope='module')
def two_runs(tmp_path_factory):
    a, b = tmp_path_factory.mktemp('a') / 'run', tmp_path_factory.mktemp('b') / 'run'
    ra, sa = plan(a)
    rb, sb = plan(b)
    assert ra.returncode == 0, ra.stderr[-2000:]
    assert rb.returncode == 0, rb.stderr[-2000:]
    return (a, sa), (b, sb)


def test_full_cycle_home_to_home(two_runs, cfg):
    (a, s), _ = two_runs
    plan_ = json.loads((a / 'plan_segments.json').read_text())
    segs = plan_['segments']
    home = np.array(cfg['robot']['home_q_rad'])
    assert segs[0]['phase'] == 'approach' and segs[-1]['phase'] == 'return'
    assert np.allclose(segs[0]['points'][0]['q'], home) and np.allclose(segs[-1]['points'][-1]['q'], home)
    for x, y in zip(segs[:-1], segs[1:]):          # continuous: every segment starts where the previous ended
        assert np.allclose(x['points'][-1]['q'], y['points'][0]['q'], atol=1e-9)
    assert s['counts']['planned_captures'] == sum('capture' in x for x in segs)
    # stop-and-capture: zero velocity at each capture pose
    for x in segs:
        assert np.allclose(x['points'][-1]['dq'], 0) and np.allclose(x['points'][0]['dq'], 0)


def test_reproducible_with_same_config_and_seed(two_runs):
    (a, sa), (b, sb) = two_runs
    ca = (a / 'candidate_views.csv').read_text().splitlines()
    cb = (b / 'candidate_views.csv').read_text().splitlines()
    assert ca == cb
    va = json.loads((a / 'selected_views.json').read_text())['views']
    vb = json.loads((b / 'selected_views.json').read_text())['views']
    assert [x['view_id'] for x in va] == [x['view_id'] for x in vb]
    assert np.allclose([x['q_rad'] for x in va], [x['q_rad'] for x in vb], atol=1e-6)
    ma, mb_ = (json.loads((p / 'manifest.json').read_text()) for p in (a, b))
    assert ma['config_resolved_sha256'] == mb_['config_resolved_sha256'] and ma['run_id'] != mb_['run_id']


def test_failed_run_leaves_diagnosis_and_no_stale_success(tmp_path, two_runs):
    out = tmp_path / 'bad'
    # home pose driven into the table: must fail with a structured diagnosis
    r, s = plan(out, ['--set', 'robot.home_q_rad=[0.0, 1.2, 0.9, 0.0, 1.0, 0.0]'])
    assert r.returncode != 0
    assert s['status'] == 'failed' and s['errors'] and not s['trajectory_valid'] and not s['simulation_completed']
    assert not (out / 'joint_trajectory.csv').exists()
    with pytest.raises(FileExistsError):              # never writes into an existing run directory
        from plan_scan import main  # noqa
        main(['--out', str(two_runs[0][0]), *SMALL])


def test_welding_demo_planner_regression(tmp_path):
    """The old V-path planner (plan.cpp, abb_arm/welding_tcp) still passes on the shared generated model.
    Run in a scratch working directory so the welding demo's own results/ are not overwritten."""
    exe = ABB / 'build/abb_plan'
    if not exe.exists() or not (ABB / 'generated/targets.csv').exists():
        pytest.skip('welding demo not built (bash abb_irb1520id/plan.sh)')
    (tmp_path / 'results').mkdir()
    os.symlink(ABB / 'generated', tmp_path / 'generated')
    r = subprocess.run(['bash', '-c', f'source /opt/ros/jazzy/setup.bash && {exe} --ros-args --params-file generated/params.yaml '
                        f'--params-file generated/scene_params.yaml'], cwd=tmp_path, capture_output=True, text=True,
                       env=mb.ros_env())
    assert r.returncode == 0 and 'PASS' in r.stdout, r.stderr[-2000:]
    s = json.loads((tmp_path / 'results/summary.json').read_text())
    assert s['success'] and s['points'] == 2571
