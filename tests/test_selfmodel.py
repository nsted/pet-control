"""Foundation tests for the floating self-model layer (docs/plans/SELF_MODEL_FLOAT.md)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest
import torch

from petctl.selfmodel.env import OBS_CHANNELS, FloatEnv
from petctl.selfmodel.evaluate import evaluate
from petctl.selfmodel.features import OBS_DIM
from petctl.selfmodel.metrics import auc, pose_errors
from petctl.selfmodel.predictor import MeanPosePredictor
from petctl.selfmodel.profiles import PLANT_DIR, load_profile
from petctl.selfmodel.runs import new_run, update_manifest


@pytest.fixture(scope="module")
def prof():
    return load_profile("float_v1")


def test_profile_locked_and_fingerprint_stable(prof):
    assert (PLANT_DIR / "float_v1.lock").exists()
    assert prof.fingerprint() == load_profile("float_v1").fingerprint()
    assert len(prof.fingerprint()) == 64


def test_floating_plant_has_no_gravity_and_no_floor(prof):
    env = FloatEnv(prof, 0)
    m = env.sim.model
    assert np.allclose(m.opt.gravity, 0.0)
    assert "floor" not in [m.geom(i).name for i in range(m.ngeom)]
    assert env.nj == 10 and prof.build.n_modules == 11 and prof.build.self_collide


def test_zero_command_conserves_momentum(prof):
    env = FloatEnv(prof, 0)
    env.reset()
    for _ in range(40):
        env.step(env.command())
    v = env.sim.data.subtree_linvel[1]
    assert np.linalg.norm(v) < 1e-3


def test_truth_at_zero_pose_is_head_frame_identity(prof):
    env = FloatEnv(prof, 0)
    _, tr = env.reset()
    assert np.allclose(tr.pose[0], [0, 0, 0, 1, 0, 0, 0, 1, 0], atol=1e-5)
    assert tr.contact.sum() == 0


def test_observation_has_only_real_robot_channels_and_ignores_world_position(prof):
    assert OBS_CHANNELS == ("q", "qd", "tau", "gyro", "accel") and OBS_DIM == 36
    a, b = FloatEnv(prof, 3), FloatEnv(prof, 3)
    a.reset(); b.reset()
    b.sim.data.qpos[:3] += np.array([5.0, -3.0, 2.0])       # move the whole body in the world
    import mujoco
    mujoco.mj_forward(b.sim.model, b.sim.data)
    act = np.full(10, 0.4)
    oa, _, _ = a.step(act)
    ob, _, _ = b.step(act)
    assert oa.shape == (36,) and np.allclose(oa, ob, atol=1e-4)


def test_slew_limit_applied(prof):
    env = FloatEnv(prof, 0)
    env.reset()
    _, cmd, _ = env.step(np.full(10, 3.0))
    assert np.all(np.abs(cmd) <= prof.slew + 1e-9)


def test_metrics_zero_error_for_truth_and_auc_bounds():
    p = torch.zeros(4, 11, 9); p[..., 3] = 1; p[..., 7] = 1
    pos, rot = pose_errors(p, p)
    assert pos.max() < 1e-4 and rot.max() < 0.1
    assert auc(np.array([0.1, 0.9, 0.2, 0.8]), np.array([0, 1, 0, 1])) == 1.0


def test_manifest_identity_fields_immutable(tmp_path):
    run = new_run("t", "test", "float_v1", "abc", 0, root=tmp_path)
    update_manifest(run, note="ok")
    with pytest.raises(ValueError):
        update_manifest(run, plant_fingerprint="other")
    assert json.loads((run / "manifest.json").read_text())["note"] == "ok"
    assert new_run("t", "test", "float_v1", "abc", 0, root=tmp_path) != run     # never reuses a run directory


def _newest(pattern: str) -> Path | None:
    runs = sorted(Path("data/selfmodel/runs").glob(pattern))
    return runs[-1] if runs else None


def test_golden_evaluator_reproduces_training_script_baseline():
    """The harness's mean-pose number on the held-out suite equals the one train_ssl.py wrote to results.json."""
    pred_run, data_run = _newest("*_ssl2"), _newest("*_babble2")
    if pred_run is None or data_run is None or not (pred_run / "results.json").exists():
        pytest.skip("no trained run on disk")
    ck = torch.load(pred_run / "model.pt", map_location="cpu")
    res = json.loads((pred_run / "results.json").read_text())["E2_probe"]["heldout"]["mean_pose"]
    r = evaluate(MeanPosePredictor(ck["mean_pose"].numpy(), 0.0), data_run, "heldout")
    assert abs(r["pos_cm_mean"] - res["pos_cm_mean"]) < 1e-3 and abs(r["rot_deg_mean"] - res["rot_deg_mean"]) < 1e-2


def test_golden_predictor_reproduces_training_script_numbers():
    """SelfModelPredictor scored by evaluate() matches results.json (SSL-latent probe) and the fitted chain stays sub-centimetre on held-out motion."""
    from petctl.selfmodel.predictor import SelfModelPredictor
    pred_run, data_run = _newest("*_ssl2"), _newest("*_babble2")
    if pred_run is None or data_run is None or not (pred_run / "results.json").exists():
        pytest.skip("no trained run on disk")
    res = json.loads((pred_run / "results.json").read_text())["E2_probe"]["heldout"]
    z = evaluate(SelfModelPredictor(pred_run, "ssl_z"), data_run, "heldout")
    assert abs(z["pos_cm_mean"] - res["ssl_z"]["pos_cm_mean"]) < 0.05
    c = evaluate(SelfModelPredictor(pred_run, "chain"), data_run, "heldout")
    assert abs(c["pos_cm_mean"] - res["chain_q"]["pos_cm_mean"]) < 0.01 and c["pos_cm_mean"] < 1.0


def test_float_v2_conserves_momentum_where_v1_does_not():
    """RK4 profile: total momentum stays ~0 in fast babbling (v1's implicitfast leaks |L| ~ 0.4)."""
    import mujoco

    from petctl.selfmodel.babble import Babbler
    p2 = load_profile("float_v2")
    assert p2.build.integrator == "RK4"
    env = FloatEnv(p2, 0)
    env.reset()
    b = Babbler("sine", 10, np.random.default_rng(0))
    Lmax = Vmax = 0.0
    for k in range(200):
        env.step(b.target(k))
        mujoco.mj_subtreeVel(env.sim.model, env.sim.data)
        Lmax = max(Lmax, float(np.linalg.norm(env.sim.data.subtree_angmom[1])))
        Vmax = max(Vmax, float(np.linalg.norm(env.sim.data.subtree_linvel[1])))
    assert Lmax < 1e-3 and Vmax < 1e-3


def test_similarity_align_recovers_rotation_reflection_and_scale():
    from petctl.selfmodel.ident import similarity_align
    g = torch.Generator().manual_seed(0)
    Y = torch.randn(500, 11, 3, generator=g)
    Q, _ = torch.linalg.qr(torch.randn(3, 3, generator=g))
    Q = Q @ torch.diag(torch.tensor([1.0, 1.0, -1.0]))          # includes a reflection
    X = 0.4 * (Y @ Q.T)
    aligned, G, s = similarity_align(X, Y)
    assert float((aligned - Y).abs().max()) < 1e-4 and abs(s - 2.5) < 1e-3


def test_physics_oracle_known_geometry_explains_gyro():
    """With the labelled chain and the true module inertia, L = 0 predicts the tail gyro on float_v2 (NMSE < 0.01): the physics model is right."""
    from petctl.selfmodel.ident import FloatingChain
    from petctl.selfmodel.babble import Babbler
    ssl = _newest("*_ssl2")
    if ssl is None:
        pytest.skip("no trained run on disk")
    m = FloatingChain(0)
    m.chain.load_state_dict(torch.load(ssl / "model.pt", map_location="cpu")["chain"])
    m.log_inertia.data = torch.log(torch.tensor([0.00051, 0.00038, 0.00069]))
    env = FloatEnv(load_profile("float_v2"), 0)
    env.reset()
    b = Babbler("sine", 10, np.random.default_rng(3))
    obs = np.array([env.step(b.target(k))[0] for k in range(200)])[3:]
    X = torch.from_numpy(obs)
    with torch.no_grad():
        g = m.gyro(X[:, :10], X[:, 10:20])
    assert float(((g - X[:, 30:33]) ** 2).sum() / (X[:, 30:33] ** 2).sum()) < 0.01
