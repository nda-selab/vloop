import numpy as np
import gtsam
from scipy.spatial.transform import Rotation as R


def make_poses(p, q):
    """
    位置・クォータニオンをGTSAMのPose3に変換する。
    """
    rotations = R.from_quat(q).as_matrix()

    return [
        gtsam.Pose3(gtsam.Rot3(r), xyz)
        for r, xyz in zip(rotations, p)
    ]


def make_noise(cfg, solver, position_only=False):
    """
    拘束条件に対応するノイズモデルを生成する。
    """
    sigma_pos = float(cfg["sigma_pos"])

    if position_only:
        sigmas = np.full(3, sigma_pos)
    else:
        sigma_rot = np.deg2rad(cfg["sigma_rot_deg"])
        sigmas = np.array([sigma_rot] * 3 + [sigma_pos] * 3)

    noise = gtsam.noiseModel.Diagonal.Sigmas(sigmas)

    if solver["loss"] == "linear":
        return noise

    if solver["loss"] == "huber":
        k = float(solver["f_scale"])

        if not np.isfinite(k) or k <= 0:
            raise ValueError("f_scale must be positive and finite")

        return gtsam.noiseModel.Robust.Create(
            gtsam.noiseModel.mEstimator.Huber.Create(k),
            noise
        )

    raise ValueError("GTSAM backend supports linear and huber losses")


def optimize_with_gtsam(p_fwd, q_fwd, p_rev, q_rev, config):
    """
    往路・仮想復路の拘束に基づくポーズグラフ最適化。
    """
    solver = config["solver"]
    options = solver["gtsam"]

    abs_cfg = config["absolute"]
    loop_cfg = config["virtual_loop"]

    fwd = make_poses(p_fwd, q_fwd)
    rev = make_poses(p_rev, q_rev)

    n = len(fwd)

    graph = gtsam.NonlinearFactorGraph()
    initial = gtsam.Values()

    # ==================================================
    # 初期値の設定
    # ==================================================

    for i, pose in enumerate(fwd):
        initial.insert(i, pose)

    # 始点を固定
    graph.add(gtsam.NonlinearEqualityPose3(0, fwd[0]))

    # ==================================================
    # 相対姿勢拘束
    # ==================================================

    fwd_noise = make_noise(config["forward_relative"], solver)
    rev_noise = make_noise(config["reverse_relative"], solver)

    for i in range(n - 1):
        fwd_relative = fwd[i].between(fwd[i + 1])
        rev_relative = rev[i].between(rev[i + 1])

        graph.add(gtsam.BetweenFactorPose3(
            i, i + 1, fwd_relative, fwd_noise
        ))

        graph.add(gtsam.BetweenFactorPose3(
            i, i + 1, rev_relative, rev_noise
        ))

    # ==================================================
    # 絶対位置姿勢拘束
    # ==================================================

    if abs_cfg["use_position"]:
        use_rotation = abs_cfg["use_rotation"]

        abs_noise = make_noise(
            abs_cfg, solver,
            position_only=not use_rotation
        )

        for i in range(1, n):
            if use_rotation:
                graph.add(gtsam.PriorFactorPose3(
                    i, rev[i], abs_noise
                ))
            else:
                graph.add(gtsam.PoseTranslationPrior3D(
                    i, rev[i], abs_noise
                ))

    # ==================================================
    # 仮想ループ拘束
    # ==================================================

    if loop_cfg["enabled"]:
        loop_noise = make_noise(loop_cfg, solver)
        loop_relative = rev[-1].between(rev[0])

        graph.add(gtsam.BetweenFactorPose3(
            n - 1, 0, loop_relative, loop_noise
        ))

    # ==================================================
    # Optimizerの設定
    # ==================================================

    params = gtsam.LevenbergMarquardtParams()

    max_iterations = int(options["max_iterations"])

    params.setMaxIterations(max_iterations)
    params.setRelativeErrorTol(float(options["relative_error_tol"]))
    params.setAbsoluteErrorTol(float(options["absolute_error_tol"]))

    params.setLinearSolverType("MULTIFRONTAL_QR")
    params.setVerbosity("TERMINATION")
    params.setVerbosityLM(options["verbosity"])

    # ==================================================
    # 最適化
    # ==================================================

    print(f"[INFO] GTSAM factors: {graph.size()}")
    print(f"[INFO] GTSAM initial cost: {graph.error(initial):.9f}")

    optimizer = gtsam.LevenbergMarquardtOptimizer(
        graph, initial, params
    )

    result = optimizer.optimize()

    final_cost = graph.error(result)

    print(f"[INFO] GTSAM final cost: {final_cost:.9f}")
    print(f"[INFO] GTSAM iterations: {optimizer.iterations()}")

    if optimizer.iterations() >= max_iterations:
        print("[WARN] GTSAM reached the iteration limit")

    if not np.isfinite(final_cost):
        raise RuntimeError("GTSAM returned a non-finite cost")

    # ==================================================
    # 最適化結果の取得
    # ==================================================

    poses = [result.atPose3(i) for i in range(n)]

    if not poses[0].equals(fwd[0], 1e-8):
        raise RuntimeError("GTSAM failed to keep the initial pose fixed")

    p_opt = np.asarray([
        pose.translation() for pose in poses
    ])

    q_opt = R.from_matrix(np.asarray([
        pose.rotation().matrix() for pose in poses
    ])).as_quat()

    return p_opt, q_opt