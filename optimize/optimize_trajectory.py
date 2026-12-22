#!/usr/bin/env python3
import argparse
from pathlib import Path
import yaml
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation as R
from scipy.spatial.transform import Slerp
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from time_alignment import load_time_metadata, restore_original_time


DEFAULT_CONFIG = Path(__file__).resolve().parent / "config" / "optimization.yaml"


REQUIRED_COLUMNS = [
    "timestamp",
    "p_w_b_x", "p_w_b_y", "p_w_b_z",
    "q_w_b_x", "q_w_b_y", "q_w_b_z", "q_w_b_w"
]


def normalize_quaternions(q):
    q = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(q, axis=1, keepdims=True)
    n[n < 1e-12] = 1.0
    return q / n


def load_trajectory_csv(path):
    df = pd.read_csv(path)

    for c in REQUIRED_COLUMNS:
        if c not in df.columns:
            raise ValueError(f"CSVに必要な列がありません: {c}")

    df = df[REQUIRED_COLUMNS].copy()
    df = df.dropna()
    df = df.sort_values("timestamp").reset_index(drop=True)

    q = df[["q_w_b_x", "q_w_b_y", "q_w_b_z", "q_w_b_w"]].to_numpy()
    q = normalize_quaternions(q)

    df[["q_w_b_x", "q_w_b_y", "q_w_b_z", "q_w_b_w"]] = q

    return df


def split_roundtrip(df, split_time=None, split_index=None):
    """
    roundtrip trajectory を forward segment と reverse segment に分割する。

    優先順位:
        1. split_index
        2. split_time
        3. 時刻範囲の中央
    """
    if split_index is not None:
        if split_index <= 1 or split_index >= len(df) - 1:
            raise ValueError("split_indexは 1 < split_index < len(df)-1 を満たす必要があります。")
        fwd = df.iloc[:split_index].copy().reset_index(drop=True)
        rev = df.iloc[split_index:].copy().reset_index(drop=True)
        return fwd, rev

    if split_time is None:
        t_min = df["timestamp"].min()
        t_max = df["timestamp"].max()
        split_time = 0.5 * (t_min + t_max)
        print(f"[INFO] split_time is not given. Use midpoint: {split_time:.9f}")

    fwd = df[df["timestamp"] <= split_time].copy().reset_index(drop=True)
    rev = df[df["timestamp"] > split_time].copy().reset_index(drop=True)

    if len(fwd) < 2 or len(rev) < 2:
        raise RuntimeError(
            "roundtrip trajectoryの分割に失敗しました。"
            " --split-time または --split-index を指定してください。"
        )

    return fwd, rev


def add_reverse_orig_timestamp(reverse_df, forward_df, metadata=None):
    """
    roundtrip内のreverse segmentのtimestampを、forwardの元時間軸へ対応づける。

    reverse segmentの先頭はforward終端に対応し、
    reverse segmentの終端はforward始点に対応する、という前提で時間を反転する。
    """
    rev = reverse_df.copy()
    if metadata is not None:
        rev["orig_timestamp"] = restore_original_time(rev["timestamp"], metadata)
        return rev.sort_values("orig_timestamp").reset_index(drop=True)

    print("[WARN] No timing metadata: using legacy endpoint scaling")
    f_min = forward_df["timestamp"].min()
    f_max = forward_df["timestamp"].max()

    r_min = rev["timestamp"].min()
    r_max = rev["timestamp"].max()

    if abs(r_max - r_min) < 1e-9:
        raise RuntimeError("reverse segmentのtimestamp範囲が小さすぎます。")

    scale = (f_max - f_min) / (r_max - r_min)

    rev["orig_timestamp"] = f_min + (r_max - rev["timestamp"]) * scale
    rev = rev.sort_values("orig_timestamp").reset_index(drop=True)

    return rev


def remove_duplicate_times(t, p, q):
    """
    Slerpは時刻が厳密に単調増加である必要があるため、重複時刻を除去する。
    """
    t = np.asarray(t)
    p = np.asarray(p)
    q = np.asarray(q)

    keep = np.ones(len(t), dtype=bool)
    keep[1:] = np.diff(t) > 1e-9

    return t[keep], p[keep], q[keep]


def interpolate_pose(query_t, src_t, src_p, src_q):
    """
    src_t上の位置姿勢を query_t に補間する。
    位置は線形補間、姿勢はSLERP。
    """
    src_t, src_p, src_q = remove_duplicate_times(src_t, src_p, src_q)

    if query_t.min() < src_t.min() or query_t.max() > src_t.max():
        raise ValueError(
            "補間対象時刻が軌跡の時刻範囲外です。"
            f" query=[{query_t.min():.6f}, {query_t.max():.6f}],"
            f" src=[{src_t.min():.6f}, {src_t.max():.6f}]"
        )

    p_interp = np.zeros((len(query_t), 3), dtype=np.float64)

    for k in range(3):
        p_interp[:, k] = np.interp(query_t, src_t, src_p[:, k])

    rot_src = R.from_quat(src_q)
    slerp = Slerp(src_t, rot_src)
    rot_interp = slerp(query_t)

    q_interp = rot_interp.as_quat()

    return p_interp, q_interp


def relative_measurement(p_i, r_i, p_j, r_j):
    """
    位置姿勢 i から位置姿勢 j への相対位置姿勢を計算する。

    dp_ij は i のbody座標系で見た j への相対位置。
    dr_ij は i から j への相対回転。
    """
    dp_ij = r_i.inv().apply(p_j - p_i)
    dr_ij = r_i.inv() * r_j
    return dp_ij, dr_ij


def compute_relative_measurements(p, q):
    """
    軌跡から隣接ノード間の相対位置姿勢拘束を作る。
    """
    r = R.from_quat(q)

    dp_list = []
    dr_list = []

    for i in range(len(p) - 1):
        dp, dr = relative_measurement(
            p[i], r[i],
            p[i + 1], r[i + 1]
        )
        dp_list.append(dp)
        dr_list.append(dr)

    return dp_list, dr_list


def pack_initial_state(p, q):
    """
    X0を固定するため、X1以降だけを変数化する。
    """
    r = R.from_quat(q)
    rotvec = r.as_rotvec()

    data = np.hstack([p[1:], rotvec[1:]])

    return data.reshape(-1)


def unpack_state(x, p0, r0):
    """
    X0は固定し、X1以降を最適化変数とする。
    1ノードあたり:
        position 3
        rotation vector 3
    """
    n_var = len(x) // 6
    n = n_var + 1

    p = np.zeros((n, 3), dtype=np.float64)
    rotvec = np.zeros((n, 3), dtype=np.float64)

    p[0] = p0
    rotvec[0] = r0.as_rotvec()

    data = x.reshape(-1, 6)
    p[1:] = data[:, 0:3]
    rotvec[1:] = data[:, 3:6]

    r = R.from_rotvec(rotvec)
    return p, r


def relative_residual(
    p_est_i,
    r_est_i,
    p_est_j,
    r_est_j,
    meas_dp,
    meas_dr
):
    """
    推定相対姿勢と測定相対姿勢の誤差を計算する。
    """
    dp_est, dr_est = relative_measurement(
        p_est_i, r_est_i,
        p_est_j, r_est_j
    )

    e_p = dp_est - meas_dp
    e_r = (meas_dr.inv() * dr_est).as_rotvec()

    return e_p, e_r


def absolute_residual(
    p_est,
    r_est,
    p_meas,
    r_meas
):
    """
    同一座標系上の対応ノード間の絶対位置姿勢誤差を計算する。
    """
    e_p = p_est - p_meas
    e_r = (r_meas.inv() * r_est).as_rotvec()
    return e_p, e_r


def build_residual_function(
    p_init,
    q_init,
    fwd_dp,
    fwd_dr,
    rev_dp,
    rev_dr,
    p_rev_abs,
    q_rev_abs,
    sigma_fwd_pos,
    sigma_fwd_rot,
    sigma_rev_pos,
    sigma_rev_rot,
    use_abs,
    use_abs_rot,
    sigma_abs_pos,
    sigma_abs_rot,
    use_loop,
    loop_dp,
    loop_dr,
    sigma_loop_pos,
    sigma_loop_rot
):
    """
    forward軌跡のみを最適化する残差関数を作る。

    拘束1:
        forward relative-pose constraint
    拘束2:
        reverse relative-pose constraint
    拘束3:
        absolute correspondence constraint
    拘束4:
        optional virtual loop constraint
    """
    r_init = R.from_quat(q_init)

    p0 = p_init[0].copy()
    r0 = r_init[0]

    r_rev_abs = R.from_quat(q_rev_abs)

    n = len(p_init)

    def residual(x):
        p_est, r_est = unpack_state(x, p0, r0)

        res = []

        # 1. forward relative-pose constraint
        for i in range(n - 1):
            e_p, e_r = relative_residual(
                p_est[i], r_est[i],
                p_est[i + 1], r_est[i + 1],
                fwd_dp[i], fwd_dr[i]
            )

            res.extend(e_p / sigma_fwd_pos)
            res.extend(e_r / sigma_fwd_rot)

        # 2. reverse relative-pose constraint
        for i in range(n - 1):
            e_p, e_r = relative_residual(
                p_est[i], r_est[i],
                p_est[i + 1], r_est[i + 1],
                rev_dp[i], rev_dr[i]
            )

            res.extend(e_p / sigma_rev_pos)
            res.extend(e_r / sigma_rev_rot)

        # 3. absolute correspondence constraint
        #    X0は固定なので、i=1以降を拘束対象にする。
        if use_abs:
            for i in range(1, n):
                e_p, e_r = absolute_residual(
                    p_est[i], r_est[i],
                    p_rev_abs[i], r_rev_abs[i]
                )

                res.extend(e_p / sigma_abs_pos)

                if use_abs_rot:
                    res.extend(e_r / sigma_abs_rot)

        # 4. optional virtual loop constraint
        #    reverse trajectory が示す「終端から始点へ戻る相対変換」と、
        #    最適化中の forward trajectory の X_N^{-1} X_0 を対応させる。
        if use_loop:
            e_p, e_r = relative_residual(
                p_est[-1], r_est[-1],
                p_est[0], r_est[0],
                loop_dp, loop_dr
            )

            res.extend(e_p / sigma_loop_pos)
            res.extend(e_r / sigma_loop_rot)

        return np.asarray(res, dtype=np.float64)

    return residual

def build_jacobian_sparsity(n, use_abs, use_abs_rot, use_loop):
    """
    各拘束と最適化変数の依存関係から、
    ヤコビ行列の疎構造を生成する。
    """
    abs_dim = (6 if use_abs_rot else 3) if use_abs else 0
    n_rows = (12 + abs_dim) * (n - 1) + (6 if use_loop else 0)
    pattern = lil_matrix((n_rows, 6 * (n - 1)), dtype=np.int8)

    def mark(row, size, *nodes):
        for i in nodes:
            if i > 0:
                col = 6 * (i - 1)
                pattern[row:row + size, col:col + 6] = 1

    row = 0

    # Forward and reverse relative constraints
    for _ in range(2):
        for i in range(n - 1):
            mark(row, 6, i, i + 1)
            row += 6

    # Absolute correspondence constraints
    if use_abs:
        for i in range(1, n):
            mark(row, abs_dim, i)
            row += abs_dim

    # Virtual loop constraint
    if use_loop:
        mark(row, 6, n - 1, 0)
        row += 6

    return pattern.tocsr()

def calc_relative_constraint_stats(name, dp_a, dr_a, dp_b, dr_b):
    """
    2種類の相対拘束の差分統計を表示する。
    """
    trans_errors = []
    rot_errors = []

    for a_dp, a_dr, b_dp, b_dr in zip(dp_a, dr_a, dp_b, dr_b):
        trans_errors.append(np.linalg.norm(a_dp - b_dp))

        e_r = (b_dr.inv() * a_dr).as_rotvec()
        rot_errors.append(np.linalg.norm(e_r))

    trans_errors = np.asarray(trans_errors)
    rot_errors = np.asarray(rot_errors)

    print(f"[INFO] {name}")
    print(f"       relative trans diff mean: {np.mean(trans_errors):.6f} m")
    print(f"       relative trans diff rmse: {np.sqrt(np.mean(trans_errors ** 2)):.6f} m")
    print(f"       relative trans diff max : {np.max(trans_errors):.6f} m")
    print(f"       relative rot diff mean  : {np.rad2deg(np.mean(rot_errors)):.6f} deg")
    print(f"       relative rot diff rmse  : {np.rad2deg(np.sqrt(np.mean(rot_errors ** 2))):.6f} deg")
    print(f"       relative rot diff max   : {np.rad2deg(np.max(rot_errors)):.6f} deg")


def calc_absolute_constraint_stats(name, p_a, q_a, p_b, q_b):
    """
    同一座標系上の絶対位置姿勢差分統計を表示する。
    """
    r_a = R.from_quat(q_a)
    r_b = R.from_quat(q_b)

    trans_errors = np.linalg.norm(p_a - p_b, axis=1)
    rot_errors = np.array([
        np.linalg.norm((r_b[i].inv() * r_a[i]).as_rotvec())
        for i in range(len(p_a))
    ])

    print(f"[INFO] {name}")
    print(f"       absolute trans diff mean: {np.mean(trans_errors):.6f} m")
    print(f"       absolute trans diff rmse: {np.sqrt(np.mean(trans_errors ** 2)):.6f} m")
    print(f"       absolute trans diff max : {np.max(trans_errors):.6f} m")
    print(f"       absolute rot diff mean  : {np.rad2deg(np.mean(rot_errors)):.6f} deg")
    print(f"       absolute rot diff rmse  : {np.rad2deg(np.sqrt(np.mean(rot_errors ** 2))):.6f} deg")
    print(f"       absolute rot diff max   : {np.rad2deg(np.max(rot_errors)):.6f} deg")


def compute_relative_error_dataframe(
    t_nodes,
    p_opt,
    q_opt,
    fwd_dp,
    fwd_dr,
    rev_dp,
    rev_dr
):
    """
    最適化後の相対移動が forward/reverse 相対拘束とどれだけずれているかをCSV化する。
    """
    r_opt = R.from_quat(q_opt)

    rows = []

    for i in range(len(t_nodes) - 1):
        dp_opt, dr_opt = relative_measurement(
            p_opt[i], r_opt[i],
            p_opt[i + 1], r_opt[i + 1]
        )

        e_fwd_p = np.linalg.norm(dp_opt - fwd_dp[i])
        e_rev_p = np.linalg.norm(dp_opt - rev_dp[i])

        e_fwd_r = np.linalg.norm((fwd_dr[i].inv() * dr_opt).as_rotvec())
        e_rev_r = np.linalg.norm((rev_dr[i].inv() * dr_opt).as_rotvec())

        rows.append({
            "timestamp_i": t_nodes[i],
            "timestamp_j": t_nodes[i + 1],
            "opt_vs_fwd_rel_pos_error": e_fwd_p,
            "opt_vs_rev_rel_pos_error": e_rev_p,
            "opt_vs_fwd_rel_rot_error_deg": np.rad2deg(e_fwd_r),
            "opt_vs_rev_rel_rot_error_deg": np.rad2deg(e_rev_r),
        })

    return pd.DataFrame(rows)


def compute_absolute_error_dataframe(
    t_nodes,
    p_opt,
    q_opt,
    p_rev_abs,
    q_rev_abs
):
    """
    最適化後の往路ノードが、対応する仮想復路ノードとどれだけずれているかをCSV化する。
    """
    r_opt = R.from_quat(q_opt)
    r_rev = R.from_quat(q_rev_abs)

    rows = []

    for i in range(len(t_nodes)):
        e_p = np.linalg.norm(p_opt[i] - p_rev_abs[i])
        e_r = np.linalg.norm((r_rev[i].inv() * r_opt[i]).as_rotvec())

        rows.append({
            "timestamp": t_nodes[i],
            "opt_vs_rev_abs_pos_error": e_p,
            "opt_vs_rev_abs_rot_error_deg": np.rad2deg(e_r),
        })

    return pd.DataFrame(rows)


def main():
    parser = argparse.ArgumentParser(description="往路軌跡の最適化")

    parser.add_argument("--mode", choices=["split", "roundtrip"], required=True)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)

    parser.add_argument("--forward-csv")
    parser.add_argument("--reverse-csv")
    parser.add_argument("--roundtrip-csv")
    parser.add_argument("--output-prefix", default=None)
    parser.add_argument("--time-metadata")

    parser.add_argument("--reverse-time-mode", choices=["invert", "as_is"], default="invert")
    parser.add_argument("--split-time", type=float)
    parser.add_argument("--split-index", type=int)
    args = parser.parse_args()

    is_roundtrip = args.mode == "roundtrip"

    # 入力引数の確認
    if is_roundtrip:
        if not args.roundtrip_csv:
            parser.error("roundtrip requires --roundtrip-csv")

        if args.forward_csv or args.reverse_csv or args.reverse_time_mode != "invert":
            parser.error("forward/reverse CSV and as_is are split-only options")

    else:
        if not args.forward_csv or not args.reverse_csv:
            parser.error("split requires --forward-csv and --reverse-csv")

        if args.roundtrip_csv or args.split_time is not None or args.split_index is not None:
            parser.error("roundtrip CSV and split boundary options are roundtrip-only")

    if args.time_metadata and args.reverse_time_mode == "as_is":
        parser.error("--time-metadata and as_is cannot be used together")

    if args.output_prefix is None:
        args.output_prefix = (
            "optimized_roundtrip"
            if is_roundtrip else "optimized_relative"
        )

    # ==================================================
    # 設定ファイルの読み込み
    # ==================================================

    with args.config.open(encoding="utf-8") as file:
        config = yaml.safe_load(file)

    solver = config["solver"]
    backend = solver.get("backend", "scipy")
    if backend not in ("scipy", "gtsam"):
        raise ValueError(f"Unknown optimization backend: {backend}")
    solver["backend"] = backend
    fwd_cfg = config["forward_relative"]
    rev_cfg = config["reverse_relative"]
    abs_cfg = config["absolute"]
    loop_cfg = config["virtual_loop"]
    node_step = int(config["trajectory"]["node_step"])
    sigma_fwd_pos = float(fwd_cfg["sigma_pos"])
    sigma_fwd_rot = np.deg2rad(fwd_cfg["sigma_rot_deg"])
    sigma_rev_pos = float(rev_cfg["sigma_pos"])
    sigma_rev_rot = np.deg2rad(rev_cfg["sigma_rot_deg"])
    sigma_abs_pos = float(abs_cfg["sigma_pos"])
    sigma_abs_rot = np.deg2rad(abs_cfg["sigma_rot_deg"])
    sigma_loop_pos = float(loop_cfg["sigma_pos"])
    sigma_loop_rot = np.deg2rad(loop_cfg["sigma_rot_deg"])
    use_abs = is_roundtrip and abs_cfg["use_position"]
    use_abs_rot = use_abs and abs_cfg["use_rotation"]
    use_loop = loop_cfg["enabled"]

    sigmas = [
        sigma_fwd_pos, sigma_fwd_rot,
        sigma_rev_pos, sigma_rev_rot,
        sigma_abs_pos, sigma_abs_rot,
        sigma_loop_pos, sigma_loop_rot
    ]

    if not np.all(np.isfinite(sigmas)) or np.any(np.asarray(sigmas) <= 0):
        raise ValueError("拘束の標準偏差は正の有限値にしてください")

    if node_step < 1:
        raise ValueError("node_stepは1以上にしてください")

    # 実際に使用する拘束設定を記録
    abs_cfg["use_position"] = bool(use_abs)
    abs_cfg["use_rotation"] = bool(use_abs_rot)

    print(f"[INFO] mode: {args.mode}")
    print(f"[INFO] backend: {backend}")
    print(f"[INFO] config: {args.config}")
    print(f"[INFO] output prefix: {args.output_prefix}")

    # ==================================================
    # 入力軌跡の読み込み
    # ==================================================

    metadata = (
        load_time_metadata(args.time_metadata)
        if args.time_metadata else None
    )

    if is_roundtrip:
        rt_df = load_trajectory_csv(args.roundtrip_csv)
        split_time = args.split_time

        if metadata is not None and split_time is None and args.split_index is None:
            split_time = metadata["forward_end_ns"] / 1e9

        fwd_df, rev_raw_df = split_roundtrip(
            rt_df,
            split_time,
            args.split_index
        )

    else:
        fwd_df = load_trajectory_csv(args.forward_csv)
        rev_raw_df = load_trajectory_csv(args.reverse_csv)

    if len(fwd_df) < 2 or len(rev_raw_df) < 2:
        raise RuntimeError("往路・復路の軌跡点数が不足しています")

    # ==================================================
    # 時刻対応
    # ==================================================

    fwd_df["orig_timestamp"] = fwd_df["timestamp"]

    if args.reverse_time_mode == "as_is":
        rev_df = rev_raw_df.copy()
        rev_df["orig_timestamp"] = rev_df["timestamp"]

    else:
        rev_df = add_reverse_orig_timestamp(
            reverse_df=rev_raw_df,
            forward_df=fwd_df,
            metadata=metadata
        )

    print(f"[INFO] forward timestamp range: "
          f"{fwd_df['orig_timestamp'].min():.9f} -> "
          f"{fwd_df['orig_timestamp'].max():.9f}")

    print(f"[INFO] reverse orig timestamp range: "
          f"{rev_df['orig_timestamp'].min():.9f} -> "
          f"{rev_df['orig_timestamp'].max():.9f}")

    # 共通時刻範囲を使う
    overlap_min = max(
        fwd_df["orig_timestamp"].min(),
        rev_df["orig_timestamp"].min()
    )

    overlap_max = min(
        fwd_df["orig_timestamp"].max(),
        rev_df["orig_timestamp"].max()
    )

    fwd_df = fwd_df[
        (fwd_df["orig_timestamp"] >= overlap_min) &
        (fwd_df["orig_timestamp"] <= overlap_max)
    ].reset_index(drop=True)

    # Keep the bracketing reverse samples outside the overlap for interpolation.
    if len(fwd_df) < 2 or len(rev_df) < 2:
        raise RuntimeError("forward/reverseの共通時刻範囲が不足しています。")

    print(f"[INFO] overlap: {overlap_min:.9f} -> {overlap_max:.9f}")
    print(f"[INFO] forward overlap samples: {len(fwd_df)}")
    print(f"[INFO] reverse overlap samples: {len(rev_df)}")

    # forwardの全時刻
    t_fwd_all = fwd_df["orig_timestamp"].to_numpy()

    p_fwd_all = fwd_df[["p_w_b_x", "p_w_b_y", "p_w_b_z"]].to_numpy()
    q_fwd_all = fwd_df[["q_w_b_x", "q_w_b_y", "q_w_b_z", "q_w_b_w"]].to_numpy()

    # reverseをforward時刻へ補間する
    t_rev = rev_df["orig_timestamp"].to_numpy()
    p_rev = rev_df[["p_w_b_x", "p_w_b_y", "p_w_b_z"]].to_numpy()
    q_rev = rev_df[["q_w_b_x", "q_w_b_y", "q_w_b_z", "q_w_b_w"]].to_numpy()

    p_rev_all, q_rev_all = interpolate_pose(
        query_t=t_fwd_all,
        src_t=t_rev,
        src_p=p_rev,
        src_q=q_rev
    )

    # ノード間引き
    step = node_step
    idx_nodes = np.arange(0, len(fwd_df), step)

    if idx_nodes[-1] != len(fwd_df) - 1:
        idx_nodes = np.append(idx_nodes, len(fwd_df) - 1)

    t_nodes = t_fwd_all[idx_nodes]

    p_fwd_nodes = p_fwd_all[idx_nodes]
    q_fwd_nodes = q_fwd_all[idx_nodes]

    p_rev_nodes = p_rev_all[idx_nodes]
    q_rev_nodes = q_rev_all[idx_nodes]

    print(f"[INFO] optimization nodes: {len(idx_nodes)}")
    print(f"[INFO] node step: {step}")

    # forward / reverse の相対拘束を作成
    fwd_dp, fwd_dr = compute_relative_measurements(
        p_fwd_nodes,
        q_fwd_nodes
    )

    rev_dp, rev_dr = compute_relative_measurements(
        p_rev_nodes,
        q_rev_nodes
    )

    calc_relative_constraint_stats(
        "before optimization forward-vs-reverse relative constraint difference",
        fwd_dp, fwd_dr,
        rev_dp, rev_dr
    )

    if is_roundtrip:
        calc_absolute_constraint_stats(
            "before optimization forward-vs-reverse absolute correspondence difference",
            p_fwd_nodes, q_fwd_nodes,
            p_rev_nodes, q_rev_nodes
        )

    # virtual loop constraint
    loop_dp = None
    loop_dr = None

    if use_loop:
        r_rev_nodes = R.from_quat(q_rev_nodes)

        # reverse trajectory が示す「forward終端からforward始点へ戻る相対変換」
        loop_dp, loop_dr = relative_measurement(
            p_rev_nodes[-1], r_rev_nodes[-1],
            p_rev_nodes[0], r_rev_nodes[0]
        )

        print("[INFO] use virtual loop constraint: enabled")
    else:
        print("[INFO] use virtual loop constraint: disabled")

    print(f"[INFO] use absolute correspondence constraint: {use_abs}")
    print(f"[INFO] use absolute rotation constraint: {use_abs_rot}")

    # 初期値
    x0 = pack_initial_state(p_fwd_nodes, q_fwd_nodes)

    residual_func = build_residual_function(
        p_init=p_fwd_nodes,
        q_init=q_fwd_nodes,
        fwd_dp=fwd_dp,
        fwd_dr=fwd_dr,
        rev_dp=rev_dp,
        rev_dr=rev_dr,
        p_rev_abs=p_rev_nodes,
        q_rev_abs=q_rev_nodes,
        sigma_fwd_pos=sigma_fwd_pos,
        sigma_fwd_rot=sigma_fwd_rot,
        sigma_rev_pos=sigma_rev_pos,
        sigma_rev_rot=sigma_rev_rot,
        use_abs=use_abs,
        use_abs_rot=use_abs_rot,
        sigma_abs_pos=sigma_abs_pos,
        sigma_abs_rot=sigma_abs_rot,
        use_loop=use_loop,
        loop_dp=loop_dp,
        loop_dr=loop_dr,
        sigma_loop_pos=sigma_loop_pos,
        sigma_loop_rot=sigma_loop_rot
    )

    if backend == "gtsam":

        from optimize_gtsam import optimize_with_gtsam

        print("[INFO] Start GTSAM optimization...")

        p_opt_nodes, q_opt_nodes = optimize_with_gtsam(
            p_fwd_nodes,
            q_fwd_nodes,
            p_rev_nodes,
            q_rev_nodes,
            config
        )

        print("[INFO] Optimization finished.")

    else:
        use_sparse = solver.get("sparse_jacobian", False)
        jac_pattern = None

        if use_sparse:
            if solver["method"] != "trf":
                raise ValueError("Sparse Jacobian requires method='trf'")

            jac_pattern = build_jacobian_sparsity(
                n=len(p_fwd_nodes),
                use_abs=use_abs,
                use_abs_rot=use_abs_rot,
                use_loop=use_loop
            )

            if jac_pattern.shape != (residual_func(x0).size, x0.size):
                raise ValueError("Jacobian sparsity shape mismatch")

            print(f"[INFO] Jacobian shape: {jac_pattern.shape}")
            print(f"[INFO] Jacobian nonzero pattern: {jac_pattern.nnz}")

        print(f"[INFO] sparse Jacobian: {use_sparse}")
        print("[INFO] Start optimization...")

        result = least_squares(
            residual_func,
            x0,
            method=solver["method"],
            loss=solver["loss"],
            f_scale=solver["f_scale"],
            max_nfev=solver["max_nfev"],
            verbose=solver["verbose"],
            jac_sparsity=jac_pattern,
            tr_solver="lsmr" if use_sparse else None
        )

        print("[INFO] Optimization finished.")
        print(f"[INFO] success: {result.success}")
        print(f"[INFO] message: {result.message}")
        print(f"[INFO] cost: {result.cost:.6f}")

        r0 = R.from_quat(q_fwd_nodes)[0]
        p_opt_nodes, r_opt_nodes = unpack_state(
            result.x,
            p_fwd_nodes[0],
            r0
        )
        q_opt_nodes = r_opt_nodes.as_quat()

    opt_dp, opt_dr = compute_relative_measurements(
        p_opt_nodes,
        q_opt_nodes
    )

    calc_relative_constraint_stats(
        "after optimization optimized-vs-forward relative constraint difference",
        opt_dp, opt_dr,
        fwd_dp, fwd_dr
    )

    calc_relative_constraint_stats(
        "after optimization optimized-vs-reverse relative constraint difference",
        opt_dp, opt_dr,
        rev_dp, rev_dr
    )

    if is_roundtrip:
        calc_absolute_constraint_stats(
            "after optimization optimized-vs-reverse absolute correspondence difference",
            p_opt_nodes, q_opt_nodes,
            p_rev_nodes, q_rev_nodes
        )

    # 最適化ノードから全forward時刻へ補間
    p_opt_all, q_opt_all = interpolate_pose(
        query_t=t_fwd_all,
        src_t=t_nodes,
        src_p=p_opt_nodes,
        src_q=q_opt_nodes
    )

    # 補正後forward軌跡
    optimized = pd.DataFrame({
        "timestamp": t_fwd_all,
        "p_w_b_x": p_opt_all[:, 0],
        "p_w_b_y": p_opt_all[:, 1],
        "p_w_b_z": p_opt_all[:, 2],
        "q_w_b_x": q_opt_all[:, 0],
        "q_w_b_y": q_opt_all[:, 1],
        "q_w_b_z": q_opt_all[:, 2],
        "q_w_b_w": q_opt_all[:, 3],
    })

    optimized_path = f"{args.output_prefix}_optimized_forward.csv"
    optimized.to_csv(optimized_path, index=False)

    # 最適化ノード
    nodes = pd.DataFrame({
        "timestamp": t_nodes,
        "p_w_b_x": p_opt_nodes[:, 0],
        "p_w_b_y": p_opt_nodes[:, 1],
        "p_w_b_z": p_opt_nodes[:, 2],
        "q_w_b_x": q_opt_nodes[:, 0],
        "q_w_b_y": q_opt_nodes[:, 1],
        "q_w_b_z": q_opt_nodes[:, 2],
        "q_w_b_w": q_opt_nodes[:, 3],
    })

    nodes_path = f"{args.output_prefix}_optimized_nodes.csv"
    nodes.to_csv(nodes_path, index=False)

    # 相対拘束誤差CSV
    rel_error_df = compute_relative_error_dataframe(
        t_nodes=t_nodes,
        p_opt=p_opt_nodes,
        q_opt=q_opt_nodes,
        fwd_dp=fwd_dp,
        fwd_dr=fwd_dr,
        rev_dp=rev_dp,
        rev_dr=rev_dr
    )

    rel_error_path = f"{args.output_prefix}_relative_errors.csv"
    rel_error_df.to_csv(rel_error_path, index=False)

    # 絶対対応誤差CSV
    if is_roundtrip:
        abs_error_df = compute_absolute_error_dataframe(
            t_nodes=t_nodes,
            p_opt=p_opt_nodes,
            q_opt=q_opt_nodes,
            p_rev_abs=p_rev_nodes,
            q_rev_abs=q_rev_nodes
        )

        abs_error_path = f"{args.output_prefix}_absolute_errors.csv"
        abs_error_df.to_csv(abs_error_path, index=False)

    # 比較用
    comparison = pd.DataFrame({
        "timestamp": t_fwd_all,
        "p_fwd_x": p_fwd_all[:, 0],
        "p_fwd_y": p_fwd_all[:, 1],
        "p_fwd_z": p_fwd_all[:, 2],
        "p_rev_corr_x": p_rev_all[:, 0],
        "p_rev_corr_y": p_rev_all[:, 1],
        "p_rev_corr_z": p_rev_all[:, 2],
        "p_opt_x": p_opt_all[:, 0],
        "p_opt_y": p_opt_all[:, 1],
        "p_opt_z": p_opt_all[:, 2],
    })

    comparison["fwd_opt_position_change"] = np.linalg.norm(
        comparison[["p_opt_x", "p_opt_y", "p_opt_z"]].to_numpy()
        - comparison[["p_fwd_x", "p_fwd_y", "p_fwd_z"]].to_numpy(),
        axis=1
    )

    if is_roundtrip:
        comparison["opt_rev_abs_position_error"] = np.linalg.norm(
            comparison[["p_opt_x", "p_opt_y", "p_opt_z"]].to_numpy()
            - comparison[["p_rev_corr_x", "p_rev_corr_y", "p_rev_corr_z"]].to_numpy(),
            axis=1
        )

    if not is_roundtrip:
        comparison = comparison.drop(
            columns=["p_rev_corr_x", "p_rev_corr_y", "p_rev_corr_z"]
        )

    comparison_path = f"{args.output_prefix}_comparison.csv"
    comparison.to_csv(comparison_path, index=False)

    print("[INFO] Saved:")
    print(f"       {optimized_path}")
    print(f"       {nodes_path}")
    print(f"       {rel_error_path}")

    if is_roundtrip:
        print(f"       {abs_error_path}")
        
    print(f"       {comparison_path}")

    # 実際に使用した設定値の保存
    config_path = f"{args.output_prefix}_config.yaml"

    with open(config_path, "w", encoding="utf-8") as file:
        yaml.safe_dump(
            config,
            file,
            sort_keys=False,
            allow_unicode=True
        )

    print(f"       {config_path}")


if __name__ == "__main__":
    main()
