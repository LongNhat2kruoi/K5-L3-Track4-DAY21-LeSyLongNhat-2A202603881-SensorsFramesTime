"""CP5 · Thời gian (slide 41–50, 52).

Mỗi điểm LiDAR được đo lúc t_point = scan_stamp − tau + t_rel. Driver gắn scan_stamp lúc nhận dữ liệu,
nên scan_stamp trễ hơn thời điểm bắt đầu thật của vòng quét một khoảng tau; tau là đại lượng cần tìm.
Camera đo lúc t_meas (giữa lúc phơi sáng).
odom: dict các mảng t, x, y, yaw (100 Hz) là pose của {B} trong {W}.
"""
from __future__ import annotations

import numpy as np

from lib.metrics import line_rms
from lib.poles import scan_centers

from . import camera, frames


class ExtrapolationError(ValueError):
    """Thời điểm truy vấn nằm ngoài khoảng có dữ liệu pose (không ngoại suy, giống tf2)."""


def interp_pose(t_query, odom: dict):
    """Pose (x, y, yaw) của robot tại t_query (vô hướng hoặc mảng), nội suy tuyến tính theo timestamp.

    Phải unwrap yaw (np.unwrap) trước khi nội suy, để góc không bị nhảy 2π khi đi qua ±π.
    Ném ExtrapolationError nếu có t_query ngoài [odom["t"][0], odom["t"][-1]].
    Trả ba mảng cùng hình dạng với t_query.
    Ví dụ (slide 45): x = 1,00 tại 2,20 s; 1,30 tại 2,40 s → x(2,30) = 1,15.
    """
    q = np.asarray(t_query, float)
    t = np.asarray(odom["t"], float)
    if np.any((q < t[0]) | (q > t[-1])):
        raise ExtrapolationError("Thời điểm ngoài khoảng odom")
    return (np.interp(q, t, odom["x"]), np.interp(q, t, odom["y"]),
            np.interp(q, t, np.unwrap(odom["yaw"])))


def project_center_at_camera_time(c_L, t_point, t_cam, calib: dict, odom: dict) -> np.ndarray:
    """Chuỗi slide 49 cho N tâm cọc: {L} lúc t_point → {B} → {W} (pose lúc t_point) → {B} (pose lúc t_cam)
    → {C} → pixel. Trả uv (N, 2).

    c_L (N, 3); t_point, t_cam (N,). Dùng interp_pose, frames.transform, frames.inv_T, camera.project.
    Pose của {B} trong {W} ở thời điểm t là: p_W = rot_z(yaw)·p_B + (x, y, 0); chiều ngược lại
    p_B = rot_z(yaw)ᵀ·(p_W − (x, y, 0)). Có thể dùng lib_rot_z_batch(yaw) để có (N, 3, 3).
    """
    c_L = np.atleast_2d(np.asarray(c_L, float))
    x_p, y_p, yaw_p = interp_pose(t_point, odom)
    x_c, y_c, yaw_c = interp_pose(t_cam, odom)
    p_B = frames.transform(calib["T_B_L"], c_L)
    p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw_p), p_B)
    p_W += np.column_stack([x_p, y_p, np.zeros(len(c_L))])
    relative = p_W - np.column_stack([x_c, y_c, np.zeros(len(c_L))])
    p_Bc = np.einsum("nji,nj->ni", lib_rot_z_batch(yaw_c), relative)
    p_C = frames.transform(frames.inv_T(calib["T_B_C"]), p_Bc)
    return camera.project(calib["K"], p_C)[0]


def estimate_tau(log, calib: dict, grid_ms=None, segments=("S1", "S2", "S3")) -> tuple[float, dict]:
    """Ước lượng tau (s).

    Với mỗi tau trên grid_ms (mặc định −50…250 ms, bước 2 ms): gọi tau_cost cho từng đoạn, rồi cộng tổng bình
    phương sai số của mọi đoạn, tức sum(rms² · n). Chọn tau cho tổng này nhỏ nhất. Sau đó quét mịn ±3 ms quanh
    giá trị đó, bước 0,25 ms.

    Trả (tau_s, curves) với curves = {"grid_ms": [...], "<đoạn>": [rms...], "total": [rms...]}
    (đường cost trên lưới thô, rms tính bằng px).
    """
    if grid_ms is None:
        grid_ms = np.arange(-50.0, 250.0 + 0.1, 2.0)
    grid_ms = np.asarray(grid_ms, float)
    curves = {"grid_ms": grid_ms.tolist()}
    total_sse = np.zeros(len(grid_ms))
    total_n = np.zeros(len(grid_ms))
    for segment in segments:
        values = []
        for i, ms in enumerate(grid_ms):
            rms, n = tau_cost(log, calib, ms / 1000, segment)
            values.append(rms)
            if n and np.isfinite(rms):
                total_sse[i] += rms ** 2 * n
                total_n[i] += n
        curves[segment] = values
    curves["total"] = np.sqrt(total_sse / np.maximum(total_n, 1)).tolist()
    best_ms = grid_ms[int(np.argmin(curves["total"]))]
    best = (float("inf"), best_ms)
    for ms in np.arange(best_ms - 3, best_ms + 3.001, 0.25):
        sse = 0.0
        for segment in segments:
            rms, n = tau_cost(log, calib, ms / 1000, segment)
            if n and np.isfinite(rms):
                sse += rms ** 2 * n
        if sse < best[0]:
            best = (sse, ms)
    return float(best[1] / 1000), curves


def world_shift(log, calib: dict, tau: float) -> dict:
    """Đưa tâm cọc sang {W} bằng pose tại t_point = scan_stamp − tau + t_rel, trung bình theo cọc trong mỗi đoạn
    S0, S1, S2; độ dời dọc x của S1 và S2 so với S0 (trung bình trên các cọc có ở cả hai đoạn).

    Cọc đứng yên nên nếu tau đúng thì độ dời ≈ 0. Với tau sai một lượng Δ, độ dời ≈ v·Δ (slide 44).
    Trả {"dx_S1_m", "dx_S2_m", "v_S1", "v_S2" (tốc độ trung bình từ odom = quãng đường đầu–cuối / thời gian), "ratio" = dx_S1/dx_S2,
         "tau_S1_ms" = (tau + dx_S1/v_S1)·1000, "tau_S2_ms" tương tự}.
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    # Các vòng quét ở mép log có thể kéo dài ra ngoài miền odom; chúng không thuộc S0–S2.
    query = np.clip(raw - tau, log.odom["t"][0], log.odom["t"][-1])
    x, y, yaw = interp_pose(query, log.odom)
    p_B = frames.transform(calib["T_B_L"], cen["c_L"])
    p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw), p_B)
    p_W += np.column_stack([x, y, np.zeros(len(x))])
    means = {}
    for segment in ("S0", "S1", "S2"):
        t0, t1 = log.segment(segment)
        mask = (raw - tau >= t0) & (raw - tau <= t1)
        means[segment] = {int(k): float(p_W[mask & (cen["pole_id"] == k), 0].mean())
                          for k in np.unique(cen["pole_id"][mask])}

    def mean_dx(segment):
        common = means["S0"].keys() & means[segment].keys()
        return float(np.mean([means[segment][k] - means["S0"][k] for k in common]))

    def speed(segment):
        t0, t1 = log.segment(segment)
        x0, y0, _ = interp_pose(t0, log.odom)
        x1, y1, _ = interp_pose(t1, log.odom)
        return float(np.hypot(x1 - x0, y1 - y0) / (t1 - t0))

    dx1, dx2 = mean_dx("S1"), mean_dx("S2")
    v1, v2 = speed("S1"), speed("S2")
    return {"dx_S1_m": dx1, "dx_S2_m": dx2, "v_S1": v1, "v_S2": v2,
            "ratio": dx1 / dx2, "tau_S1_ms": (tau + dx1 / v1) * 1000,
            "tau_S2_ms": (tau + dx2 / v2) * 1000}


def deskew_scan(points_L, t_rel, t0: float, calib: dict, odom: dict) -> np.ndarray:
    """Đưa mọi điểm của một vòng quét về hệ {B} tại thời điểm t0 (đầu vòng quét thật) (slide 46).

    Điểm i đo lúc t0 + t_rel[i]: {L} → {B} (calib["T_B_L"]) → {W} (pose lúc t0 + t_rel[i]) → {B} (pose lúc t0).
    Trả (N, 3).
    """
    points_L = np.atleast_2d(np.asarray(points_L, float))
    x, y, yaw = interp_pose(t0 + np.asarray(t_rel, float), odom)
    x0, y0, yaw0 = interp_pose(t0, odom)
    p_B = frames.transform(calib["T_B_L"], points_L)
    p_W = np.einsum("nij,nj->ni", lib_rot_z_batch(yaw), p_B)
    p_W += np.column_stack([x, y, np.zeros(len(x))])
    relative = p_W - np.array([x0, y0, 0.0])
    return relative @ frames.rot_z(yaw0)


# ---------------------------------------------------------------- cho sẵn
def camera_time(cam: dict) -> np.ndarray:
    """Timestamp dùng để ghép số đo camera: thời điểm đo (giữa phơi sáng), không phải lúc nhận (slide 43). (cho sẵn)"""
    return cam["t_meas"]


def lib_rot_z_batch(yaw) -> np.ndarray:
    """(N, 3, 3) ma trận xoay quanh z cho từng góc. (cho sẵn)"""
    yaw = np.atleast_1d(np.asarray(yaw, float))
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.zeros((yaw.size, 3, 3))
    R[:, 0, 0], R[:, 0, 1], R[:, 1, 0], R[:, 1, 1], R[:, 2, 2] = c, -s, s, c, 1.0
    return R


def pair_frames(log, calib: dict, segment: str) -> dict:
    """Ghép mỗi phát hiện camera trong đoạn với tâm cùng cọc ở vòng quét có (scan_stamp + t_rel) gần t_cam nhất.

    Trả dict: c_L (N, 3), t_point_raw = scan_stamp + t_rel (N,), t_cam (N,), uv_cam (N, 2). Cache trong log.cache.
    """
    key = ("pairs", segment, calib["pole_radius"], id(camera_time))
    if key in log.cache:
        return log.cache[key]
    t0, t1 = log.segment(segment)
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t_raw = log.lidar["scan_stamp"][cen["scan_id"]] + cen["t_rel"]
    cam = log.camera
    tc = camera_time(cam)
    m = (tc >= t0) & (tc <= t1)
    rows = {"c_L": [], "t_point_raw": [], "t_cam": [], "uv_cam": []}
    for k in np.flatnonzero(m):
        idx = np.flatnonzero(cen["pole_id"] == cam["pole_id"][k])
        if idx.size == 0:
            continue
        j = idx[np.argmin(np.abs(t_raw[idx] - tc[k]))]
        if abs(t_raw[j] - tc[k]) > 0.1:
            continue
        rows["c_L"].append(cen["c_L"][j])
        rows["t_point_raw"].append(t_raw[j])
        rows["t_cam"].append(tc[k])
        rows["uv_cam"].append([cam["u"][k], cam["v"][k]])
    out = {k: np.asarray(v, float) for k, v in rows.items()}
    log.cache[key] = out
    return out


def tau_cost(log, calib: dict, tau: float, segment: str) -> tuple[float, int]:
    """RMS pixel (px) giữa LiDAR (đưa về mốc ảnh bằng pose nội suy) và camera trên một đoạn, với tau cho trước.
    Trả (rms, số cặp)."""
    p = pair_frames(log, calib, segment)
    if len(p["t_cam"]) == 0:
        return float("nan"), 0
    uv = project_center_at_camera_time(p["c_L"], p["t_point_raw"] - tau, p["t_cam"], calib, log.odom)
    d = np.sum((uv - p["uv_cam"]) ** 2, axis=1)
    d = d[np.isfinite(d)]
    return float(np.sqrt(np.mean(d))), int(d.size)


def deskew_report(log, calib: dict, tau: float, segment: str = "S3") -> dict:
    """Độ thẳng của tường (RMS khoảng cách tới đường thẳng fit, m) trước và sau deskew, trung vị trên các vòng quét."""
    t0, t1 = log.segment(segment)
    L = log.lidar
    before, after = [], []
    for s in np.flatnonzero((L["scan_stamp"] - tau >= t0) & (L["scan_stamp"] - tau + 0.1 <= t1)):
        m = (L["scan_id"] == s) & (L["label"] == 0)
        if m.sum() < 20:
            continue
        P = L["points"][m]
        naive = frames.transform(calib["T_B_L"], P[:, :3])
        fixed = deskew_scan(P[:, :3], P[:, 3], L["scan_stamp"][s] - tau, calib, log.odom)
        before.append(line_rms(naive[:, :2]))
        after.append(line_rms(fixed[:, :2]))
    return {"segment": segment, "n_scans": len(before),
            "wall_rms_before_m": float(np.median(before)) if before else float("nan"),
            "wall_rms_after_m": float(np.median(after)) if after else float("nan")}
