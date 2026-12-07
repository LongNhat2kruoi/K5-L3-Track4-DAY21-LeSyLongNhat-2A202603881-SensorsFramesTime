"""CP4 · Chẩn đoán lệch khi đứng yên (slide 37–39, 52).

Khi robot đứng yên, độ trễ thời gian không gây lệch, nên mọi lệch giữa LiDAR và camera ở đoạn S0 đều do
sai số lắp đặt. Từ dữ liệu chỉ đo được ᶜT_L, nên lab quy ước coi ᴮT_C là đúng và sửa ᴮT_L (docs/FRAMES.md):
    ᴮT_L_mới = make_T(rot_z(theta) @ R_cũ, t_cũ + (0, d, 0))
"""
from __future__ import annotations

import numpy as np

from lib.poles import scan_centers

from . import camera, frames


def pole_residuals(log, calib: dict, segment: str = "S0") -> dict:
    """Độ lệch pixel giữa tâm cọc từ LiDAR (đã chiếu lên ảnh) và vị trí cọc camera phát hiện, trung bình theo từng cọc.

    Các bước:
      1. Lấy tâm cọc trong {L} (lib.poles.scan_centers) ở các vòng quét có scan_stamp thuộc đoạn;
         lấy trung bình theo từng cọc.
      2. Lấy (u, v) của camera có t_meas thuộc đoạn; lấy trung bình theo từng cọc.
      3. Đưa tâm LiDAR sang {C} bằng frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]).
      4. Chiếu lên ảnh bằng camera.project.
    Chỉ giữ các cọc có ở cả hai nguồn.

    Trả dict các mảng (theo pole_id tăng dần): pole_id, Z (độ sâu trong {C}, m), du, dv (px, LiDAR − camera),
    c_L (n, 3) tâm trung bình trong {L}, uv_cam (n, 2).
    """
    cen = scan_centers(log.lidar, calib["pole_radius"])
    t0, t1 = log.segment(segment)
    scan_t = log.lidar["scan_stamp"][cen["scan_id"]]
    cm = (scan_t >= t0) & (scan_t <= t1)
    cam = log.camera
    vm = (cam["t_meas"] >= t0) & (cam["t_meas"] <= t1)
    ids = np.intersect1d(np.unique(cen["pole_id"][cm]), np.unique(cam["pole_id"][vm]))
    c_L = np.array([cen["c_L"][cm & (cen["pole_id"] == k)].mean(axis=0) for k in ids])
    uv_cam = np.array([[cam["u"][vm & (cam["pole_id"] == k)].mean(),
                        cam["v"][vm & (cam["pole_id"] == k)].mean()] for k in ids])
    P_C = frames.transform(frames.lidar_to_camera_T(calib["T_B_L"], calib["T_B_C"]), c_L)
    uv, _ = camera.project(calib["K"], P_C)
    return {"pole_id": ids, "Z": P_C[:, 2], "du": uv[:, 0] - uv_cam[:, 0],
            "dv": uv[:, 1] - uv_cam[:, 1], "c_L": c_L, "uv_cam": uv_cam}


def classify_offset(Z, du, f: float) -> dict:
    """Phép thử slide 38: fit du = a + b/Z (bình phương tối thiểu).

    Lệch xoay θ cho Δu ≈ f·tanθ không đổi theo khoảng cách (số hạng a); lệch tịnh tiến d cho Δu ≈ f·d/Z (số hạng b).
    Trả {"a_px", "b_px_m", "theta_deg" = degrees(atan(a/f)), "d_m" = b/f,
         "kind": "rotation" nếu |d| < 0,01 m, "translation" nếu |a| < 1 px, ngược lại "both"}.
    Cần ít nhất 2 khoảng cách khác nhau; ít hơn thì ném ValueError.
    """
    Z, du = np.asarray(Z, float), np.asarray(du, float)
    if len(Z) < 2 or np.ptp(Z) == 0:
        raise ValueError("Cần ít nhất hai độ sâu khác nhau")
    a, b = np.linalg.lstsq(np.column_stack([np.ones(len(Z)), 1 / Z]), du, rcond=None)[0]
    theta, d = float(np.degrees(np.arctan(a / f))), float(b / f)
    kind = "rotation" if abs(d) < 0.01 else "translation" if abs(a) < 1 else "both"
    return {"a_px": float(a), "b_px_m": float(b), "theta_deg": theta, "d_m": d, "kind": kind}


def refine_extrinsics(log, calib: dict, init: dict | None = None,
                      span_deg: float = 0.3, span_m: float = 0.03) -> tuple[dict, dict]:
    """Ước lượng (theta, d) bằng quét lưới, cực tiểu RMS pixel trên đoạn S0.

    init: kết quả classify_offset (dùng theta_deg, d_m làm tâm lưới); None thì tự gọi pole_residuals + classify_offset.
    Lưới thô: theta trong [theta_init − span_deg, theta_init + span_deg], d trong [d_init − span_m, d_init + span_m],
    mỗi chiều 31 điểm. Sau đó quét lưới mịn 31×31 quanh điểm tốt nhất, với bước bằng 1/10 bước của lưới thô.
    Trả (calib_mới, info) với calib_mới là bản sao calib có T_B_L đã sửa theo quy ước đầu tệp,
    info = {"theta_deg", "d_m", "rms_before_px", "rms_after_px"}.
    """
    residual = pole_residuals(log, calib)
    if init is None:
        init = classify_offset(residual["Z"], residual["du"], calib["K"][0, 0])
    old = calib["T_B_L"]
    c_L, uv_cam = residual["c_L"], residual["uv_cam"]

    def corrected(theta, d):
        return frames.make_T(frames.rot_z(np.radians(theta)) @ old[:3, :3],
                             old[:3, 3] + np.array([0, d, 0]))

    def cost(theta, d):
        T = frames.lidar_to_camera_T(corrected(theta, d), calib["T_B_C"])
        uv, _ = camera.project(calib["K"], frames.transform(T, c_L))
        return camera.reprojection_rmse(uv_cam, uv)

    theta0, d0 = init["theta_deg"], init["d_m"]
    best = (float("inf"), theta0, d0)
    for theta in np.linspace(theta0 - span_deg, theta0 + span_deg, 31):
        for d in np.linspace(d0 - span_m, d0 + span_m, 31):
            c = cost(theta, d)
            if c < best[0]:
                best = (c, theta, d)
    coarse_theta, coarse_d = best[1:]
    for theta in np.linspace(coarse_theta - span_deg / 10, coarse_theta + span_deg / 10, 31):
        for d in np.linspace(coarse_d - span_m / 10, coarse_d + span_m / 10, 31):
            c = cost(theta, d)
            if c < best[0]:
                best = (c, theta, d)
    new_calib = dict(calib)
    new_calib["T_B_L"] = corrected(best[1], best[2])
    return new_calib, {"theta_deg": float(best[1]), "d_m": float(best[2]),
                       "rms_before_px": cost(0, 0), "rms_after_px": float(best[0])}
