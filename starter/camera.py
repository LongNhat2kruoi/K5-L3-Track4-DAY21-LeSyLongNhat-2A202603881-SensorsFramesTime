"""CP2 · Camera → pixel (slide 15–26).

Hệ camera {C} theo quy ước optical: x sang phải, y xuống, z ra trước.
K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]. Mảng điểm có dạng (N, 3), mảng pixel (N, 2).
"""
from __future__ import annotations

import numpy as np


def normalize(K, uv) -> np.ndarray:
    """Pixel (N, 2) → toạ độ chuẩn hoá (N, 2): x = (u - cx) / fx, y = (v - cy) / fy. (cho sẵn)"""
    uv = np.atleast_2d(np.asarray(uv, float))
    K = np.asarray(K, float)
    x = (uv[:, 0] - K[0, 2]) / K[0, 0]
    y = (uv[:, 1] - K[1, 2]) / K[1, 1]
    return np.column_stack([x, y])


def project(K, P_C):
    """Chiếu điểm 3D trong {C} lên ảnh.

    Trả (uv, valid): uv (N, 2) là toạ độ pixel; valid (N,) kiểu bool, bằng True khi Z > 0.
    Điểm không hợp lệ (Z ≤ 0) có uv = NaN.
    Ví dụ (slide 19): K có f = 800, (cx, cy) = (640, 360); (1; 0,5; 10) → (720; 400).
    """
    K, P = np.asarray(K, float), np.atleast_2d(np.asarray(P_C, float))
    valid = P[:, 2] > 0
    uv = np.full((len(P), 2), np.nan)
    uv[valid, 0] = K[0, 0] * P[valid, 0] / P[valid, 2] + K[0, 2]
    uv[valid, 1] = K[1, 1] * P[valid, 1] / P[valid, 2] + K[1, 2]
    return uv, valid


def backproject(K, uv, Z) -> np.ndarray:
    """Pixel + độ sâu Z → điểm (N, 3) trong {C}. Dùng normalize().

    Ví dụ: (720; 400) với Z = 10 → (1; 0,5; 10).
    """
    xy = normalize(K, uv)
    z = np.broadcast_to(np.asarray(Z, float), (len(xy),))
    return np.column_stack([xy * z[:, None], z])


def ray(K, uv) -> np.ndarray:
    """Tia đơn vị (N, 3) qua tâm chiếu và pixel (slide 21). Dùng normalize().

    Ví dụ: (720; 400) → hướng (0,1; 0,05; 1) chuẩn hoá. Mọi điểm 3D chiếu vào cùng một pixel đều nằm trên tia này.
    """
    xy = normalize(K, uv)
    direction = np.column_stack([xy, np.ones(len(xy))])
    return direction / np.linalg.norm(direction, axis=1)[:, None]


def depth_from_ground(K, v, h) -> np.ndarray:
    """Độ sâu Z (m) của điểm chạm đất ở hàng pixel v, camera cao h (m), trục quang song song mặt đất (slide 22).

    Z = fy·h / (v − cy). NaN khi v ≤ cy (điểm ở trên đường chân trời).
    Ví dụ: h = 0,6; v = 400 → 12 m; v = 440 → 6 m.
    """
    v = np.asarray(v, float)
    den = v - np.asarray(K, float)[1, 2]
    return np.where(den > 0, np.asarray(K, float)[1, 1] * h / np.where(den > 0, den, 1), np.nan)


def reprojection_rmse(uv, uv_hat) -> float:
    """Sai số tái chiếu e = sqrt(mean ‖u_i − û_i‖²) (px), bỏ qua cặp có NaN (slide 25).

    Ví dụ: độ lệch 0,3; 0,4; 0,5 px → 0,41 px.
    """
    a, b = np.atleast_2d(np.asarray(uv, float)), np.atleast_2d(np.asarray(uv_hat, float))
    valid = np.isfinite(a).all(axis=1) & np.isfinite(b).all(axis=1)
    return float(np.sqrt(np.mean(np.sum((a[valid] - b[valid]) ** 2, axis=1))))


# ---------------------------------------------------------------- cho sẵn
def height_px(f, H, Z):
    """Chiều cao trong ảnh (px) của vật cao H (m) ở khoảng cách Z (m): h = f·H/Z (slide 20)."""
    return f * np.asarray(H, float) / np.asarray(Z, float)


def distort(xy, k1, k2=0.0) -> np.ndarray:
    """Biến dạng xuyên tâm trên toạ độ chuẩn hoá: (1 + k1·r² + k2·r⁴)·(x, y) (slide 24)."""
    xy = np.atleast_2d(np.asarray(xy, float))
    r2 = np.sum(xy ** 2, axis=1, keepdims=True)
    return (1 + k1 * r2 + k2 * r2 ** 2) * xy
