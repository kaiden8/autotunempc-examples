"""Dubins and a reverse-capable Reeds-Shepp subset.

Lengths come back in meters. A sampled curve is an array of rows
``(x, y, yaw, curvature)`` with curvature signed in 1/m.
"""

from __future__ import annotations

import math

import numpy as np


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _mod2pi(angle: float) -> float:
    value = angle % (2.0 * math.pi)
    if value < 0.0:
        value += 2.0 * math.pi
    return value


def _lsl(alpha: float, beta: float, dist: float):
    tmp = dist + math.sin(alpha) - math.sin(beta)
    squared = 2.0 + dist * dist - 2.0 * math.cos(alpha - beta) + 2.0 * dist * (math.sin(alpha) - math.sin(beta))
    if squared < 0.0:
        return None
    length = math.sqrt(squared)
    turn = math.atan2(math.cos(beta) - math.cos(alpha), tmp)
    return _mod2pi(-alpha + turn), length, _mod2pi(beta - turn)


def _rsr(alpha: float, beta: float, dist: float):
    tmp = dist - math.sin(alpha) + math.sin(beta)
    squared = 2.0 + dist * dist - 2.0 * math.cos(alpha - beta) + 2.0 * dist * (math.sin(beta) - math.sin(alpha))
    if squared < 0.0:
        return None
    length = math.sqrt(squared)
    turn = math.atan2(math.cos(alpha) - math.cos(beta), tmp)
    return _mod2pi(alpha - turn), length, _mod2pi(-beta + turn)


def _lsr(alpha: float, beta: float, dist: float):
    squared = -2.0 + dist * dist + 2.0 * math.cos(alpha - beta) + 2.0 * dist * (math.sin(alpha) + math.sin(beta))
    if squared < 0.0:
        return None
    length = math.sqrt(squared)
    turn = math.atan2(-math.cos(alpha) - math.cos(beta), dist + math.sin(alpha) + math.sin(beta)) - math.atan2(-2.0, length)
    return _mod2pi(-alpha + turn), length, _mod2pi(-beta + turn)


def _rsl(alpha: float, beta: float, dist: float):
    squared = dist * dist - 2.0 + 2.0 * math.cos(alpha - beta) - 2.0 * dist * (math.sin(alpha) + math.sin(beta))
    if squared < 0.0:
        return None
    length = math.sqrt(squared)
    turn = math.atan2(math.cos(alpha) + math.cos(beta), dist - math.sin(alpha) - math.sin(beta)) - math.atan2(2.0, length)
    return _mod2pi(alpha - turn), length, _mod2pi(beta - turn)


def _rlr(alpha: float, beta: float, dist: float):
    tmp = (6.0 - dist * dist + 2.0 * math.cos(alpha - beta) + 2.0 * dist * (math.sin(alpha) - math.sin(beta))) / 8.0
    if abs(tmp) > 1.0:
        return None
    pitch = _mod2pi(2.0 * math.pi - math.acos(tmp))
    turn = _mod2pi(alpha - math.atan2(math.cos(alpha) - math.cos(beta), dist - math.sin(alpha) + math.sin(beta)) + pitch / 2.0)
    end = _mod2pi(alpha - beta - turn + pitch)
    return turn, pitch, end


def _lrl(alpha: float, beta: float, dist: float):
    tmp = (6.0 - dist * dist + 2.0 * math.cos(alpha - beta) + 2.0 * dist * (-math.sin(alpha) + math.sin(beta))) / 8.0
    if abs(tmp) > 1.0:
        return None
    pitch = _mod2pi(2.0 * math.pi - math.acos(tmp))
    turn = _mod2pi(-alpha - math.atan2(math.cos(alpha) - math.cos(beta), dist + math.sin(alpha) - math.sin(beta)) + pitch / 2.0)
    end = _mod2pi(beta - alpha - turn + pitch)
    return turn, pitch, end


_DUBINS = (
    ("LSL", _lsl),
    ("RSR", _rsr),
    ("LSR", _lsr),
    ("RSL", _rsl),
    ("RLR", _rlr),
    ("LRL", _lrl),
)


def shortest_dubins(start, goal, radius: float):
    """Return ``(length_m, mode, normalized segments)`` or None."""

    radius = max(float(radius), 1.0e-3)
    dx = float(goal[0] - start[0])
    dy = float(goal[1] - start[1])
    dist = math.hypot(dx, dy) / radius
    theta = math.atan2(dy, dx)
    alpha = _mod2pi(float(start[2]) - theta)
    beta = _mod2pi(float(goal[2]) - theta)
    best = None
    for name, solver in _DUBINS:
        piece = solver(alpha, beta, dist)
        if piece is None:
            continue
        length = (abs(piece[0]) + abs(piece[1]) + abs(piece[2])) * radius
        if best is None or length < best[0]:
            best = (length, name, piece)
    return best


def _integrate(start, mode: str, normalized, radius: float, spacing: float) -> np.ndarray:
    signs = {"L": 1.0, "S": 0.0, "R": -1.0}
    x, y, yaw = float(start[0]), float(start[1]), float(start[2])
    rows = [(x, y, yaw, 0.0)]
    step = max(float(spacing), 1.0e-3)
    for letter, amount in zip(mode, normalized):
        curvature = signs[letter] / radius
        length = abs(float(amount)) * radius
        covered = 0.0
        while covered < length - 1.0e-9:
            ds = min(step, length - covered)
            if abs(curvature) < 1.0e-9:
                x += ds * math.cos(yaw)
                y += ds * math.sin(yaw)
            else:
                yaw_next = yaw + curvature * ds
                x += (math.sin(yaw_next) - math.sin(yaw)) / curvature
                y += (math.cos(yaw) - math.cos(yaw_next)) / curvature
                yaw = yaw_next
            covered += ds
            rows.append((x, y, _wrap(yaw), curvature))
    return np.asarray(rows, dtype=float)


def sample_dubins(start, goal, radius: float, spacing: float = 0.1) -> np.ndarray | None:
    found = shortest_dubins(start, goal, radius)
    if found is None:
        return None
    _, mode, pieces = found
    return _integrate(start, mode, pieces, radius, spacing)


def sample_reverse_dubins(start, goal, radius: float, spacing: float = 0.1) -> np.ndarray | None:
    """All-backward Dubins: the time flip of a forward curve from the goal back to the start."""

    backward = sample_dubins(goal, start, radius, spacing)
    if backward is None:
        return None
    flipped = backward[::-1].copy()
    flipped[:, 2] = [_wrap(float(yaw) + math.pi) for yaw in flipped[:, 2]]
    flipped[:, 3] *= -1.0
    return flipped


def sample_cusp(start, goal, radius: float, spacing: float = 0.1) -> np.ndarray | None:
    """Short reverse straight, then a forward Dubins shot. Used when a pure forward arc cannot dock."""

    best = None
    for scale in (0.6, 1.1, 1.8):
        retreat = scale * radius
        pose = (
            float(start[0]) - retreat * math.cos(float(start[2])),
            float(start[1]) - retreat * math.sin(float(start[2])),
            float(start[2]),
        )
        forward = sample_dubins(pose, goal, radius, spacing)
        if forward is None:
            continue
        reverse = _integrate(start, "S", (retreat / radius,), radius, spacing)
        reverse = reverse.copy()
        reverse[:, 3] = 0.0
        curve = np.vstack((reverse, forward[1:]))
        length = float(retreat + _polyline_length(forward[:, :2]))
        if best is None or length < best[0]:
            best = (length, curve)
    if best is None:
        return None
    return best[1]


def _polyline_length(points: np.ndarray) -> float:
    if len(points) < 2:
        return 0.0
    return float(np.sum(np.linalg.norm(np.diff(points, axis=0), axis=1)))


def candidate_curves(start, goal, radius: float, *, allow_reverse: bool, spacing: float = 0.12) -> list[np.ndarray]:
    found = []
    forward = sample_dubins(start, goal, radius, spacing)
    if forward is not None:
        found.append(forward)
    if allow_reverse:
        backward = sample_reverse_dubins(start, goal, radius, spacing)
        if backward is not None:
            found.append(backward)
        cusp = sample_cusp(start, goal, radius, spacing)
        if cusp is not None:
            found.append(cusp)
    return found
