"""Paid POST /v1/safety/cbf-filter ($0.02 Base USDC via x402 v2 or 1 solve credit).

Projects a nominal [v, w] velocity command onto AutoTuneMPC's Composite-CBF +
Clamped ACI safe set against static or moving circular obstacles and returns a
deterministic provenance_sha256 digest.
"""

from __future__ import annotations

from client import post

post(
    "/v1/safety/cbf-filter",
    {
        "plant": "turtlebot4",
        "state": [0.0, 0.0, 0.0, 0.35, 0.0],
        "u_nominal": [0.45, 0.0],
        "obstacles": [
            {"x": 0.55, "y": 0.03, "radius": 0.20, "vx": -0.10, "vy": 0.0},
        ],
    },
    authenticated=True,
)
