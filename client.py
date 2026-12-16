"""Small zero-dependency HTTPS client for the public AutoTuneMPC API.

Supports both human API keys (``AUTOTUNE_API_KEY`` -> ``X-API-Key``) and
x402 v2 Base USDC payment proofs (``AUTOTUNE_PAYMENT_SIGNATURE`` ->
``PAYMENT-SIGNATURE``).
"""

from __future__ import annotations

import json
import os
import sys
import urllib.error
import urllib.request

API = "https://api.autotunempc.com"


def base_url() -> str:
    """Public API, or AUTOTUNE_API_BASE when that variable is set."""
    raw = os.environ.get("AUTOTUNE_API_BASE", "").strip() or API
    return raw.rstrip("/")


def request_json(
    path: str,
    body: dict | None = None,
    *,
    method: str = "POST",
    authenticated: bool,
) -> tuple[int, str]:
    """Call an AutoTuneMPC endpoint and return (status_code, response_text)."""
    headers = {"accept": "application/json"}
    data: bytes | None = None
    if body is not None:
        headers["content-type"] = "application/json"
        data = json.dumps(body).encode("utf-8")

    if authenticated:
        key = os.environ.get("AUTOTUNE_API_KEY", "").strip()
        payment_sig = os.environ.get("AUTOTUNE_PAYMENT_SIGNATURE", "").strip()
        if key:
            headers["X-API-Key"] = key
        elif payment_sig:
            headers["PAYMENT-SIGNATURE"] = payment_sig
        else:
            print(
                "Set AUTOTUNE_API_KEY (from https://autotunempc.com/#pricing) or "
                "AUTOTUNE_PAYMENT_SIGNATURE (x402 v2 Base USDC) for paid routes.",
                file=sys.stderr,
            )
            raise SystemExit(2)

    req = urllib.request.Request(
        base_url() + path,
        data=data,
        headers=headers,
        method=method.upper(),
    )
    try:
        with urllib.request.urlopen(req, timeout=180) as response:
            return response.status, response.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read().decode("utf-8", errors="replace")


def call(path: str, body: dict, *, authenticated: bool) -> tuple[int, str]:
    """POST JSON and return the status and response text. Does not print."""
    return request_json(path, body, method="POST", authenticated=authenticated)


def get(path: str, *, authenticated: bool = False) -> tuple[int, str]:
    """GET a JSON route and return the status and response text."""
    return request_json(path, None, method="GET", authenticated=authenticated)


def post(path: str, body: dict, *, authenticated: bool) -> None:
    status, raw = call(path, body, authenticated=authenticated)
    print(status)
    print(raw)
    if status == 402:
        print(
            "\nPayment required (HTTP 402). Buy an API pack at https://autotunempc.com/#pricing "
            "or attach an x402 v2 Base USDC PAYMENT-SIGNATURE header (see https://autotunempc.com/.well-known/x402).",
            file=sys.stderr,
        )
        raise SystemExit(1)
    if status >= 400:
        raise SystemExit(1)
