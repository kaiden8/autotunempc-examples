"""Paid POST /v1/mcu/feasibility ($0.02 Base USDC via x402 v2 or 1 solve credit).

Returns deterministic TinyMpcWorkspace SRAM/Flash byte estimates and WCET Hz
ceilings anchored to physical silicon measurements across 4 verified MCUs:
stm32g070, esp32c6, stm32l4s5, and esp32s3.
"""

from __future__ import annotations

import argparse

from client import post


def main() -> None:
    parser = argparse.ArgumentParser(description="Check bare-metal MCU SRAM/Flash and WCET feasibility.")
    parser.add_argument("--mcu", choices=("esp32s3", "stm32l4s5", "esp32c6", "stm32g070"), default="esp32s3")
    parser.add_argument("--nx", type=int, default=5)
    parser.add_argument("--nu", type=int, default=2)
    parser.add_argument("--horizon", type=int, default=20)
    parser.add_argument("--admm-iters", type=int, default=16)
    args = parser.parse_args()

    post(
        "/v1/mcu/feasibility",
        {
            "nx": args.nx,
            "nu": args.nu,
            "N": args.horizon,
            "admm_iters": args.admm_iters,
            "target_mcu": args.mcu,
        },
        authenticated=True,
    )


if __name__ == "__main__":
    main()
