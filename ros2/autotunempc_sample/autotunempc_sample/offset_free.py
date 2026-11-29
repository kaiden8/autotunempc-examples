"""Delay compensation and an offset-free disturbance observer.

The two blocks compose. The delay compensator rolls the nominal discrete
model through the commands already in flight. The disturbance observer turns
the one-step residual into a clamped state bias for the NMPC. Both stay off
when there is no delay and no plant mismatch, so a nominal solve is unchanged.
"""

from __future__ import annotations

import numpy as np


def _wrap_angle(angle: float) -> float:
    return (float(angle) + np.pi) % (2.0 * np.pi) - np.pi


class DelayCompensator:
    """Ring buffer of the last ``delay_steps`` commands.

    ``predict`` returns ``x_{k+d}`` by stepping the nominal model from the
    measured state. A delay of zero returns the measurement and a zero previous
    input.
    """

    def __init__(self, model, delay_steps: int = 0, heading: int | None = None) -> None:
        self.model = model
        self.delay_steps = max(0, int(delay_steps))
        self.heading = heading
        self.commands = [np.zeros(model.n_input) for _ in range(self.delay_steps)]

    def reset(self) -> None:
        for command in self.commands:
            command[:] = 0.0

    def predict(self, measured, disturbance=None) -> tuple[np.ndarray, np.ndarray]:
        state = np.asarray(measured, dtype=float).reshape(self.model.n_state).copy()
        if disturbance is None:
            load = np.zeros(self.model.n_disturbance)
        else:
            load = np.asarray(disturbance, dtype=float).reshape(self.model.n_disturbance)
        for command in self.commands:
            state = np.asarray(self.model.step(state, command, load), dtype=float).reshape(self.model.n_state)
            if self.heading is not None:
                state[self.heading] = _wrap_angle(float(state[self.heading]))
        if self.commands:
            previous = np.array(self.commands[-1], dtype=float, copy=True)
        else:
            previous = np.zeros(self.model.n_input)
        return state, previous

    def push(self, command) -> None:
        if not self.commands:
            return
        self.commands.pop(0)
        self.commands.append(np.asarray(command, dtype=float).reshape(self.model.n_input).copy())


def observer_lpf_alpha(dt: float, cutoff_hz: float | None = 1.0, alpha: float | None = None) -> float:
    """Discrete blend for a first-order low-pass on ``d_hat``.

    ``alpha`` in (0, 1] wins when it is set. Otherwise the cutoff is
    ``1 - exp(-2 π f_c dt)``. A cutoff of 0 disables the extra filter.
    1 Hz rejects odometry noise at typical 10–20 Hz control rates and still
    tracks a current on a 5 Hz marine step.
    """

    if alpha is not None:
        value = float(alpha)
        if not np.isfinite(value) or value <= 0.0 or value > 1.0:
            raise ValueError("d_hat_lpf_alpha must be in (0, 1]")
        return value
    cutoff = 1.0 if cutoff_hz is None else float(cutoff_hz)
    if not np.isfinite(cutoff) or cutoff < 0.0:
        raise ValueError("d_hat_lpf_cutoff_hz must be >= 0")
    if cutoff == 0.0:
        return 1.0
    step = max(float(dt), 1.0e-6)
    return float(1.0 - np.exp(-2.0 * np.pi * cutoff * step))


def filter_disturbance_estimate(estimate, error, gain: float, limit, lpf_alpha: float, d_hat_max=None):
    """EMA, the existing saturation clip, then a low-pass and a symmetric projection.

    The saturation clip is the anti-windup. The low-pass then blends that
    clipped update into the previous estimate. ``d_hat_max`` tightens the
    symmetric bound when it is smaller than the per-state clip.
    """

    estimate = np.asarray(estimate, dtype=float).reshape(-1)
    error = np.asarray(error, dtype=float).reshape(-1)
    updated = (1.0 - float(gain)) * estimate + float(gain) * error
    bound = np.asarray(limit, dtype=float).reshape(estimate.shape)
    updated = np.clip(updated, -bound, bound)
    blend = float(lpf_alpha)
    filtered = (1.0 - blend) * estimate + blend * updated
    if d_hat_max is not None:
        bound = np.minimum(bound, float(d_hat_max))
    return np.clip(filtered, -bound, bound)


class DisturbanceObserver:
    """Luenberger / EMA observer on the one-step state residual.

    ``d_hat <- project(lpf(clip((1 - gain) d_hat + gain * residual)))``.
    The estimate is a state bias, not an extra decision in the NLP.
    """

    def __init__(
        self,
        model,
        gain: float = 0.35,
        clip: float | np.ndarray | None = None,
        heading: int | None = None,
        lpf_cutoff_hz: float | None = 1.0,
        lpf_alpha: float | None = None,
        d_hat_max: float | None = None,
    ) -> None:
        self.model = model
        self.gain = float(np.clip(gain, 0.05, 0.6))
        self.heading = heading
        if clip is None:
            limit = np.full(model.n_state, 0.5)
            if heading is not None:
                limit[heading] = 0.35
        else:
            values = np.asarray(clip, dtype=float).reshape(-1)
            if values.size == 1:
                values = np.full(model.n_state, float(values[0]))
            limit = values.reshape(model.n_state)
        self.limit = np.asarray(limit, dtype=float)
        self.lpf_alpha = observer_lpf_alpha(float(getattr(model, "dt", 0.1) or 0.1), lpf_cutoff_hz, lpf_alpha)
        self.d_hat_max = None if d_hat_max is None else float(d_hat_max)
        self.d_hat = np.zeros(model.n_state)
        self._load = np.zeros(model.n_disturbance)

    def reset(self) -> None:
        self.d_hat[:] = 0.0

    def residual(self, previous_state, previous_command, measured) -> np.ndarray:
        predicted = np.asarray(
            self.model.step(previous_state, previous_command, self._load),
            dtype=float,
        ).reshape(self.model.n_state)
        error = np.asarray(measured, dtype=float).reshape(self.model.n_state) - predicted
        if self.heading is not None:
            error[self.heading] = _wrap_angle(float(error[self.heading]))
        return error

    def update(self, previous_state, previous_command, measured) -> np.ndarray:
        error = self.residual(previous_state, previous_command, measured)
        self.d_hat = filter_disturbance_estimate(
            self.d_hat, error, self.gain, self.limit, self.lpf_alpha, self.d_hat_max
        )
        return self.d_hat


class OffsetFreePredictor:
    """Delay roll-out plus the disturbance observer.

    Enabled when ``delay_steps > 0`` or ``mismatch`` is true. With both off,
    ``correct`` returns the measured state, a zero previous input, and a zero bias.
    """

    def __init__(
        self,
        model,
        delay_steps: int = 0,
        *,
        mismatch: bool = False,
        gain: float = 0.35,
        clip=None,
        heading: int | None = None,
        observe: bool | None = None,
        lpf_cutoff_hz: float | None = 1.0,
        lpf_alpha: float | None = None,
        d_hat_max: float | None = None,
    ) -> None:
        self.model = model
        self.delay_steps = max(0, int(delay_steps))
        self.mismatch = bool(mismatch)
        self.observe = (self.delay_steps > 0 or self.mismatch) if observe is None else bool(observe)
        self.active = self.delay_steps > 0 or self.observe
        self.delay = DelayCompensator(model, self.delay_steps, heading)
        self.observer = (
            DisturbanceObserver(
                model,
                gain,
                clip,
                heading,
                lpf_cutoff_hz=lpf_cutoff_hz,
                lpf_alpha=lpf_alpha,
                d_hat_max=d_hat_max,
            )
            if self.observe
            else None
        )
        self._previous_state = None
        self._applied = None

    def reset(self) -> None:
        self.delay.reset()
        if self.observer is not None:
            self.observer.reset()
        self._previous_state = None
        self._applied = None

    def correct(self, measured, nominal_disturbance=None):
        """Return ``(x_pred, u_prev, d_hat)`` for the upcoming solve."""

        state = np.asarray(measured, dtype=float).reshape(self.model.n_state)
        if self.observer is not None and self._previous_state is not None and self._applied is not None:
            self.observer.update(self._previous_state, self._applied, state)
        predicted, previous = self.delay.predict(state, nominal_disturbance)
        if self.observer is None:
            bias = np.zeros(self.model.n_state)
        else:
            bias = np.array(self.observer.d_hat, dtype=float, copy=True)
        return predicted, previous, bias

    def push(self, measured, applied, issued=None) -> None:
        """Remember the command the plant just received, and queue the one just solved."""

        self._previous_state = np.asarray(measured, dtype=float).reshape(self.model.n_state).copy()
        self._applied = np.asarray(applied, dtype=float).reshape(self.model.n_input).copy()
        self.delay.push(self._applied if issued is None else issued)
