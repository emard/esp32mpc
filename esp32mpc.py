#!/usr/bin/env python3

# MPC Model Predictive Control example
# micropython friendly
# it runs in esp32s3 micropython without matplotlib
# takes max 6 seconds per step

import math
import time
import matplotlib.pyplot as plt

def eval_param(spec, y_val, min_val=None):
    """Evaluate a constant float or a linear function (a, b) -> a * y + b."""
    if isinstance(spec, (tuple, list)):
        val = float(spec[0]) * y_val + float(spec[1])
    else:
        val = float(spec)
    if min_val is not None and val < min_val:
        return min_val
    return val


def clamp(val, lo, hi):
    return lo if val < lo else (hi if val > hi else val)

# In the MPC simulation script, x1 is the
# internal intermediate state
# (the first-order lag state between the control
# input u and the measured output y) of the
# Second-Order Plus Dead Time (SOPDT) model.
def sopdt_step(x1, y, u_val, K_spec, tau1_spec, tau2_spec, dt):
    """Advance one forward Euler step of the SOPDT plant fed directly with u_val."""
    K_cur = eval_param(K_spec, y)
    tau1_cur = eval_param(tau1_spec, y, min_val=1e-4)
    tau2_cur = eval_param(tau2_spec, y, min_val=1e-4)
    # Stage 1 (x1): Integrates the input signal u_val scaled by the y-dependent gain K_cur with time constant tau1_cur
    x1_next = x1 + dt * (-(x1 - K_cur * u_val) / tau1_cur)
    # Stage 2 (y): Integrates x1 into the final output y with time constant tau2_cur:
    y_next = y + dt * (-(y - x1) / tau2_cur)
    return x1_next, y_next


def expand_blocks(block_vals, block_sizes, horizon):
    """Expand variable-width block values into a full horizon-length sequence."""
    seq = [0.0] * horizon
    idx = 0
    for b_idx, b_len in enumerate(block_sizes):
        val = block_vals[b_idx]
        end = min(idx + b_len, horizon)
        for k in range(idx, end):
            seq[k] = val
        idx = end
        if idx >= horizon:
            break
    while idx < horizon:
        seq[idx] = block_vals[-1]
        idx += 1
    return seq


def predict_horizon(x1_0, y_0, u_seq, K_spec, tau1_spec, tau2_spec, dt, y_pred):
    """Roll out SOPDT over horizon len(u_seq) into preallocated list y_pred."""
    horizon = len(u_seq)
    x1 = x1_0
    y = y_0
    for k in range(horizon):
        x1, y = sopdt_step(x1, y, u_seq[k], K_spec, tau1_spec, tau2_spec, dt)
        y_pred[k] = y


def minimize_box(cost_fn, x0, bounds, lr=2.0, n_iter=45, eps=1e-3, tol=1e-7):
    """Projected gradient descent with step-size decay for [(lo, hi), ...]."""
    lo = [float(b[0]) for b in bounds]
    hi = [float(b[1]) for b in bounds]
    n_vars = len(x0)
    x = [clamp(float(val), lo[i], hi[i]) for i, val in enumerate(x0)]

    best_x = list(x)
    best_cost = float(cost_fn(best_x))
    base_cost = best_cost

    span_max = max((hi[i] - lo[i] for i in range(n_vars)), default=1.0)
    base_alpha = lr * max(1.0, span_max * 0.05)

    for it in range(n_iter):
        grad = [0.0] * n_vars

        for j in range(n_vars):
            xj = x[j]
            if xj + eps <= hi[j]:
                x[j] = xj + eps
                grad[j] = (float(cost_fn(x)) - base_cost) / eps
                x[j] = xj
            elif xj - lo[j] > 1e-6:
                denom = xj - lo[j]
                x[j] = lo[j]
                grad[j] = (base_cost - float(cost_fn(x))) / denom
                x[j] = xj

        grad_norm = math.sqrt(sum(g * g for g in grad))
        if grad_norm <= 1e-6:
            break
        inv_norm = 1.0 / grad_norm
        grad = [g * inv_norm for g in grad]

        alpha = base_alpha / (1.0 + 0.15 * it)
        improved = False
        prev_best = best_cost

        for _ in range(12):
            cand = [clamp(x[j] - alpha * grad[j], lo[j], hi[j]) for j in range(n_vars)]
            cand_cost = float(cost_fn(cand))
            if cand_cost <= best_cost:
                x = cand
                best_x = list(cand)
                best_cost = cand_cost
                base_cost = cand_cost
                improved = True
                break
            alpha *= 0.5

        if not improved or (prev_best - best_cost) < tol:
            break

    return best_x


def mpc_solve(x1_0, y_0, y_ref_horizon, u_prev, block_guess, block_sizes,
              K_spec, tau1_spec, tau2_spec, delay_spec, dt,
              u_min=0.0, u_max=200.0, w_track=250.0, w_du=0.5):
    """Solve block-parameterized finite-horizon MPC minimizing tracking + move cost."""
    horizon = len(y_ref_horizon)
    n_blocks = len(block_guess)
    delay_now = eval_param(delay_spec, y_0, min_val=0.0)
    y_pred = [0.0] * horizon

    def cost_fn(block_vals):
        u_seq = expand_blocks(block_vals, block_sizes, horizon)
        predict_horizon(x1_0, y_0, u_seq, K_spec, tau1_spec, tau2_spec, dt, y_pred)
        track_err_sq = 0.0
        for k in range(horizon):
            w_k = 1.8 if k < 6 else 1.0
            e = y_pred[k] - y_ref_horizon[k]
            track_err_sq += w_k * e * e

        du_sq = (u_seq[0] - u_prev) ** 2
        for k in range(horizon - 1):
            diff_u = u_seq[k + 1] - u_seq[k]
            du_sq += diff_u * diff_u

        return w_track * track_err_sq + w_du * du_sq

    bounds = [(u_min, u_max)] * n_blocks
    opt_blocks = minimize_box(cost_fn, block_guess, bounds)
    return expand_blocks(opt_blocks, block_sizes, horizon), opt_blocks, delay_now


def simulate_mpc_linear_rise():
    t_start = time.time()

    # Time step dt = 0.2 min from 0.0 min to 45.0 min (226 steps)
    dt = 0.2
    n_steps = int(round(45.0 / dt)) + 1
    t = [round(i * dt, 10) for i in range(n_steps)]

    # MPC predictor parameter specs (guessed model)
    # Parameter specs: (a, b) means param(y) = a * y + b; scalar float means constant b
    K_mpc = (-0.005, 2.0)     # K_mpc(y) = -0.005*y + 2.0
    tau1_mpc = (-0.02, 5.0)   # tau1_mpc(y) = -0.02*y + 5.0
    tau2_mpc = (-0.01, 3.0)   # tau2_mpc(y) = -0.01*y + 3.0
    delay_mpc = (-0.01, 2.0)  # delay_mpc(y) = -0.01*y + 2.0

    # Plant simulation parameter specs (true plant)
    K_plant = (-0.004, 2.1)     # K_plant(y) = -0.004*y + 2.1
    tau1_plant = (-0.025, 4.9)  # tau1_plant(y) = -0.025*y + 4.9
    tau2_plant = (-0.009, 3.1)  # tau2_plant(y) = -0.009*y + 3.1
    delay_plant = (-0.011, 2.1) # delay_plant(y) = -0.011*y + 2.1

    # heater power at start
    u0 = 0.0

    # Linear rise reference: starts at t=5 min with slope 5.0 units/min, capped at 100.0
    slope = 5.0
    y_cap = 100.0
    y_ref = [0.0 if ti < 5.0 else min(y_cap, slope * (ti - 5.0)) for ti in t]

    # 10 blocks covering 32 steps (6.4 min) at dt = 0.2 min
    block_sizes = [1, 1, 1, 2, 2, 3, 4, 5, 6, 7]
    n_blocks = len(block_sizes)
    horizon = sum(block_sizes)

    u_min, u_max = 0.0, 200.0
    w_track = 250.0
    w_du = 0.5
    ki_err = 0.5

    x1 = [0.0] * n_steps
    y = [0.0] * n_steps
    u = [0.0] * n_steps
    block_guess = [0.0] * n_blocks
    err_int = 0.0

    for i in range(n_steps - 1):
        end_idx = min(i + 1 + horizon, n_steps)
        ref_window = list(y_ref[i + 1:end_idx])
        if len(ref_window) < horizon:
            last_ref = ref_window[-1] if ref_window else y_ref[-1]
            ref_window.extend([last_ref] * (horizon - len(ref_window)))

        u_prev = u[i - 1] if i > 0 else u0
        u_opt_seq, opt_blocks, _delay_now = mpc_solve(
            x1[i], y[i], ref_window, u_prev, block_guess, block_sizes,
            K_mpc, tau1_mpc, tau2_mpc, delay_mpc, dt,
            u_min=u_min, u_max=u_max, w_track=w_track, w_du=w_du
        )

        if t[i] >= 5.0:
            err_int += (y_ref[i] - y[i]) * dt
        u[i] = clamp(u_opt_seq[0] + ki_err * err_int, u_min, u_max)

        du_tail = opt_blocks[-1] - opt_blocks[-2] if n_blocks >= 2 else 0.0
        next_tail = clamp(opt_blocks[-1] + 0.25 * du_tail, u_min, u_max)
        block_guess = list(opt_blocks[1:]) + [next_tail]

        _delay_plant_now = eval_param(delay_plant, y[i], min_val=0.0)
        x1[i + 1], y[i + 1] = sopdt_step(x1[i], y[i], u[i], K_plant, tau1_plant, tau2_plant, dt)

    u[-1] = u[-2]
    elapsed = time.time() - t_start
    diff = [y[i] - y_ref[i] for i in range(n_steps)]

    mid_diffs = [abs(diff[i]) for i in range(n_steps) if 20.0 <= y_ref[i] <= 80.0]
    if mid_diffs:
        print(f"Elapsed: {elapsed:.2f}s | Mid-ramp (20 <= y_ref <= 80) mean |diff|: "
              f"{sum(mid_diffs)/len(mid_diffs):.4f}, max |diff|: {max(mid_diffs):.4f}")

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(9, 8.5), sharex=True)

    ax1.plot(t, y_ref, "--", label="Linear rise setpoint (slope=5.0/min, cap=100)", linewidth=2)
    ax1.plot(t, y, label="MPC output", linewidth=2)
    ax1.set(ylabel="Output y(t)", title="MPC Regulating a Linear Rise (Mismatch: MPC vs Plant SOPDT)")
    ax1.legend()
    ax1.grid(True)

    ax2.step(t, u, where="post", label="MPC control input u(t)", color="tab:orange")
    ax2.set(ylabel="Control input u(t)")
    ax2.legend()
    ax2.grid(True)

    ax3.plot(t, diff, label="y - y_ref", color="tab:red", linewidth=1.8)
    ax3.axhline(0.0, color="black", linestyle=":", linewidth=1)
    ax3.set(xlabel="Time (min)", ylabel="Difference y - y_ref")
    ax3.legend()
    ax3.grid(True)

    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    simulate_mpc_linear_rise()
