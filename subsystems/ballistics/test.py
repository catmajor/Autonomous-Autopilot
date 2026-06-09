import numpy as np
def direction(alpha, beta):
    return np.array([
        np.cos(beta) * np.cos(alpha),
        np.cos(beta) * np.sin(alpha),
        np.sin(beta)
    ])
def residual(alpha, beta, t,
             cannon_pos,
             target_pos,
             muzzle_length,
             muzzle_speed,
             gravity,
             k):
    u = direction(alpha, beta)
    A = (1.0 - np.exp(-k * t)) / k
    B = (k * t - 1.0 + np.exp(-k * t)) / (k * k)
    position = (
        cannon_pos
        + (muzzle_length + A * muzzle_speed) * u
        + B * gravity
    )
    return position - target_pos
def jacobian(alpha, beta, t,
             muzzle_length,
             muzzle_speed,
             gravity,
             k):
    u = direction(alpha, beta)
    A = (1.0 - np.exp(-k * t)) / k
    scale = muzzle_length + A * muzzle_speed
    # du/dalpha
    u_alpha = np.array([
        -np.cos(beta) * np.sin(alpha),
         np.cos(beta) * np.cos(alpha),
         0.0
    ])
    # du/dbeta
    u_beta = np.array([
        -np.sin(beta) * np.cos(alpha),
        -np.sin(beta) * np.sin(alpha),
         np.cos(beta)
    ])
    # dR/dalpha
    R_alpha = scale * u_alpha
    # dR/dbeta
    R_beta = scale * u_beta
    # dR/dt
    R_t = (
        muzzle_speed * np.exp(-k * t) * u
        + A * gravity
    )
    J = np.column_stack((R_alpha, R_beta, R_t))
    return J
def solve_ballistic(
    cannon_pos,
    target_pos,
    muzzle_length,
    muzzle_speed,
    gravity,
    k,
    alpha0,
    beta0,
    t0,
    tolerance=1e-6,
    max_iters=20
):
    alpha = alpha0
    beta = beta0
    t = t0
    for i in range(max_iters):
        # compute residual
        R = residual(
            alpha, beta, t,
            cannon_pos,
            target_pos,
            muzzle_length,
            muzzle_speed,
            gravity,
            k
        )
        error = np.linalg.norm(R)
        print(f"iter={i}, error={error}")
        if error < tolerance:
            break
        # compute Jacobian
        J = jacobian(
            alpha, beta, t,
            muzzle_length,
            muzzle_speed,
            gravity,
            k
        )
        # solve J * delta = -R
        delta = np.linalg.solve(J, -R)
        # update
        alpha += delta[0]
        beta += delta[1]
        t += delta[2]
    return alpha, beta, t
cannon_pos = np.array([0.0, 0.0, 0.0])
target_pos = np.array([100.0, 0.0, 0.0])
g = np.array([0.0, 1.0, -9.81])
muzzle_speed = 40
muzzle_length = 5.0
k = 0.01
d = target_pos - cannon_pos
alpha0 = np.arctan2(d[1], d[0])
horizontal = np.linalg.norm(d[:2])
beta0 = np.arctan2(d[2], horizontal)
t0 = np.linalg.norm(d) / muzzle_speed
alpha, beta, t = solve_ballistic(
    cannon_pos,
    target_pos,
    muzzle_length=5,
    muzzle_speed=muzzle_speed,
    gravity=g,
    k=k,
    alpha0=alpha0,
    beta0=beta0,
    t0=t0
    )
print(alpha, beta, t)
