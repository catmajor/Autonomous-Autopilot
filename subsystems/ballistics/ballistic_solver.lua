-- Ballistic Solver in Lua
-- Uses the Advanced Math library: https://techtastic.github.io/Advanced-Math/index.html
-- Requires: matrix module (for matrix ops and linear solve)


-- ─────────────────────────────────────────────
-- Helper: build a 3x1 column matrix from three scalars
-- ─────────────────────────────────────────────
local function vec3(x, y, z)
    return matrix.from2DArray({{x}, {y}, {z}})
end

-- Helper: get element [row] from a 3x1 column matrix
local function vget(v, row)
    return v[row][1]
end

-- Helper: Frobenius norm of a column vector (= Euclidean norm)
local function norm3(v)
    return v:frobeniusNorm()
end

-- ─────────────────────────────────────────────
-- direction(alpha, beta) -> 3x1 unit column vector
-- ─────────────────────────────────────────────
local function direction(alpha, beta)
    return vec3(
        math.cos(beta) * math.sin(alpha),
        math.sin(beta),
        math.cos(beta) * math.cos(alpha)
    )
end

-- ─────────────────────────────────────────────
-- residual(...) -> 3x1 column matrix
-- ─────────────────────────────────────────────
local function residual(alpha, beta, t,
                         cannon_pos, target_pos,
                         muzzle_length, muzzle_speed,
                         gravity, k)
    local u = direction(alpha, beta)
    local ekt = math.exp(-k * t)
    local A   = (1.0 - ekt) / k
    local B   = (k * t - 1.0 + ekt) / (k * k)

    -- position = cannon_pos + (muzzle_length + A*muzzle_speed)*u + B*gravity
    local position = cannon_pos
        + u * (muzzle_length + A * muzzle_speed)
        + gravity * B

    return position - target_pos
end



-- ─────────────────────────────────────────────
-- jacobian(...) -> 3x3 matrix  [R_alpha | R_beta | R_t]
-- ─────────────────────────────────────────────
local function jacobian(alpha, beta, t,
                         muzzle_length, muzzle_speed,
                         gravity, k)
    local u   = direction(alpha, beta)
    local ekt = math.exp(-k * t)
    local A   = (1.0 - ekt) / k
    local scale = muzzle_length + A * muzzle_speed

    -- du/dalpha
    local u_alpha = vec3(
         math.cos(beta) * math.cos(alpha),
         0.0,
        -math.cos(beta) * math.sin(alpha)
    )

    -- du/dbeta
    local u_beta = vec3(
        -math.sin(beta) * math.sin(alpha),
         math.cos(beta),
        -math.sin(beta) * math.cos(alpha)
    )

    -- dR/dalpha = scale * u_alpha
    local R_alpha = u_alpha * scale

    -- dR/dbeta = scale * u_beta
    local R_beta  = u_beta  * scale

    -- dR/dt = muzzle_speed * exp(-k*t) * u + A * gravity
    local R_t = u * (muzzle_speed * ekt) + gravity * A

    -- Build 3x3 Jacobian by horizontal stacking: [R_alpha | R_beta | R_t]
    local J = R_alpha:hstack(R_beta):hstack(R_t)
    return J
end

-- ─────────────────────────────────────────────
-- solve_ballistic(...)
-- Newton–Raphson iteration: J * delta = -R
-- ─────────────────────────────────────────────
local function solve_ballistic_backward(
    cannon_pos, target_pos,
    muzzle_length, muzzle_speed,
    gravity, k,
    alpha0, beta0, t0,
    tolerance, max_iters
)
    tolerance = tolerance or 1e-6
    max_iters = max_iters or 20

    local alpha = alpha0
    local beta  = beta0
    local t     = t0

    for i = 0, max_iters - 1 do
        -- Compute residual
        local R     = residual(alpha, beta, t,
                               cannon_pos, target_pos,
                               muzzle_length, muzzle_speed,
                               gravity, k)
        local error = norm3(R)

        if error < tolerance then break end

        -- Compute Jacobian
        local J = jacobian(alpha, beta, t,
                           muzzle_length, muzzle_speed,
                           gravity, k)

        -- Solve J * delta = -R  →  delta = J \ (-R)
        local neg_R = -R
        local delta = matrix.solve(J, neg_R)

        -- Update parameters
        alpha = alpha + vget(delta, 1)
        beta  = beta  + vget(delta, 2)
        t     = t     + vget(delta, 3)
    end

    return alpha, beta, t
end

local function solve_ballistic_forward(
    cannon_pos, alpha, beta, muzzle_length,
    muzzle_speed, gravity, k, t
)
    local u = direction(alpha, beta)
    local ekt = math.exp(-k * t)
    local A   = (1.0 - ekt) / k
    local B   = (k * t - 1.0 + ekt) / (k * k)
    -- position = cannon_pos + (muzzle_length + A*muzzle_speed)*u + B*gravity
    local position = cannon_pos
        + u * (muzzle_length + A * muzzle_speed)
        + gravity * B
    return vget(position, 1), vget(position, 2), vget(position, 3)
end

-- ─────────────────────────────────────────────
-- Main – mirrors the Python test case exactly
-- ─────────────────────────────────────────────
local cannon_pos  = vec3(0.0,  0.0,   0.0)
local target_pos  = vec3(100.0, 0.0,  100.0)
local g           = vec3(0.0,  -9.81, 0)   -- same non-standard gravity as Python
local muzzle_speed  = 40.0
local muzzle_length = 5.0
local k             = 0.01

-- Initial guesses (mirror Python logic)
local dx         = vget(target_pos, 1) - vget(cannon_pos, 1)
local dy         = vget(target_pos, 2) - vget(cannon_pos, 2)
local dz         = vget(target_pos, 3) - vget(cannon_pos, 3)
local alpha0     = math.atan2(dx, dz)
local horizontal = math.sqrt(dx*dx + dz*dz)
local beta0      = math.atan2(dy, horizontal)
local dist       = math.sqrt(dx*dx + dy*dy + dz*dz)
local t0         = dist / muzzle_speed

local alpha, beta, t = solve_ballistic_backward(
    cannon_pos, target_pos,
    muzzle_length, muzzle_speed,
    g, k,
    alpha0, beta0, t0
)

local x,y,z = solve_ballistic_forward(
    cannon_pos, alpha, beta, muzzle_length,
    muzzle_speed, g, k, t
)

print(string.format("\nalpha = %.8f", alpha))
print(string.format("beta  = %.8f", beta))
print(string.format("t     = %.8f", t))

print("\nPredicted impact point:")
print(string.format("x = %.8f", x))
print(string.format("y = %.8f", y))
print(string.format("z = %.8f", z))

return {solve_ballistic_backward, solve_ballistic_forward}
