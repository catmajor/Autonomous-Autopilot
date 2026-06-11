-- Ballistic solver with drag. Uses Newton-Raphson iteration (backward)
-- and direct evaluation (forward). Relies on the Advanced Math library.

local function vec3(x, y, z)
  return matrix.from2DArray({{x}, {y}, {z}})
end

local function vget(v, row)
  return v[row][1]
end

local function norm3(v)
  return v:frobeniusNorm()
end

--- Unit direction vector from yaw (alpha) and pitch (beta).
local function direction(alpha, beta)
  return vec3(
    math.cos(beta) * math.sin(alpha),
    math.sin(beta),
    math.cos(beta) * math.cos(alpha)
  )
end

--- Residual: predicted position minus target position.
local function residual(alpha, beta, t,
    cannon_pos, target_pos,
    muzzle_length, muzzle_speed,
    gravity, k)
  local u = direction(alpha, beta)
  local ekt = math.exp(-k * t)
  local A = (1.0 - ekt) / k
  local B = (k * t - 1.0 + ekt) / (k * k)
  local position = cannon_pos
    + u * (muzzle_length + A * muzzle_speed)
    + gravity * B
  return position - target_pos
end

--- Jacobian of the residual w.r.t. (alpha, beta, t).
local function jacobian(alpha, beta, t,
    muzzle_length, muzzle_speed,
    gravity, k)
  local u = direction(alpha, beta)
  local ekt = math.exp(-k * t)
  local A = (1.0 - ekt) / k
  local scale = muzzle_length + A * muzzle_speed

  local u_alpha = vec3(
    math.cos(beta) * math.cos(alpha),
    0.0,
    -math.cos(beta) * math.sin(alpha)
  )

  local u_beta = vec3(
    -math.sin(beta) * math.sin(alpha),
    math.cos(beta),
    -math.sin(beta) * math.cos(alpha)
  )

  local R_alpha = u_alpha * scale
  local R_beta = u_beta * scale
  local R_t = u * (muzzle_speed * ekt) + gravity * A

  return R_alpha:hstack(R_beta):hstack(R_t)
end

--- Newton-Raphson solver: given target and initial guesses, refines (yaw, pitch, time).
local function solve_ballistic_backward(
    cannon_pos, target_pos,
    muzzle_length, muzzle_speed,
    gravity, k,
    alpha0, beta0, t0,
    tolerance, max_iters)
  tolerance = tolerance or 1e-6
  max_iters = max_iters or 20

  local alpha = alpha0
  local beta = beta0
  local t = t0

  for i = 0, max_iters - 1 do
    local R = residual(alpha, beta, t,
      cannon_pos, target_pos,
      muzzle_length, muzzle_speed,
      gravity, k)
    local error = norm3(R)
    if error < tolerance then break end

    local J = jacobian(alpha, beta, t,
      muzzle_length, muzzle_speed,
      gravity, k)

    local neg_R = -R
    local delta = matrix.solve(J, neg_R)

    alpha = alpha + vget(delta, 1)
    beta = beta + vget(delta, 2)
    t = t + vget(delta, 3)
  end

  return alpha, beta, t
end

--- Forward evaluation: given (yaw, pitch, time), returns predicted impact point.
local function solve_ballistic_forward(
    cannon_pos, alpha, beta, muzzle_length,
    muzzle_speed, gravity, k, t)
  local u = direction(alpha, beta)
  local ekt = math.exp(-k * t)
  local A = (1.0 - ekt) / k
  local B = (k * t - 1.0 + ekt) / (k * k)
  local position = cannon_pos
    + u * (muzzle_length + A * muzzle_speed)
    + gravity * B
  return vget(position, 1), vget(position, 2), vget(position, 3)
end

return { solve_ballistic_backward, solve_ballistic_forward }
