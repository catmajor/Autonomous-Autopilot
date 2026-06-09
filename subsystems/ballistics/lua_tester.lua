-- subsystems/ballistics/ballistics_test.lua
-- Hardcoded test harness for the ballistic solver.
-- Writes results to ballistics_test_output.txt for the Python visualizer.
--
-- Edit the CONFIG section below to set up your test case.

package.path = package.path .. ";../../?.lua"
package.path = package.path .. ";../../../?.lua"

local BallisticSolver = require("ballistic_solver")
local vector = require("vector")
local quaternion = require("quaternion")
local matrix = require("matrix")

-- ============================================================
-- CONFIG — edit these values
-- ============================================================

-- Ship position in world space
local SHIP_WORLD_POS = vector.new(0, 64, 0)

-- Ship orientation as a quaternion {w, x, y, z}
-- Identity = no rotation (ship forward aligns with world +X)
local SHIP_ORIENTATION = quaternion.fromComponents(0, 0, 1, 0)  -- 180 deg about Y as example

-- Ship true frame basis vectors in RAW contraption space.
-- These should match what your GPS calibration would produce.
-- forward and right must be axis-aligned unit vectors.
local SHIP_FRAME = {
    forward = vector.new(1, 0, 0),   -- raw contraption +X = ship forward
    up      = vector.new(0, 1, 0),   -- raw contraption +Y = ship up (always)
    right   = vector.new(0, 0, 1),   -- raw contraption +Z = ship right
}

-- Cannon pivot offset from ship origin in ship TRUE frame
local CANNON_OFFSET_TRUE = vector.new(5, 2, 0)  -- 5 forward, 2 up, 0 right

-- Ship velocity in world space (blocks/s)
local SHIP_VELOCITY = vector.new(10, 0, 0)

-- Target position in world space
local TARGET_WORLD_POS = vector.new(150, 64, 30)

-- Cannon parameters
local MUZZLE_SPEED  = 80.0   -- blocks/s
local MUZZLE_LENGTH = 5.0    -- blocks
local DRAG_K        = 0.01
local GRAVITY_TRUE  = matrix.from2DArray({{0}, {-10}, {0}})  -- in ship true frame

-- Trajectory simulation step size (seconds)
local SIM_DT        = 0.05
local OUTPUT_FILE   = shell.dir() .. "/ballistics_test_output.txt"

-- ============================================================
-- Helpers
-- ============================================================

local function rotateVec(q, v)
    local len = v:length()
    if len == 0 then return v end
    return (q * v) * len
end

local function vecToMatrix(v)
    return matrix.from2DArray({{v.x}, {v.y}, {v.z}})
end

local function matrixToVec(m)
    return vector.new(m[1][1], m[2][1], m[3][1])
end

local function applyBasis(v, frame)
    return frame.forward * v.x + frame.up * v.y + frame.right * v.z
end

-- Transform a world vector into ship true frame (returns 3x1 matrix)
local function worldToTrue(worldVec, shipOrient, frame)
    return BallisticSolver.worldToTrueFrame(worldVec, shipOrient, frame)
end

-- Transform a true-frame 3x1 matrix back to world space (returns vector.new)
local function trueToWorld(trueMatrix, shipOrient, frame)
    -- trueMatrix components are projections onto forward/up/right
    local x = trueMatrix[1][1]
    local y = trueMatrix[2][1]
    local z = trueMatrix[3][1]
    -- Reconstruct in raw contraption space
    local raw = frame.forward * x + frame.up * y + frame.right * z
    -- Rotate into world space
    return rotateVec(shipOrient, raw)
end

local function getHandedness(frame)
    return frame.right.z >= 0 and 1 or -1
end

-- ============================================================
-- Simulate trajectory in world space
-- Returns list of {x, y, z} world positions
-- ============================================================
local function simulateTrajectory(cannonWorldPos, alpha, beta, shipOrient, frame)
    local cfg_k = DRAG_K
    -- Muzzle direction in true frame
    local dirX = math.cos(beta) * math.cos(alpha)
    local dirY = math.sin(beta)
    local dirZ = math.cos(beta) * math.sin(alpha)
    -- Initial velocity in true frame = ship velocity (true) + muzzle_dir * muzzle_speed
    local shipVelTrue = worldToTrue(SHIP_VELOCITY, shipOrient, SHIP_FRAME)
    local vx = shipVelTrue[1][1] + dirX * MUZZLE_SPEED
    local vy = shipVelTrue[2][1] + dirY * MUZZLE_SPEED
    local vz = shipVelTrue[3][1] + dirZ * MUZZLE_SPEED
    -- Start at muzzle tip (cannon pos + muzzle_length * direction) in true frame
    local cannonTrueMatrix = worldToTrue(cannonWorldPos, shipOrient, frame)
    local px = cannonTrueMatrix[1][1] + dirX * MUZZLE_LENGTH
    local py = cannonTrueMatrix[2][1] + dirY * MUZZLE_LENGTH
    local pz = cannonTrueMatrix[3][1] + dirZ * MUZZLE_LENGTH
    -- Gravity in true frame
    local gx = GRAVITY_TRUE[1][1]
    local gy = GRAVITY_TRUE[2][1]
    local gz = GRAVITY_TRUE[3][1]

    local points = {}
    local t = 0.0
    -- Integrate using analytical drag model: v(t) = v0*exp(-k*t) + g/k*(1-exp(-k*t))
    -- pos(t) = p0 + v0/k*(1-exp(-kt)) + g/k*(t - (1-exp(-kt))/k)
    -- We step numerically to get points for visualization
    while t <= 30.0 do
        local ekt = math.exp(-cfg_k * t)
        local A   = (1.0 - ekt) / cfg_k
        local B   = (cfg_k * t - 1.0 + ekt) / (cfg_k * cfg_k)
        local x_t = px + vx * A + gx * B
        local y_t = py + vy * A + gy * B
        local z_t = pz + vz * A + gz * B
        -- Transform back to world space
        local truePoint = matrix.from2DArray({{x_t}, {y_t}, {z_t}})
        local worldPoint = trueToWorld(truePoint, shipOrient, frame)
        -- Shift by ship world pos (true frame origin = ship origin)
        table.insert(points, {
            x = worldPoint.x + SHIP_WORLD_POS.x,
            y = worldPoint.y + SHIP_WORLD_POS.y,
            z = worldPoint.z + SHIP_WORLD_POS.z,
            t = t,
        })
        -- Stop if below target height (simple ground check)
        if worldPoint.y + SHIP_WORLD_POS.y < TARGET_WORLD_POS.y - 50 then break end
        t = t + SIM_DT
    end
    return points
end

-- ============================================================
-- Main
-- ============================================================

print("=== Ballistic Solver Test ===")
print("Ship pos: " .. textutils.serialize(SHIP_WORLD_POS))
print("Target:   " .. textutils.serialize(TARGET_WORLD_POS))
print("Ship vel: " .. textutils.serialize(SHIP_VELOCITY))

-- Cannon pivot in world space
local cannonOffsetRaw  = applyBasis(CANNON_OFFSET_TRUE, SHIP_FRAME)
local cannonOffsetWorld = rotateVec(SHIP_ORIENTATION, cannonOffsetRaw)
local cannonWorldPos   = SHIP_WORLD_POS + cannonOffsetWorld

print("Cannon world pos: " .. textutils.serialize(cannonWorldPos))

-- Predict cannon position in 1 second
local cannonFutureWorld = cannonWorldPos + SHIP_VELOCITY * 1.0

-- Transform to true frame
local cannonTrue = worldToTrue(cannonFutureWorld - SHIP_WORLD_POS, SHIP_ORIENTATION, SHIP_FRAME)
local targetTrue = worldToTrue(TARGET_WORLD_POS  - SHIP_WORLD_POS, SHIP_ORIENTATION, SHIP_FRAME)
local velTrue    = worldToTrue(SHIP_VELOCITY,                        SHIP_ORIENTATION, SHIP_FRAME)

print(string.format("Cannon true: (%.3f, %.3f, %.3f)",
    cannonTrue[1][1], cannonTrue[2][1], cannonTrue[3][1]))
print(string.format("Target true: (%.3f, %.3f, %.3f)",
    targetTrue[1][1], targetTrue[2][1], targetTrue[3][1]))

-- Initial guesses
local alpha0, beta0, t0 = BallisticSolver.initialGuess(cannonTrue, targetTrue, MUZZLE_SPEED)
local h = getHandedness(SHIP_FRAME)
alpha0  = h * alpha0

print(string.format("Initial guess: alpha=%.4f beta=%.4f t=%.4f", alpha0, beta0, t0))

-- Solve
local alpha, beta, flightTime = BallisticSolver.solve(
    cannonTrue, targetTrue,
    MUZZLE_LENGTH, MUZZLE_SPEED,
    velTrue,
    GRAVITY_TRUE, DRAG_K,
    alpha0, beta0, t0
)
alpha = h * alpha

print(string.format("\nSolution: alpha=%.6f rad (%.2f deg)", alpha, math.deg(alpha)))
print(string.format("          beta =%.6f rad (%.2f deg)", beta,  math.deg(beta)))
print(string.format("          t    =%.6f s", flightTime))

-- Cannon forward vector in world space (after alpha/beta)
local dirTrueMatrix = matrix.from2DArray({
    {math.cos(beta) * math.cos(alpha)},
    {math.sin(beta)},
    {math.cos(beta) * math.sin(alpha)},
})
local cannonForwardWorld = trueToWorld(dirTrueMatrix, SHIP_ORIENTATION, SHIP_FRAME)

-- Ship forward vector in world space
local shipForwardWorld = rotateVec(SHIP_ORIENTATION, SHIP_FRAME.forward)

-- Simulate trajectory
local trajectory = simulateTrajectory(cannonWorldPos, alpha, beta, SHIP_ORIENTATION, SHIP_FRAME)
print(string.format("Trajectory: %d points simulated", #trajectory))

-- Write output file
local output = {
    ship = {
        pos     = {x=SHIP_WORLD_POS.x,    y=SHIP_WORLD_POS.y,    z=SHIP_WORLD_POS.z},
        forward = {x=shipForwardWorld.x,   y=shipForwardWorld.y,  z=shipForwardWorld.z},
        up      = {x=SHIP_FRAME.up.x,      y=SHIP_FRAME.up.y,     z=SHIP_FRAME.up.z},
    },
    cannon = {
        pos     = {x=cannonWorldPos.x,     y=cannonWorldPos.y,    z=cannonWorldPos.z},
        forward = {x=cannonForwardWorld.x, y=cannonForwardWorld.y,z=cannonForwardWorld.z},
    },
    target = {
        x = TARGET_WORLD_POS.x,
        y = TARGET_WORLD_POS.y,
        z = TARGET_WORLD_POS.z,
    },
    solution = {
        alpha       = alpha,
        beta        = beta,
        flight_time = flightTime,
    },
    trajectory = trajectory,
}

local file = fs.open(OUTPUT_FILE, "w")
file.write(textutils.serialize(output))
file.close()
print("\nOutput written to: " .. OUTPUT_FILE)
