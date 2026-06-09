-- subsystems/ballistics/main.lua
-- Cannon ballistic computer.
-- Controls yaw and pitch bearings, solves ballistic trajectory, fires cannon.
--
-- Config (D.CONFIGS.BALLISTICS):
--   D.CONFIGS.BALLISTICS = {
--     HOSTNAME     = "ballistics",
--     MODEM        = "top",
--     PEERS        = {"autopilot", "gps1", "gps2", "gps3"},
--     MUZZLE_SPEED  = 80,       -- blocks/s
--     MUZZLE_LENGTH = 5,        -- blocks
--     DRAG_K        = 0.01,     -- drag coefficient
--     GPS_OFFSET   = {X=0, Y=0, Z=0},  -- cannon pivot in ship true frame
--   }
--
-- Peripheral layout (fill in names/sides in config):
--   D.PERIPHERALS.CANNON = {
--     YAW_ROTATOR   = "...",   -- bearing that drives yaw rotation
--     YAW_SENSOR    = "...",   -- bearing that reports current yaw angle (radians, absolute)
--     PITCH_ROTATOR = "...",   -- bearing that drives pitch
--     FIRE_SIDE     = "...",   -- redstone side for firing pulse
--     RESET_SIDE    = "...",   -- redstone side for pitch-reset pulse (weaker)
--   }

package.path = package.path .. ";../../?.lua"
package.path = package.path .. ";../../../?.lua"

local ComputerPositioningService = require("subsystems/find")
local EncryptionService    = require("subsystems/encryption_service")
local Cannon               = require("subsystems/ballistics/cannon")
local D                    = require("config")

local positioning = D.POSITIONING.CANNONS[1]
local cfg = D.CANNONS[1]

local encryptionService = EncryptionService:new(
    positioning.MODEM,
    D.POSITIONING.ENV_PATH,
    positioning.HOSTNAME,
    positioning.PEERS
)


local positioningService = ComputerPositioningService:new(encryptionService, positioning)


local cannon = Cannon:new(cfg, encryptionService, positioningService)

-- Helpers
-- ---------------------------------------------------------------------------

-- ---------------------------------------------------------------------------
-- Calibration
-- ---------------------------------------------------------------------------

local SAVE_FILE = shell.dir() .. "/cannon_calibration.txt"

-- cannonPos: cannon pivot world position (3x1 matrix in ship true frame)
-- This is stored as the cannon's contraption-space position for live updates.
local calibrationData = nil  -- { contraptionPos = vector, frame = {forward,up,right} }


-- ---------------------------------------------------------------------------
-- Aiming and firing
-- ---------------------------------------------------------------------------

-- Get cannon pivot current world position using ship pose recovered from cannon sublevel.
local function getCannonWorldPos(cannon)
    local yaw         = cannon:getYaw()
    local cannonPose  = sublevel.getLastPose()
    local shipOrient  = getShipOrientation(cannonPose.orientation, yaw)
    local coMContrap  = sublevel.getCenterOfMass()

    return ComputerPositioningService.findGivenContrapPosition(
        cannonPose.position,
        coMContrap,
        calibrationData.contraptionPos,
        shipOrient
    )[1]
end

-- Transform a world-space vector.new() position into ship true frame (3x1 matrix).
local function worldToTrue(worldVec, shipOrient, frame)
    return BallisticSolver.worldToTrueFrame(worldVec, shipOrient, frame)
end

-- Solve for alpha and beta given a world-space target position.
-- Returns alpha (rad, in ship true frame), beta (rad), flight time (s).
local function solveForTarget(targetWorld, cannon)
    local yaw        = cannon:getYaw()
    local cannonPose = sublevel.getLastPose()
    local shipOrient = getShipOrientation(cannonPose.orientation, yaw)
    local frame      = calibrationData.frame
    local cfg        = D.CONFIGS.BALLISTICS

    -- Predict position in 1 second using cannon sublevel velocity (world frame)
    local vel        = sublevel.getVelocity()
    local futurePos  = getCannonWorldPos(cannon) + vel * 1.0

    -- Transform cannon pivot and target into ship true frame (3x1 matrices)
    local cannonTrue = worldToTrue(futurePos,    shipOrient, frame)
    local targetTrue = worldToTrue(targetWorld,  shipOrient, frame)

    -- Ship velocity in true frame
    local velTrue    = worldToTrue(vel, shipOrient, frame)

    -- Gravity in true frame: (0, -10, 0)
    local gravity    = matrix.from2DArray({{0}, {-10}, {0}})

    -- Initial guesses
    local alpha0, beta0, t0 = BallisticSolver.initialGuess(
        cannonTrue, targetTrue, cfg.MUZZLE_SPEED
    )

    -- Handedness: flip alpha if right is -Z
    local h = getHandedness(frame)
    alpha0  = h * alpha0

    local alpha, beta, t = BallisticSolver.solve(
        cannonTrue, targetTrue,
        cfg.MUZZLE_LENGTH, cfg.MUZZLE_SPEED,
        velTrue,
        gravity, cfg.DRAG_K,
        alpha0, beta0, t0
    )

    -- Flip alpha back to bearing convention
    alpha = h * alpha

    return alpha, beta, t
end

local function remoteAimAndFire(x,y,z,pitch,time, allowFire)
end
  


-- ---------------------------------------------------------------------------
-- Main
-- ---------------------------------------------------------------------------


if not positioningService.isManuallyCalibrated then
    print("[WARN] No calibration file found. Running coarse calibration before starting...")
    print("[WARN] For best results, run 'calibrate' while stationary.")
    local ok, err = pcall(function() positioningService:coarseCalibrate() end)
    if not ok then
        error("[FATAL] Coarse calibration failed, cannot start: " .. tostring(err))
    end
end



local function main()


    -- Active fire coroutine (if any)
    local activeFireCoroutine = nil

    -- Input loop (CLI)
    local function inputLoop()
        while true do
            print("\n[Ballistics] Commands: calibrate, aim <x> <y> <z>, resetpitch")
            local input = read() .. "     "
            local cmd, v1, v2, v3 = input:match("(%a+)%s*(-?%d*%.?%d*)%s*(-?%d*%.?%d*)%s*(-?%d*%.?%d*)%s*")

            if cmd == "calibrate" then
                local ok, err = pcall(function() positioningService:calibrate() end, encryptionService, cannon)
                if not ok then
                    print("[ERROR] Calibration failed: " .. tostring(err))
                end

            elseif cmd == "setYaw" and v1 ~= "" then
                cannon:unsetTarget()
                cannon:setYaw(tonumber(v1))
            elseif cmd == "setPitch" and v1 ~= "" then
                cannon:unsetTarget()
                cannon:setPitch(tonumber(v1))

            elseif cmd == "aim" and v1 ~= "" and v2 ~= "" and v3 ~= "" then
                local targetWorld = vector.new(tonumber(v1), tonumber(v2), tonumber(v3))
                local ok, err = pcall(function()
                    activeFireCoroutine = aimAndFire(targetWorld, cannon)
                end)
                if not ok then
                    print("[ERROR] Aim/fire failed: " .. tostring(err))
                end

            elseif cmd == "resetpitch" then
                local ok, err = pcall(function() cannon:resetPitch() end)
                if not ok then
                    print("[ERROR] Reset pitch failed: " .. tostring(err))
                end
            elseif cmd == "fire" then
                local ok, err = pcall(function() cannon:fire() end)
                if not ok then
                    print("[ERROR] Fire failed: " .. tostring(err))
                end

            elseif cmd == "assemble" and v1 ~= "" then
              local value = tonumber(v1) ~= 0
              print(value, v1)
              local ok, err = pcall(function() cannon:assemble(value) end)
              if not ok then
                  print("[ERROR] Assemble failed: " .. tostring(err))
              end

            else
                print("Unknown command or missing arguments. "..cmd.." "..v1.." "..v2.." "..v3)
            end
        end
    end

    -- Network command loop
    local function networkLoop()
        print("[Ballistics] Network ready as '" .. positioning.HOSTNAME .. "', waiting for commands...")
        while true do
            local sender, msg = encryptionService:dispatch()
            if sender and msg then
                local cmd = msg.request

                if cmd == "calibrate" then
                    local ok, err = pcall(function() positioningService:calibrate() end, encryptionService, cannon)
                    if ok then
                        encryptionService:send(sender, textutils.serialize({"ok"}))
                    else
                        encryptionService:send(sender, textutils.serialize({"error", tostring(err)}))
                    end

                elseif cmd == "aim" then
                  --[[
                    req
                    {
                      request = "aim",
                      aimtype = "aim" | "fireatwill"
                      x = number,
                      y = number,
                      z = number,
                      pitch = number,
                      time = number
                    }
                    res {
                      request = "aiminfo",
                      timestamp = number,
                      reloading = bool,
                      error = number
                    }
                  --]]
                    local targetWorld = vector.new(msg.x, msg.y, msg.z)
                    local timestamp = os.epoch("utc") / 1000.0
                    local error = cannon:setTarget(
                      targetWorld.x,
                      targetWorld.y,
                      targetWorld.z,
                      msg.pitch,
                      msg.time,
                      msg.aimtype == "fireatwill"
                    )
                    encryptionService:send(sender, textutils.serialize({
                      request = "aiminfo",
                      timestamp = timestamp,
                      reloading = cannon.isReloading,
                      error = error
                    }))

                elseif cmd == "resetpitch" then
                    local ok, err = pcall(function() cannon:resetPitch() end)
                    if ok then
                        encryptionService:send(sender, textutils.serialize({"ok"}))
                    else
                        encryptionService:send(sender, textutils.serialize({"error", tostring(err)}))
                    end
                elseif cmd == "setPitch" and msg.angle ~= nil then
                    cannon:unsetTarget()
                    local ok, err = pcall(function() cannon:setPitch(msg.angle) end)
                    if ok then
                        encryptionService:send(sender, textutils.serialize({"ok"}))
                    else
                        encryptionService:send(sender, textutils.serialize({"error", tostring(err)}))
                    end
                elseif cmd == "fire" then
                    local ok, err = pcall(function() cannon:fire() end)
                    if ok then
                        encryptionService:send(sender, textutils.serialize({"ok"}))
                    else
                        encryptionService:send(sender, textutils.serialize({"error", tostring(err)}))
                    end
                elseif cmd == "unsetTarget" then 
                    local ok, err = pcall(function() cannon:unsetTarget() end)
                    if ok then
                        encryptionService:send(sender, textutils.serialize({"ok"}))
                    else
                        encryptionService:send(sender, textutils.serialize({"error", tostring(err)}))
                    end
                else
                    encryptionService:send(sender, textutils.serialize({"error", "unknown command"}))
                end
            end
        end
    end

    -- Coroutine ticker: resumes the active fire coroutine each tick if running
    local function coroutineTicker()
        while true do
            cannon:update()
            os.sleep(0.1)
        end
    end

    parallel.waitForAny(inputLoop, networkLoop, coroutineTicker)
end

main()
