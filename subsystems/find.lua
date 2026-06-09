-- find.lua
-- Computer positioning utilities, frame calibration, and per-computer calibration service.
-- Located at subsystems/find.lua
--
-- Static methods: low-level vector math, usable without instantiation.
-- Instance methods: calibration service for determining this computer's
--   contraption-space position and saving the contraption frame basis.
--
-- Config structure (D.CONFIGS.POSITIONING):
--   D.CONFIGS.POSITIONING = {
--     ENV_PATH = "Autonomous-Autopilot/.env",
--     GPS = {
--       GPS1 = { HOSTNAME = "gps1", MODEM = "top", PEERS = {"autopilot"} },
--       GPS2 = { HOSTNAME = "gps2", MODEM = "top", PEERS = {"autopilot"} },
--       GPS3 = { HOSTNAME = "gps3", MODEM = "top", PEERS = {"autopilot"} },
--     },
--     AUTOPILOT = {
--       HOSTNAME   = "autopilot",
--       MODEM      = "top",
--       PEERS      = {"gps1", "gps2", "gps3"},
--       -- GPS_OFFSET is in TRUE contraption frame: forward=(1,0,0), up=(0,1,0), right=(0,0,1)
--       GPS_OFFSET = {X = 0, Y = 0, Z = 0},
--     },
--   }
--
-- GPS triangle layout (top-down view, all at same Y):
--   gps3          gps2
--          gps1
--
--   forward = midpoint(gps2, gps3) - gps1   (points away from gps1 toward the pair)
--   right   = gps2 - gps3                   (points from gps3 toward gps2)
--   up      = (0, 1, 0)                     (always fixed in contraption space)
--
-- True frame convention:
--   forward = (1, 0, 0)
--   up      = (0, 1, 0)
--   right   = (0, 0, 1)
--
-- Applying trueToRaw (basis transform, no quaternion):
--   trueToRaw(v) = forwardRaw * v.x + upRaw * v.y + rightRaw * v.z
--
-- Files written (in script working directory):
--   contraption_frame_data.txt  -- basis vectors and this computer's contraption position
--
package.path = package.path .. ";../?.lua"
package.path = package.path .. ";../../?.lua"
require("util")

local ComputerPositioningService = {}
ComputerPositioningService.__index = ComputerPositioningService

local SAVE_FILE   = shell.dir() .. "/contraption_frame_data.txt"
local GPS1_TARGET = "gps1"
local GPS2_TARGET = "gps2"
local GPS3_TARGET = "gps3"

-- ---------------------------------------------------------------------------
-- Internal helpers
-- ---------------------------------------------------------------------------

local function restoreVector(t)
    local dummy = vector.new(0, 0, 0)
    setmetatable(t, getmetatable(dummy))
    return t
end

-- Rotate a vector by a quaternion, preserving magnitude (library always normalises result).
local function rotateVec(q, v)
    local len = v:length()
    if len == 0 then return v end
    return (q * v) * len
end

local function constructMatFrom3Vec(a,b,c)
  return matrix.from2DArray({
    {a.x, b.x, c.x},
    {a.y, b.y, c.y},
    {a.z, b.z, c.z},
  })
end


-- Round a vector's components to the nearest integer if within tolerance.
-- Used to snap basis vectors to axis-aligned directions.
local function roundVector(v, tol)
    tol = tol or 0.05
    local function snap(c)
        local r = math.floor(c + 0.5)
        return math.abs(c - r) < tol and r or c
    end
    return vector.new(snap(v.x), snap(v.y), snap(v.z))
end

-- Apply the true->raw basis transform to a vector.
-- forward, up, right are the basis vectors in raw contraption space.
-- v is expressed in true frame (forward=X, up=Y, right=Z).
local function applyBasis(v, forward, up, right)
    return forward * v.x + up * v.y + right * v.z
end

local function queryGPS(encryptionService, target)
    -- Register promise BEFORE sending, to avoid a race
    local promise = encryptionService:expect(target)
    encryptionService:send(target, textutils.serialize({"gps_query"}))
    -- Yield until dispatch() fulfills this promise
    while not promise.fulfilled do
        coroutine.yield()
    end
    local reply = promise.value
    if not reply then
        error("[ComputerPositioningService] No reply from " .. target)
    end
    if not reply[1] then
        error("[ComputerPositioningService] Malformed reply from " .. target)
    end
    return restoreVector(reply[1])
end
-- ---------------------------------------------------------------------------
-- Static methods
-- ---------------------------------------------------------------------------

-- Finds the contraption-space vector for a computer given its known world position.
-- Returns:
--   [1] contraptionWtoC     - offset vector from CoM to computer in contraption space
--   [2] computerContraption - absolute position of computer in contraption space
function ComputerPositioningService.findContraptionVector(coMWorld, coMContraption, computerWorld, orientation)
    local WtoC = coMWorld - computerWorld
    local contraptionWtoC = rotateVec(orientation:inverse(), WtoC)
    local computerContraption = coMContraption - contraptionWtoC
    return {
        contraptionWtoC,
        computerContraption,
    }
end

-- Finds a computer's world position given a known frame position and its
-- contraption-space offset from that frame. Requires CoM has not shifted.
-- Returns:
--   [1] computerWorld - world position of the computer
function ComputerPositioningService.findComputerPosition(knownFramePos, framePosToComputer, orientation)
    local WtoC = rotateVec(orientation, framePosToComputer)
    local computerWorld = knownFramePos + WtoC
    return {
        computerWorld,
    }
end

-- Finds a computer's world position given its absolute contraption-space position.
-- Returns:
--   [1] computerWorld - world position of the computer
function ComputerPositioningService.findGivenContrapPosition(coMWorld, coMContraption, computerContraption, orientation)
    local contraptionWtoC = computerContraption - coMContraption
    local WtoC = rotateVec(orientation, contraptionWtoC)
    local computerWorld = coMWorld + WtoC
    return {
        computerWorld,
    }
end

-- Derives the true contraption frame basis from three GPS world positions.
--
-- Layout (top-down):
--          gps1
--   gps2          gps3
--
-- forward = normalise(midpoint(gps2, gps3) - gps1)  in contraption space
-- right   = normalise(gps3 - gps2)                  in contraption space
-- up      = (0, 1, 0)                                always
--
-- Returns:
-- matrix to get from true pose to contraption pose
-- (1, 0, 0) bow, (0, 1, 0) up, (0, 0, 1) starboard) in that frame
function ComputerPositioningService.buildFrame(gps1World, gps2World, gps3World, orientation)
    local midpoint     = (gps2World + gps3World) * 0.5
    local forwardWorld = gps1World - midpoint
    local rightWorld   = gps3World - gps2World

    local inv = orientation:inverse()

    local forwardRaw = rotateVec(inv, forwardWorld)
    forwardRaw = forwardRaw * (1 / forwardRaw:length())
    forwardRaw = roundVector(forwardRaw)

    local rightRaw = rotateVec(inv, rightWorld)
    rightRaw = rightRaw * (1 / rightRaw:length())
    rightRaw = roundVector(rightRaw)

    local upRaw = vector.new(0, 1, 0)

    local trueToContrap = constructMatFrom3Vec(rightRaw, upRaw, forwardRaw)
    local contrapToTrue = trueToContrap:transpose()

    return {
      trueToContrap = trueToContrap,
      contrapToTrue = contrapToTrue,
    }
end

-- ---------------------------------------------------------------------------
-- Constructor
-- ---------------------------------------------------------------------------

-- encryptionService: already-initialized EncryptionService instance
-- config: per-subsystem block, e.g. D.CONFIGS.POSITIONING.AUTOPILOT
--   must contain GPS_OFFSET = {X, Y, Z} in true contraption frame
-- Does NOT run calibration — call :calibrate() or :coarseCalibrate() after construction.
function ComputerPositioningService:new(encryptionService, config)
    local o = setmetatable({}, ComputerPositioningService)
    o.encryptionService   = encryptionService
    o.config              = config
    o.data                = nil   -- holds frame + contraption position once loaded or calibrated
    o.isManuallyCalibrated = false

    if fs.exists(SAVE_FILE) then
        local file = fs.open(SAVE_FILE, "r")
        local raw = textutils.unserialize(file.readAll())
        file.close()

        raw.trueToContrap = matrix.from2DArray({raw.trueToContrap[1], raw.trueToContrap[2], raw.trueToContrap[3]})
        raw.contrapToTrue = matrix.from2DArray({raw.contrapToTrue[1], raw.contrapToTrue[2], raw.contrapToTrue[3]})

        raw.contraptionPos = restoreVector(raw.contraptionPos)

        o.data                = raw
        o.isManuallyCalibrated = true
        print("[ComputerPositioningService] Loaded calibration from " .. SAVE_FILE)
    else
        print("[ComputerPositioningService] WARNING: No calibration file found. " ..
              "Coarse calibration will be used — results may be imprecise.")
    end

    return o
end

-- ---------------------------------------------------------------------------
-- Instance methods
-- ---------------------------------------------------------------------------

-- Shared internal implementation for both calibrate() and coarseCalibrate().
-- Queries all three GPS subsystems, builds the frame, computes this computer's
-- contraption-space position, and updates self.data in memory.
-- Returns the computed data table (does not touch the file).
function ComputerPositioningService:_runCalibration()
    local gps1World, gps2World, gps3World
    parallel.waitForAll(
        function() gps1World = queryGPS(self.encryptionService, GPS1_TARGET) end,
        function() gps2World = queryGPS(self.encryptionService, GPS2_TARGET) end,
        function() gps3World = queryGPS(self.encryptionService, GPS3_TARGET) end
    )
    local pose        = sublevel.getLastPose()
    local coMWorld    = pose.position
    local coMContrap  = sublevel.getCenterOfMass()
    local orientation = pose.orientation

    local frame = ComputerPositioningService.buildFrame(
        gps1World, gps2World, gps3World, orientation
    )

    local cfg        = self.config
    local offsetTrue = vector.new(cfg.GPS_OFFSET.X, cfg.GPS_OFFSET.Y, cfg.GPS_OFFSET.Z)

    local offsetRaw  = mulVectorMat(frame.trueToContrap, offsetTrue)


    local gps1Contrap = ComputerPositioningService.findContraptionVector(
        coMWorld, coMContrap, gps1World, orientation
    )[2]

    local thisContrap = gps1Contrap + offsetRaw

    local data = {
        trueToContrap = frame.trueToContrap,
        contrapToTrue = frame.contrapToTrue,
        contraptionPos = thisContrap,
    }

    self.data = data

    -- Diagnostic output
    local worldPos = ComputerPositioningService.findGivenContrapPosition(
        coMWorld, coMContrap, thisContrap, orientation
    )[1]
    local worldForwardPos = ComputerPositioningService.findGivenContrapPosition(
        coMWorld, coMContrap, thisContrap + mulVectorMat(frame.trueToContrap, vector.new(0,0,1)), orientation
    )[1]
    print("  Pos     : " .. textutils.serialize(worldPos))
    print("  1 Block Forward: " .. textutils.serialize(worldForwardPos))

    return data
end

-- Full calibration: runs _runCalibration(), saves result to file, sets isManuallyCalibrated = true.
-- Should be run while the contraption is stationary for best precision.
function ComputerPositioningService:calibrate()
    print("[ComputerPositioningService] Running full calibration...")
    local data = self:_runCalibration()

    local file = fs.open(SAVE_FILE, "w")
    file.write(textutils.serialize(data))
    file.close()

    self.isManuallyCalibrated = true
    print("[ComputerPositioningService] Calibration complete. Saved to " .. SAVE_FILE)
end

-- Coarse calibration: runs _runCalibration() but does NOT save to file and sets
-- isManuallyCalibrated = false. Used on startup when no calibration file exists.
-- Results may be less precise if the contraption is moving.
function ComputerPositioningService:coarseCalibrate()
    print("[ComputerPositioningService] WARNING: Running coarse calibration (not saved). " ..
          "Position and frame estimates may be imprecise if contraption is in motion.")
    self:_runCalibration()
    self.isManuallyCalibrated = false
    print("[ComputerPositioningService] Coarse calibration complete.")
end

-- Returns the full calibration data table, or nil if not yet calibrated.
-- {
--   frame = { forward, up, right },
--   contraptionPos = vector
-- }
function ComputerPositioningService:getData()
    return self.data
end

-- Returns just this computer's contraption-space position vector, or nil.
function ComputerPositioningService:getContraptionPos()
    return self.data and self.data.contraptionPos or nil
end

-- Returns just the frame table { forward, up, right }, or nil.
function ComputerPositioningService:getTrueToContrap()
    return self.data and self.data.trueToContrap or nil
end

function ComputerPositioningService:getContrapToTrue()
    return self.data and self.data.contrapToTrue or nil
end

-- Conventions (aerospace):
--   yaw   - counterclockwise rotation about world Y, measured from world +X. Range: (-pi, pi]
--   pitch - angle of true-forward above/below the XZ plane. Positive = nose up. Range: [-pi/2, pi/2]
--   roll  - angle of true-right above/below the XZ plane. Positive = right side dips down. Range: [-pi/2, pi/2]
--
-- trueToContrap: matrix to get from true pose to contraption pose
-- orientation: quaternion from sublevel.getLastPose().orientation
--
-- Returns: { yaw, pitch, roll } in radians
function ComputerPositioningService.getAngles(trueToContrap, orientation)
    -- Bring true-frame basis vectors into world space.
    -- rotateVec preserves magnitude; these are unit vectors so length = 1.
    local unitForward = mulVectorMat(trueToContrap, vector.new(0, 0, 1))
    local unitRight   = mulVectorMat(trueToContrap, vector.new(1, 0, 0))
    local worldForward = rotateVec(orientation, unitForward)
    local worldRight   = rotateVec(orientation, unitRight)

    -- Normalise in case of floating point drift
    worldForward = worldForward * (1 / worldForward:length())
    worldRight   = worldRight   * (1 / worldRight:length())

    -- YAW: direction true-forward points on the XZ plane, counterclockwise from world +X.
    -- Project worldForward onto XZ plane, then atan2.
    -- atan2(z, x) gives CCW angle from +X in a standard right-handed XZ plane.
    -- Minecraft is left-handed (+Z is south/forward in vanilla), but we just want a consistent
    -- CCW convention relative to world +X, so atan2(-z, x) gives CCW when viewed from above
    -- with +X right and +Z into the screen (left-handed top-down view).
    local yaw = math.atan2(worldForward.x, worldForward.z)

    -- PITCH: angle of true-forward above/below the XZ plane.
    -- worldForward.y is the sine of the pitch angle (positive = nose up).
    local pitch = math.asin(math.max(-1, math.min(1, worldForward.y)))

    -- ROLL: angle of true-right above/below the XZ plane.
    -- When the aircraft rolls right, the right wing dips, so worldRight.y becomes negative.
    -- We negate so that roll is positive when the right side dips (standard aerospace).
    local roll = -math.asin(math.max(-1, math.min(1, worldRight.y)))

    return {
        yaw   = yaw,
        pitch = pitch,
        roll  = roll,
    }
end

-- Instance wrapper for getAngles. Reads the saved frame and queries sublevel for orientation.
-- Returns: { yaw, pitch, roll } in radians, or nil if not calibrated.
function ComputerPositioningService:getLiveAngles()
    if not self.data then return nil end
    local orientation = sublevel.getLastPose().orientation
    return ComputerPositioningService.getAngles(self.data.trueToContrap, orientation)
end

return ComputerPositioningService
