-- Computer positioning utilities, frame calibration, and per-computer calibration service.
--
-- True frame convention: forward = (1,0,0), up = (0,1,0), right = (0,0,1)
-- GPS triangle layout (top-down view, all at same Y):
--          gps1
--   gps2          gps3
-- forward = midpoint(gps2,gps3) - gps1
-- right   = gps3 - gps2

package.path = package.path .. ";../?.lua"
package.path = package.path .. ";../../?.lua"
require("util")

local ComputerPositioningService = {}
ComputerPositioningService.__index = ComputerPositioningService

local SAVE_FILE = shell.dir() .. "/contraption_frame_data.txt"
local GPS1_TARGET = "gps1"
local GPS2_TARGET = "gps2"
local GPS3_TARGET = "gps3"

-- Internal helpers

local function restoreVector(t)
  local dummy = vector.new(0, 0, 0)
  setmetatable(t, getmetatable(dummy))
  return t
end

local function rotateVec(q, v)
  local len = v:length()
  if len == 0 then return v end
  return (q * v) * len
end

local function constructMatFrom3Vec(a, b, c)
  return matrix.from2DArray({
    {a.x, b.x, c.x},
    {a.y, b.y, c.y},
    {a.z, b.z, c.z},
  })
end

--- Snaps near-integer components to integers.
local function roundVector(v, tol)
  tol = tol or 0.05
  local function snap(c)
    local r = math.floor(c + 0.5)
    return math.abs(c - r) < tol and r or c
  end
  return vector.new(snap(v.x), snap(v.y), snap(v.z))
end

local function applyBasis(v, forward, up, right)
  return forward * v.x + up * v.y + right * v.z
end

--- Queries a GPS subsystem using a promise-based request-response pattern.
local function queryGPS(encryptionService, target)
  local promise = encryptionService:expect(target)
  encryptionService:send(target, textutils.serialize({ "gps_query" }))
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

-- Static methods

--- Computes contraption-space vector from CoM to computer.
-- Returns { contraptionWtoC, computerContraption }.
function ComputerPositioningService.findContraptionVector(coMWorld, coMContraption, computerWorld, orientation)
  local WtoC = coMWorld - computerWorld
  local contraptionWtoC = rotateVec(orientation:inverse(), WtoC)
  local computerContraption = coMContraption - contraptionWtoC
  return { contraptionWtoC, computerContraption }
end

--- Computes world position from a known frame position and contraption-space offset.
function ComputerPositioningService.findComputerPosition(knownFramePos, framePosToComputer, orientation)
  local WtoC = rotateVec(orientation, framePosToComputer)
  local computerWorld = knownFramePos + WtoC
  return { computerWorld }
end

--- Computes world position from absolute contraption-space position.
function ComputerPositioningService.findGivenContrapPosition(coMWorld, coMContraption, computerContraption, orientation)
  local contraptionWtoC = computerContraption - coMContraption
  local WtoC = rotateVec(orientation, contraptionWtoC)
  local computerWorld = coMWorld + WtoC
  return { computerWorld }
end

--- Builds the true-to-contraption frame matrix from three GPS world positions.
-- Returns { trueToContrap, contrapToTrue }.
function ComputerPositioningService.buildFrame(gps1World, gps2World, gps3World, orientation)
  local midpoint = (gps2World + gps3World) * 0.5
  local forwardWorld = gps1World - midpoint
  local rightWorld = gps3World - gps2World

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

-- Constructor

--- Creates a new positioning service. Loads saved calibration if available.
-- Does NOT run calibration — call calibrate() or coarseCalibrate() after construction.
function ComputerPositioningService:new(encryptionService, config)
  local o = setmetatable({}, ComputerPositioningService)
  o.encryptionService = encryptionService
  o.config = config
  o.data = nil
  o.isManuallyCalibrated = false

  if fs.exists(SAVE_FILE) then
    local file = fs.open(SAVE_FILE, "r")
    local raw = textutils.unserialize(file.readAll())
    file.close()

    raw.trueToContrap = matrix.from2DArray({ raw.trueToContrap[1], raw.trueToContrap[2], raw.trueToContrap[3] })
    raw.contrapToTrue = matrix.from2DArray({ raw.contrapToTrue[1], raw.contrapToTrue[2], raw.contrapToTrue[3] })
    raw.contraptionPos = restoreVector(raw.contraptionPos)

    o.data = raw
    o.isManuallyCalibrated = true
    print("[ComputerPositioningService] Loaded calibration from " .. SAVE_FILE)
  else
    print("[ComputerPositioningService] WARNING: No calibration file found. " ..
      "Coarse calibration will be used — results may be imprecise.")
  end

  return o
end

-- Instance methods

--- Internal: queries GPS, builds frame, computes contraption position. Does not save.
function ComputerPositioningService:_runCalibration()
  local gps1World, gps2World, gps3World
  parallel.waitForAll(
    function() gps1World = queryGPS(self.encryptionService, GPS1_TARGET) end,
    function() gps2World = queryGPS(self.encryptionService, GPS2_TARGET) end,
    function() gps3World = queryGPS(self.encryptionService, GPS3_TARGET) end
  )
  local pose = sublevel.getLastPose()
  local coMWorld = pose.position
  local coMContrap = sublevel.getCenterOfMass()
  local orientation = pose.orientation

  local frame = ComputerPositioningService.buildFrame(
    gps1World, gps2World, gps3World, orientation
  )

  local cfg = self.config
  local offsetTrue = vector.new(cfg.GPS_OFFSET.X, cfg.GPS_OFFSET.Y, cfg.GPS_OFFSET.Z)
  local offsetRaw = mulVectorMat(frame.trueToContrap, offsetTrue)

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

  local worldPos = ComputerPositioningService.findGivenContrapPosition(
    coMWorld, coMContrap, thisContrap, orientation
  )[1]
  local worldForwardPos = ComputerPositioningService.findGivenContrapPosition(
    coMWorld, coMContrap, thisContrap + mulVectorMat(frame.trueToContrap, vector.new(0, 0, 1)), orientation
  )[1]
  print("  Pos     : " .. textutils.serialize(worldPos))
  print("  1 Block Forward: " .. textutils.serialize(worldForwardPos))

  return data
end

--- Full calibration: runs _runCalibration, saves to file, sets isManuallyCalibrated = true.
function ComputerPositioningService:calibrate()
  print("[ComputerPositioningService] Running full calibration...")
  local data = self:_runCalibration()

  local file = fs.open(SAVE_FILE, "w")
  file.write(textutils.serialize(data))
  file.close()

  self.isManuallyCalibrated = true
  print("[ComputerPositioningService] Calibration complete. Saved to " .. SAVE_FILE)
end

--- Coarse calibration: runs _runCalibration without saving. Sets isManuallyCalibrated = false.
function ComputerPositioningService:coarseCalibrate()
  print("[ComputerPositioningService] WARNING: Running coarse calibration (not saved). " ..
    "Position and frame estimates may be imprecise if contraption is in motion.")
  self:_runCalibration()
  self.isManuallyCalibrated = false
  print("[ComputerPositioningService] Coarse calibration complete.")
end

function ComputerPositioningService:getData()
  return self.data
end

function ComputerPositioningService:getContraptionPos()
  return self.data and self.data.contraptionPos or nil
end

function ComputerPositioningService:getTrueToContrap()
  return self.data and self.data.trueToContrap or nil
end

function ComputerPositioningService:getContrapToTrue()
  return self.data and self.data.contrapToTrue or nil
end

--- Extracts (yaw, pitch, roll) from the orientation quaternion in the true frame.
-- Conventions (aerospace):
--   yaw: CCW about world Y, from +X. Range (-pi, pi]
--   pitch: nose-up angle. Range [-pi/2, pi/2]
--   roll: positive when right side dips. Range [-pi/2, pi/2]
function ComputerPositioningService.getAngles(trueToContrap, orientation)
  local unitForward = mulVectorMat(trueToContrap, vector.new(0, 0, 1))
  local unitRight = mulVectorMat(trueToContrap, vector.new(1, 0, 0))
  local worldForward = rotateVec(orientation, unitForward)
  local worldRight = rotateVec(orientation, unitRight)

  worldForward = worldForward * (1 / worldForward:length())
  worldRight = worldRight * (1 / worldRight:length())

  local yaw = math.atan2(worldForward.x, worldForward.z)
  local pitch = math.asin(math.max(-1, math.min(1, worldForward.y)))
  local roll = -math.asin(math.max(-1, math.min(1, worldRight.y)))

  return {
    yaw = yaw,
    pitch = pitch,
    roll = roll,
  }
end

--- Instance wrapper for getAngles. Uses the saved frame and latest sublevel pose.
function ComputerPositioningService:getLiveAngles()
  if not self.data then return nil end
  local orientation = sublevel.getLastPose().orientation
  return ComputerPositioningService.getAngles(self.data.trueToContrap, orientation)
end

return ComputerPositioningService
