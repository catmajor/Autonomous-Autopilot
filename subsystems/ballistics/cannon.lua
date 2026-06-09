package.path = package.path .. ";../../?.lua"
package.path = package.path .. ";../../../?.lua"

local solvers = require("subsystems/ballistics/ballistic_solver")
local solve_forward = solvers[2]
local ComputerPositioningService = require("subsystems/find")
require("util")

local function runConcurrent(cannonList, methodName, ...)
  local args = { ... }
  local funcs = {}
  local results = {}
  for ind, periph in ipairs(cannonList) do
    funcs[ind] = function()
      results[ind] = periph[methodName](table.unpack(args))
    end
  end
  parallel.waitForAll(table.unpack(funcs))
  return results
end


local Cannon = {}
Cannon.__index = Cannon

function Cannon:new(config, encryptionService, computerPositioningService)
    local self = setmetatable({}, Cannon)
    self.encryptionService = encryptionService
    self.computerPositioningService = computerPositioningService
    self.config = config
    self.target = nil
    self.targetEnabled = false
    self.allowFire = false
    self.updating = false
    self.lastUpdateTime = 0
    self.pitch = 0
    self.isReloading = true
    runConcurrent(self.config.CANNON_MOUNTS, "setComputerControl", true)
    local res = runConcurrent(self.config.CANNON_MOUNTS, "assemble", true)
    local successAssmebled = true
    for ind, assembled in ipairs(res) do
      if not assembled then
        successAssmebled = false
        print("Failed to assemble cannon " .. ind)
      end
    end
    if successAssmebled then
      self.config.SECURITY.setOutput("front", true)
      sleep(0.1)
      runConcurrent(self.config.CANNON_MOUNTS, "setComputerControl", true)
      res = runConcurrent(self.config.CANNON_MOUNTS, "getInfo")
      runConcurrent(self.config.CANNON_MOUNTS, "setTargetPitch", 0)
      --cannon has issues for some reason if its not unassembled then reassembled on sable contrap
      --blame cbc devs
      sleep(0.2)
      runConcurrent(self.config.CANNON_MOUNTS, "assemble", false)
      sleep(0.2)
      runConcurrent(self.config.CANNON_MOUNTS, "assemble", true)
    end
    self.isReloading = false
    return self
end

function Cannon:setYaw(rad)
  self.encryptionService:send("autopilot", textutils.serialize({
    request = "setYaw",
    angle = rad
  }))
end

function Cannon:getPitch()
  local info = runConcurrent(self.config.CANNON_MOUNTS, "getInfo")
  return math.rad(info[1].pitch)
end

function Cannon:update(ignoretime)
  local time = os.epoch("utc") / 1000.0
  if self.targetEnabled and self.target and not self.updating and (ignoretime or time - self.lastUpdateTime > 0.05) then
    self.updating = true
    self.lastUpdateTime = time
    local targetWorld = self.target
    local cannonPos = sublevel.getLastPose()
    local comContrap = sublevel.getCenterOfMass()
    local cannonContrap = self.computerPositioningService:getContraptionPos()
    local cannonWorld = ComputerPositioningService.findGivenContrapPosition(
      cannonPos.position,
      comContrap,
      cannonContrap,
      cannonPos.orientation
    )[1]
    local cannonToTargetWorld = targetWorld - cannonWorld
    local contrapToTrue = self.computerPositioningService:getContrapToTrue()
    local transformMat = contrapToTrue * matrix.fromQuaternion(cannonPos.orientation:inverse())
    local targetTrue = mulVectorMat(transformMat, cannonToTargetWorld)
    local actualPitch = self:getPitch()
    local worldG = matrix.from2DArray(self.config.gravity)
    local gravityTrue = transformMat * worldG
    local localTargetAct = vector.new(solve_forward(
      matrix.from2DArray({{0}, {0}, {0}}), 0, actualPitch,
      self.config.muzzle_len,
      self.config.muzzle_velocity,
      gravityTrue,
      self.config.k,
      self.time
    ))
    local errorVec = targetTrue - localTargetAct
    if not self.isReloading and self.allowFire and errorVec:length() < self.config.permissible_error then
      self:fire()
    end
    self:setPitch(self.pitch)
    self.updating = false
    return errorVec:length()
  end
end

function Cannon:setTarget(x,y,z,pitch,time,allowFire)
  self.target = vector.new(x,y,z)
  self.targetEnabled = true
  self.time = time
  self:setPitch(pitch)
  if not self.isReloading then
    self.allowFire = allowFire
  end
  self:update(true)
end


function Cannon:assemble(value)
  runConcurrent(self.config.CANNON_MOUNTS, "setComputerControl", true)
  runConcurrent(self.config.CANNON_MOUNTS, "assemble", value)
end

function Cannon:setPitch(value)
  self.pitch = clamp(value, self.config.pitch_min, self.config.pitch_max)
  runConcurrent(self.config.CANNON_MOUNTS, "setComputerControl", true)
  runConcurrent(self.config.CANNON_MOUNTS, "setTargetPitch", math.deg(value))
end

function Cannon:unsetTarget()
  self.targetEnabled = false
  self.allowFire = false
end

function Cannon:fire()
  if self.isReloading then
    error("Cannon is currently reloading")
  end
  self.isReloading = true
  local info = runConcurrent(self.config.CANNON_MOUNTS, "getInfo")
  for ind, cannonInfo in ipairs(info) do
    if not cannonInfo.assembled or not cannonInfo.computerControl then
      runConcurrent(self.config.CANNON_MOUNTS, "setComputerControl", true)
      runConcurrent(self.config.CANNON_MOUNTS, "assemble", true)
      self.isReloading = false
      error("Cannon " .. ind .. " is not assembled")
    end
  end
  runConcurrent(self.config.CANNON_MOUNTS, "fire", true)
  runConcurrent(self.config.CANNON_MOUNTS, "fire", false)
  runConcurrent(self.config.CANNON_MOUNTS, "assemble", false)
  redstone.setAnalogOutput("front", 15)
  sleep(0.1)
  redstone.setAnalogOutput("front", 0)
  sleep(4)
  runConcurrent(self.config.CANNON_MOUNTS, "assemble", true)
  self.isReloading = false
end



return Cannon
