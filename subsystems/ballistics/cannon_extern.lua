require("util")
local solvers = require("subsystems/ballistics/ballistic_solver")
local ballistic_backward = solvers[1]
local ballistic_forward = solvers[2]
local ComputerPositioningService = require("subsystems/find")
package.path = package.path .. ";../../?.lua"
package.path = package.path .. ";../../../?.lua"

local CannonExtern = {}
CannonExtern.__index = CannonExtern

function CannonExtern:new(config, positioningService, compToCannonTrue, encryptionService)
  local self = setmetatable({}, CannonExtern)
  self.config = config
  self.encryptionService = encryptionService
  self.positioningService = positioningService
  self.compToCannonTrue = compToCannonTrue
  self.targetAngle = math.rad(0)
  self.target = nil
  self.targetEnabled = false
  self.allowFire = false
  return self
end

function CannonExtern:update()
    local actual = math.rad(self.config.BEARING.getTargetAngle())
    local error = self.targetAngle - actual
    error = wrap(error)
    local rpm = self.config.kp * error
    rpm = clamp(rpm, -self.config.max_rpm, self.config.max_rpm)
    self.config.MOTOR.setSpeed(rpm)
    if self.target and self.targetEnabled then
      local comWorldPose = sublevel.getLastPose()
      local comContrap = sublevel.getCenterOfMass()
      local compContrap = self.positioningService:getContraptionPos()
      local trueToWorld = matrix.fromQuaternion(comWorldPose.orientation) * self.positioningService:getTrueToContrap()
      local compToCannonWorld = mulVectorMat(trueToWorld, self.compToCannonTrue)
      local compPositionWorld = ComputerPositioningService.findGivenContrapPosition(
        comWorldPose.position,
        comContrap,
        compContrap,
        comWorldPose.orientation
      )[1]
      local cannonPosWorld = compPositionWorld + compToCannonWorld
      local targetForward = vector.new(ballistic_forward(
        matrix.from2DArray({{0}, {0}, {0}}), self.yaw_est, self.pitch_est, self.config.muzzle_len,
        self.config.muzzle_velocity, matrix.from2DArray(self.config.gravity),
        self.config.k, self.time_est
      ))
      local targetVector = self.target - cannonPosWorld
      local worldToTrue = trueToWorld:inverse()
      local targetTrue = mulVectorMat(worldToTrue, targetVector)
      local worldG = matrix.from2DArray(self.config.gravity)
      local gravityTrueColMat = worldToTrue * worldG
      local zeroColMat = matrix.from2DArray({{0}, {0}, {0}})
      local targetTrueColMat = matrix.from2DArray({{targetTrue.x}, {targetTrue.y}, {targetTrue.z}})
      self.yaw_est, self.pitch_est, self.time_est = ballistic_backward(
        zeroColMat, targetTrueColMat, self.config.muzzle_len, self.config.muzzle_velocity,
        gravityTrueColMat, self.config.k, self.yaw_est, self.pitch_est, self.time_est
      )
      self:setServoAngle(self.yaw_est)
      local fireType = "aim"
      if self.allowFire then
        fireType = "fireatwill"
      end
      self.encryptionService:send(self.config.id, textutils.serialize({
        request = "aim",
        aimtype = fireType,
        x = self.target.x,
        y = self.target.y,
        z = self.target.z,
        pitch = self.pitch_est,
        yaw = self.yaw_est,
        time = self.time_est
      }))
    end
end

function CannonExtern:setTarget(x,y,z)
  self.targetEnabled = true
  local comWorldPose = sublevel.getLastPose()
  local comContrap = sublevel.getCenterOfMass()
  local compContrap = self.positioningService:getContraptionPos()
  local trueToWorld = matrix.fromQuaternion(comWorldPose.orientation) * self.positioningService:getTrueToContrap()
  local compToCannonWorld = mulVectorMat(trueToWorld, self.compToCannonTrue)
  local compPositionWorld = ComputerPositioningService.findGivenContrapPosition(
    comWorldPose.position,
    comContrap,
    compContrap,
    comWorldPose.orientation
  )[1]
  local cannonPosWorld = compPositionWorld + compToCannonWorld
  self.target = vector.new(x,y,z)
  local targetVector = self.target - cannonPosWorld
  local worldToTrue = trueToWorld:inverse()
  local targetTrue = mulVectorMat(worldToTrue, targetVector)
  self.yaw_est = math.atan2(targetTrue.x, targetTrue.z)
  local horizontal = math.sqrt(targetTrue.x^2 + targetTrue.z^2)
  self.pitch_est = math.atan2(targetTrue.y, horizontal)
  self.time_est = targetVector:length() / self.config.muzzle_velocity
  self.allowFire = false
end

function CannonExtern:unseTarget()
  self.allowFire = false
  self.encryptionService:send(self.config.id, textutils.serialize({
    request = "unsetTarget",
  }))
  self.targetEnabled = false
end

function CannonExtern:setServoAngle(angle)
  if self.config.servo_max and self.config.servo_min then
    angle = wrap(angle)
    angle = clamp(angle, self.config.servo_min, self.config.servo_max)
  end
  self.targetAngle = angle
end

return CannonExtern
