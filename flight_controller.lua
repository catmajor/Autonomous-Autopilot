local D = require("config")
local PID = require("pid")
local ThrusterGroups = require("thrust_groups")
local MonoThrusterGroup = ThrusterGroups.MonoThrusterGroup
local Autopilot = require("dubins_autopilot")
local Vector = require("vector")

local FlightController = {}
FlightController.__index = FlightController

local function transformToCoM(computerPos)
  local offset = Vector:new(D.CONFIGS.AUTOPILOT.COM.offset_x, D.CONFIGS.AUTOPILOT.COM.offset_y)
  return {computerPos[1] + offset:rotate(computerPos[2]), computerPos[2]}
end



local function generateStabilizerThrusterFuncsList(base_relay)
  return {
    function(value) base_relay.setAnalogOutput("right", value) end,
    function(value) base_relay.setAnalogOutput("left", value) end
  }
end


function FlightController.new()
    local self = setmetatable({}, FlightController)
    -- event listener lists
    self.onAutopilotToggle = {}
    -- PID controllers
    self.rollPID  = PID.new(D.CONFIGS.STABILIZATION.ROLL)
    self.pitchPID = PID.new(D.CONFIGS.STABILIZATION.PITCH)
    self.altPID   = PID.new(D.CONFIGS.STABILIZATION.ALT)
    -- targets
    self.targetRoll  = 0
    self.targetPitch = 0
    self.targetAlt   = 200
    -- thrusters
  
    self.NE = MonoThrusterGroup:new(generateStabilizerThrusterFuncsList(D.BALLOON.NE), 16, true)
    self.NW = MonoThrusterGroup:new(generateStabilizerThrusterFuncsList(D.BALLOON.NW), 16, true)
    self.SE = MonoThrusterGroup:new(generateStabilizerThrusterFuncsList(D.BALLOON.SE), 16, true)
    self.SW = MonoThrusterGroup:new(generateStabilizerThrusterFuncsList(D.BALLOON.SW), 16, true)

    self.autopilot = Autopilot:new(D.CONFIGS.AUTOPILOT)
  
    self.E = MonoThrusterGroup:new(
      {function(value) D.MOTORS.E.setTargetSpeed(value) end},
      256,
      false
    )
    self.W = MonoThrusterGroup:new(
      {function(value) D.MOTORS.W.setTargetSpeed(value) end},
      256,
      true
    )
    
    function sign(value)
      if value > 0 then return 1 end
      if value < 0 then return -1 end
      return 0
    end
   
    self.STABILIZERS = {}
    self.STABILIZERS.E = MonoThrusterGroup:new(
      {function(value)
        local currentAngle = D.STABILIZERS.E.SPRING.getAngle()
        local targetAngle = value - currentAngle - D.STABILIZERS.E.SPRING.getLimit()
        D.STABILIZERS.E.GEARSHIFT.rotate(math.abs(targetAngle), sign(targetAngle))
      end},
      180,
      false
    )
    self.STABILIZERS.W = MonoThrusterGroup:new(
      {function(value)
        local currentAngle = D.STABILIZERS.W.SPRING.getAngle()
        local targetAngle = value - currentAngle - D.STABILIZERS.W.SPRING.getLimit()
        D.STABILIZERS.W.GEARSHIFT.rotate(math.abs(targetAngle), sign(targetAngle))
      end},
      180,
      false
    )

    self.autopilotEnabled = false
    return self
end

function FlightController:update(dt)
  local pos = transformToCoM(D.GPS:obtainPosition())
  local speed = D.SPEED.getVelocity()
  local angles = D.GIMBAL.getAngles()
  local roll = angles[1]
  local pitch = angles[2]
  local height = D.ALTITUDE.getHeight()
  local thrust  = self.altPID:update(self.targetAlt, height, dt)
  local rollOut = self.rollPID:update(self.targetRoll, roll, dt)
  local pitchOut = self.pitchPID:update(self.targetPitch, pitch, dt)
  local base = 0.5
  local NE = base + thrust - rollOut - pitchOut
  local NW = base + thrust + rollOut - pitchOut
  local SE = base + thrust - rollOut + pitchOut
  local SW = base + thrust + rollOut + pitchOut
  self.NE:set(NE)
  self.NW:set(NW)
  self.SE:set(SE)
  self.SW:set(SW)
  local motors
  if self.autopilotEnabled and self.autopilot.path ~= nil then
    motors = self.autopilot:update(dt, pos, speed)
    self.E:set(motors.left)
    self.W:set(motors.right)
  else
    self.E:set(0)
    self.W:set(0)
    motors = {left = 0, right = 0}
  end
  return {
    autopilot = self.autopilot.path ~= nil and {
      waypoint = self.autopilot.waypoints[self.autopilot.currentWaypoint] or nil,
      waypoints = self.autopilot.waypoints,
      target = self.autopilot.waypoints[#self.autopilot.waypoints] or nil,
      path = self.autopilot.path,
    } or nil,
    current = pos,
    NE = NE,
    NW = NW,
    SE = SE,
    SW = SW,
    E = motors.left,
    W = motors.right,
    STABILIZERS = {
      E = D.STABILIZERS.E.SPRING.getAngle(),
      W = D.STABILIZERS.W.SPRING.getAngle(),
    }
  }
end

function FlightController:setHorizontalStabilizers(percent_angle)
  self.STABILIZERS.W:set(percent_angle)
  self.STABILIZERS.E:set(percent_angle)
end

function FlightController:toggleAutopilot()
  self.autopilotEnabled = not self.autopilotEnabled
  for _, callback in ipairs(self.onAutopilotToggle) do
    callback(self.autopilotEnabled)
  end
end

function FlightController:addAutopilotToggleListener(callback)
  table.insert(self.onAutopilotToggle, callback)
end

function FlightController:removeAutopilotToggleListener(callback)
  for i, cb in ipairs(self.onAutopilotToggle) do
    if cb == callback then
      table.remove(self.onAutopilotToggle, i)
      break
    end
  end
end

function FlightController:setAutopilotDestination(x, z, yaw)
    local start_pos = transformToCoM(D.GPS:obtainPosition())
    self.autopilot:setDestination(start_pos, {Vector:new(x, z), yaw})
end

function FlightController:printAutopilotDiagnostics()
    self.autopilot:printDiagnostics()
end

return FlightController
