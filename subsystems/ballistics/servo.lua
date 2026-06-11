package.path = package.path .. ";../../?.lua"
package.path = package.path .. ";../../../?.lua"
require("util")

--- Proportional servo controller for a rotation speed controller + bearing.
local Servo = {}
Servo.__index = Servo

function Servo.new(config, rotationspeedcontroller, bearing)
  local self = setmetatable({}, Servo)
  self.kp = config.kp or 1
  self.max_rpm = config.max_rpm or 96
  self.tolerance = config.tolerance or 0
  self.rotationspeedcontroller = rotationspeedcontroller
  self.bearing = bearing
  self.target = 0
  self.position = 0
  self.output_rpm = 0
  self.wrap_angles = config.wrap_angles or false
  return self
end

--- Sets the desired servo angle and updates immediately.
function Servo:setAngle(pos)
  if self.config.servo_max and self.config.servo_min then
    pos = wrap(pos)
    pos = clamp(pos, self.config.servo_min, self.config.servo_max)
  end
  self.target = pos
  self:update()
end

--- Returns the current bearing angle in degrees.
function Servo:getAngle()
  return self.bearing.getTargetAngle()
end

--- P-controller update: computes RPM command from angle error.
function Servo:update()
  local error = math.deg(self.target) - self.bearing.getTargetAngle()
  if self.wrap_angles then
    error = wrap(error)
  end
  if math.abs(error) < self.tolerance then
    self.output_rpm = 0
    return 0
  end
  local rpm = self.kp * error
  rpm = clamp(rpm, -self.max_rpm, self.max_rpm)
  self.output_rpm = -rpm
  self.rotationspeedcontroller.setSpeed(-rpm)
end

--- Returns the last computed RPM output.
function Servo:getOutput()
  return self.output_rpm
end

return Servo
