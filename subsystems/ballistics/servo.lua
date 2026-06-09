package.path = package.path .. ";../../?.lua"
package.path = package.path .. ";../../../?.lua"
require("util")

local Servo = {}
Servo.__index = Servo

-- Create a new servo controller
function Servo.new(config, rotationspeedcontroller, bearing)
    local self = setmetatable({}, Servo)

    -- tuning parameters
    self.kp = config.kp or 1          -- RPM per degree (or rad, your choice)bb
    self.max_rpm = config.max_rpm or 96
    self.tolerance = config.tolerance or 0

    self.rotationspeedcontroller = rotationspeedcontroller
    self.bearing = bearing

    -- state
    self.target = 0
    self.position = 0
    self.output_rpm = 0

    self.wrap_angles = config.wrap_angles or false

    return self
end

-- Set desired position
function Servo:setAngle(pos)
    print(pos, self.config.servo_min, self.config.servo_max)
    if self.config.servo_max and self.config.servo_min then
        pos = wrap(pos)
        pos = clamp(pos, self.config.servo_min, self.config.servo_max)
    end
    self.target = pos
    self:update()
end

function Servo:getAngle()
    return self.bearing.getTargetAngle()
end


function Servo:update()
    local error = math.deg(self.target) - self.bearing.getTargetAngle()

    if self.wrap_angles then
        error = wrap(error)
    end

    -- deadband
    if math.abs(error) < self.tolerance then
        self.output_rpm = 0
        return 0
    end

    -- P controller → velocity command
    local rpm = self.kp * error

    -- limit output
    rpm = clamp(rpm, -self.max_rpm, self.max_rpm)

    self.output_rpm = -rpm
    self.rotationspeedcontroller.setSpeed(-rpm)
end

-- get last computed command
function Servo:getOutput()
    return self.output_rpm
end

return Servo
