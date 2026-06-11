--- PID controller with configurable gains, integral clamping, and optional logging.
local PID = {}
PID.__index = PID

function PID.new(config)
  if not config then
    error("provide config for PID")
  end
  return setmetatable({
    kp = config.kp,
    ki = config.ki,
    kd = config.kd,
    min = config.integral_min or -math.huge,
    max = config.integral_max or math.huge,
    log = config.log,
    integral = 0,
    prevError = 0,
  }, PID)
end

--- Advances the controller with one timestep and returns the output.
function PID:update(target, current, dt)
  local error = target - current

  self.integral = self.integral + error * dt
  self.integral = math.max(self.min, math.min(self.max, self.integral))

  local derivative = (error - self.prevError) / dt
  self.prevError = error

  if self.log then
    print("P:" .. error)
    print("I:" .. self.integral)
    print("D:" .. derivative)
    print("---")
  end

  local output =
    self.kp * error +
    self.ki * self.integral +
    self.kd * derivative

  return output
end

return PID
