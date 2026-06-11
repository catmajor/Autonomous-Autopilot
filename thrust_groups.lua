--- Base thruster group. Subclass to implement specific thruster types.
local ThrusterGroup = {}
ThrusterGroup.__index = ThrusterGroup

function ThrusterGroup.new()
  error("Define specific thruster group")
end

--- Mono thruster group controlled by a list of setter functions.
-- Supports integer (redstone/speed controller) and torsion spring outputs.
local MonoThrusterGroup = {}
MonoThrusterGroup.__index = MonoThrusterGroup
setmetatable(MonoThrusterGroup, { __index = ThrusterGroup })

function MonoThrusterGroup:new(setterFuncsList, deviceMax, enableFloor)
  self = setmetatable({}, MonoThrusterGroup)
  self.setterFuncsList = setterFuncsList
  self.numOutputs = #setterFuncsList
  self.deviceMax = deviceMax
  self.enableFloor = enableFloor or false
  return self
end

function MonoThrusterGroup:set(percent_value)
  local value = percent_value * self.deviceMax * self.numOutputs
  value = self.enableFloor and math.floor(value) or value
  if value < 0 then value = 0 end
  if value > self.deviceMax * self.numOutputs then value = self.deviceMax * self.numOutputs end
  for i = 1, self.numOutputs do
    local output_value = math.min(self.deviceMax, value)
    if output_value > 0 then
      self.setterFuncsList[i](output_value)
    else
      self.setterFuncsList[i](0)
    end
    value = value - output_value
  end
end

--- Complex ion thruster group using a Create mod relay.
-- Distributes power across big/small thrusters. The flip flag swaps
-- NE↔NW and SE↔SW output assignments.
local ComplexIonThrusterGroup = {}
ComplexIonThrusterGroup.__index = ComplexIonThrusterGroup
setmetatable(ComplexIonThrusterGroup, { __index = ThrusterGroup })

function ComplexIonThrusterGroup:new(relay_group, flip)
  self = setmetatable({}, ComplexIonThrusterGroup)
  self.relay = relay_group
  self.flip = flip or false
  return self
end

-- Distribute normalized thrust (0-1) across big/small ion thrusters.
-- Layout: [NE, NW, SE, SW] mapped to [OUTER.right, OUTER.left, INNER.right, INNER.left].
function ComplexIonThrusterGroup:set(percent_value)
  if percent_value < 0 then percent_value = 0 end
  if percent_value > 1 then percent_value = 1 end

  local big_thruster_total = math.floor(percent_value * 30)
  local outer_big = math.ceil(big_thruster_total / 2)
  local inner_big = big_thruster_total - outer_big
  local remainder_big = ((percent_value * 30) - big_thruster_total) * 38
  local small_base = math.floor(remainder_big / 4)
  local small_remainder = remainder_big % 4

  local smalls = { small_base, small_base, small_base, small_base }
  for i = 1, small_remainder do
    smalls[i] = smalls[i] + 1
  end

  if self.flip then
    smalls[1], smalls[2], smalls[3], smalls[4] = smalls[2], smalls[1], smalls[4], smalls[3]
  end

  self.relay.OUTER.setAnalogOutput("front", outer_big)
  self.relay.INNER.setAnalogOutput("back", inner_big)
  self.relay.OUTER.setAnalogOutput("right", smalls[1])
  self.relay.OUTER.setAnalogOutput("left", smalls[2])
  self.relay.INNER.setAnalogOutput("right", smalls[3])
  self.relay.INNER.setAnalogOutput("left", smalls[4])
end

return {
  ThrusterGroup = ThrusterGroup,
  MonoThrusterGroup = MonoThrusterGroup,
  ComplexIonThrusterGroup = ComplexIonThrusterGroup,
}
