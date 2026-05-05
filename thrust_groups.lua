local ThrusterGroup = {}
ThrusterGroup.__index = ThrusterGroup

function ThrusterGroup.new()
  error("Define specific thruster group")
end

local MonoThrusterGroup = {}
MonoThrusterGroup.__index = MonoThrusterGroup
setmetatable(MonoThrusterGroup, {__index = ThrusterGroup})

-- pretty flexible implementation allowing for both 
-- integer (redstone/speed controller) and torsion spring controls
function MonoThrusterGroup:new(setterFuncsList, deviceMax, enableFloor)
  self = setmetatable({}, MonoThrusterGroup)
  self.setterFuncsList = setterFuncsList
  self.numOutputs = #setterFuncsList
  self.deviceMax = deviceMax
  self.enableFloor = enableFloor or false
  return self
end

function MonoThrusterGroup:set(percent_value)
  local value = percent_value*self.deviceMax*self.numOutputs
  value = self.enableFloor and math.floor(value) or value
  if value < 0 then value = 0 end
  if value > self.deviceMax*self.numOutputs then value = self.deviceMax*self.numOutputs end
  for i=1, self.numOutputs do
    local output_value = math.min(self.deviceMax - 1, value)
    if output_value > 0 then self.setterFuncsList[i](output_value)
    else self.setterFuncsList[i](0) end
    value = value - output_value
  end
end

return {
  ThrusterGroup = ThrusterGroup,
  MonoThrusterGroup = MonoThrusterGroup
}

