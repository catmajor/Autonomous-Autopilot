local FlightController = require("flight_controller")
local GUI = require("gui")
local gui = GUI:new()
local controller = FlightController.new()
gui:bindAutopilotToggle(function() controller:toggleAutopilot() end)
controller:addAutopilotToggleListener(function(enabled) gui:setAutopilotButtonState(enabled) end)

local then_t = os.epoch("utc")/1000.0
function tick()
    local now_t = os.epoch("utc")/1000.0
    local dt = now_t - then_t
    then_t = now_t
    local info = controller:update(dt)
    gui:update(info)
end

local function control_loop()
    while true do
      tick()
      os.sleep(0.1)
    end
end

local function inputLoop()
  while true do
    print("\nCommands: alt <num>, roll <num>, pitch <num>, stabilizer <num>, toggle_autopilot")
    local input = read() .. "     "
    local cmd, value1, value2, value3 = input:match("(%a+)%s*(-?%d*%.?%d*)%s*(-?%d*%.?%d*)%s*(-?%d*%.?%d*)%s*")
    if cmd and value1 ~= "" and value2 ~= "" then
      local value1 = tonumber(value1)
      local value2 = tonumber(value2)
      local value3 = value3 ~= "" and tonumber(value3) or nil
      if cmd == "autoset" then
          controller:setAutopilotDestination(value1, value2, value3)
          print("Autopilot set to x:" .. value1 .. " y:" .. value2 .. " yaw:" .. value3)
      else
        print("Unknown command")
      end
    elseif cmd and value1 ~= "" then
      local value = tonumber(value1)
      if cmd == "alt" then
          controller.targetAlt = value
          print("Target altitude set to " .. value)
      elseif cmd == "roll" then
          controller.targetRoll = value
          print("Target roll set to " .. value)
      elseif cmd == "pitch" then
          controller.targetPitch = value
          print("Target pitch set to " .. value)
      elseif cmd == "stabilizer" then
          controller:setHorizontalStabilizers(value)
          print("Horizontal stabilizers set to " .. value)                
      else
          print("Unknown command")
      end
    elseif cmd then
      if cmd == "auto" then
        controller:toggleAutopilot()
        elseif cmd == "autodiag" then
      controller:printAutopilotDiagnostics()
      else
          print("Unknown command")
      end
    else
    
      print("Format: alt 100 | roll 0 | pitch 0")
    end
  end
end

function rungui()
  gui:run()
end

os.sleep(1)
parallel.waitForAny(inputLoop, control_loop, rungui)
