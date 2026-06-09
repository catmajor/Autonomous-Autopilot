-- test_rotator.lua

local Rotator = require("servo")

-- Change this to your actual peripheral side/name
local rotspctrl = peripheral.wrap("left")
local bearing = peripheral.wrap("top")

local rot = Rotator.new({}, rotspctrl, bearing)

local function log(msg)
    print("[TEST] " .. msg)
end

-- Helper: sleep but keep it readable in CC ticks
local function waitTicks(ticks)
    sleep(ticks * 0.05)
end

results = {}
function runTest()
  log("Starting test")
  local start = bearing.getTargetAngle()
  log("Initial angle: " .. start)

  -- Step 1: move to first angle
  log("Setting angle to 90 degrees (π/2 rad)")
  rot:setAngle(90)

  waitTicks(2) -- not enough to finish rotation
  log("Interrupting with new target: 180 degrees (π rad)")
  rot:setAngle(180)

  waitTicks(1)

  log("Interrupting again: -90 degrees (-π/2 rad)")
  rot:setAngle(-90)

  waitTicks(3)

  log("Final settling move: 0 radians")
  rot:setAngle(2.5343243)
    waitTicks(20)


  -- Let final motion complete

  log("Test complete")
  log("Final angle: " .. tostring(rot:getAngle()))


  local endpos = bearing.getTargetAngle()
  log("Actual: " .. endpos)
  results[#results+1] = {0, endpos - start}
  local file = fs.open(shell.dir().."/error.txt", "w")
  for i, err in ipairs(results) do
      file.writeLine(string.format("(%d, %f)", err[1], err[2]))
  end
end

function updateServo()
  while true do
    rot:update()
    print(rot:getAngle(), rot.output_rpm)
    sleep(0.05)
  end
end


parallel.waitForAll(runTest, updateServo)


