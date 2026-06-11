--- Main entry point. Sets up positioning, flight controller, cannon, GUI,
-- then runs input, network, control, and GUI loops in parallel.
local FlightController = require("flight_controller")
local GUI = require("gui")
local ComputerPositioningService = require("subsystems/find")
local EncryptionService = require("subsystems/encryption_service")
local CannonExtern = require("subsystems/ballistics/cannon_extern")
local D = require("config")

local positioning = D.POSITIONING
local encryptionService = EncryptionService:new(
  positioning.AUTOPILOT.MODEM,
  positioning.ENV_PATH,
  positioning.AUTOPILOT.HOSTNAME,
  positioning.AUTOPILOT.PEERS
)

local positioningService = ComputerPositioningService:new(encryptionService, positioning.AUTOPILOT)
local frontCannonOffset = vector.new(
  D.POSITIONING.CANNONS[1].GPS_OFFSET.X,
  D.POSITIONING.CANNONS[1].GPS_OFFSET.Y,
  D.POSITIONING.CANNONS[1].GPS_OFFSET.Z
)
local autopilotOffset = vector.new(
  positioning.AUTOPILOT.GPS_OFFSET.X,
  positioning.AUTOPILOT.GPS_OFFSET.Y,
  positioning.AUTOPILOT.GPS_OFFSET.Z
)

local frontCannon = CannonExtern:new(
  D.CANNONS[1],
  positioningService,
  frontCannonOffset - autopilotOffset,
  encryptionService
)

if not positioningService.isManuallyCalibrated then
  print("[WARN] No calibration file found. Running coarse calibration before starting...")
  print("[WARN] For best results, run 'calibrate' while stationary.")
  local ok, err = pcall(function() positioningService:coarseCalibrate() end)
  if not ok then
    error("[FATAL] Coarse calibration failed, cannot start: " .. tostring(err))
  end
end

local controller = FlightController.new(positioningService)
local gui = GUI:new()
gui:bindAutopilotToggle(function() controller:toggleAutopilot() end)
controller:addAutopilotToggleListener(function(enabled) gui:setAutopilotButtonState(enabled) end)

local then_t = os.epoch("utc") / 1000.0

local info
local function tick()
  local now_t = os.epoch("utc") / 1000.0
  local dt = now_t - then_t
  then_t = now_t
  parallel.waitForAll(
    function() info = controller:update(dt) end,
    function() frontCannon:update() end,
    function() if info then gui:update(info) end end
  )
  local update_t = os.epoch("utc") / 1000.0
  os.sleep(math.max(0, 0.1 - (update_t - now_t)))
end

--- Main control loop: runs tick() at ~10 Hz.
local function control_loop()
  while true do
    tick()
  end
end

--- Reads user commands from stdin and dispatches them.
-- Commands: alt, roll, pitch, parV, perpV, autoset, auto, autodiag, calibrate, aim, cYaw, cPitch, cFire, cToggle
local function inputLoop()
  while true do
    if not positioningService.isManuallyCalibrated then
      print("[WARN] Running on coarse calibration. Type 'calibrate' when stationary for precise positioning.")
    end
    print("\nCommands: alt <num>, roll <num>, pitch <num>, parV <num>, perpV <num>, autoset <x> <z> <yaw>, auto, autodiag, calibrate")
    local input = read() .. "     "
    local cmd, value1, value2, value3 = input:match("(%a+)%s*(-?%d*%.?%d*)%s*(-?%d*%.?%d*)%s*(-?%d*%.?%d*)%s*")
    local v1 = tonumber(value1)
    local v2 = tonumber(value2)
    local v3 = tonumber(value3)

    if cmd and value1 ~= "" and value2 ~= "" and value3 ~= "" then
      if cmd == "autoset" then
        controller:setAutopilotDestination(v1, v2, v3)
        print("Autopilot set to x:" .. v1 .. " y:" .. v2 .. " yaw:" .. tostring(v3))
      elseif cmd == "aim" then
        frontCannon:setTarget(v1, v2, v3)
        print("Cannon target set to x:" .. v1 .. " y:" .. v2 .. " z:" .. v3)
      else
        print("Unknown command")
      end

    elseif cmd and value1 ~= "" then
      if cmd == "alt" then
        controller.endTargetAlt = v1
        print("Target altitude set to " .. v1)
      elseif cmd == "roll" then
        controller.targetRoll = v1
        print("Target roll set to " .. v1)
      elseif cmd == "pitch" then
        controller.targetPitch = v1
        print("Target pitch set to " .. v1)
      elseif cmd == "parV" then
        controller.targetVParallel = v1
        print("Target parallel velocity set to " .. v1)
      elseif cmd == "perpV" then
        controller.targetVPerpendicular = v1
        print("Target perpendicular velocity set to " .. v1)
      elseif cmd == "cYaw" then
        frontCannon:unseTarget()
        frontCannon:setServoAngle(math.rad(v1))
        print("Cannon yaw set to " .. v1 .. " degrees")
      elseif cmd == "cPitch" then
        frontCannon.allowFire = false
        frontCannon.target = nil
        frontCannon.targetEnabled = false
        encryptionService:send("cannon_front", textutils.serialize({
          request = "cannon",
          setPitch = math.rad(v1),
        }))
        print("Cannon pitch set to " .. v1 .. " degrees")
      else
        print("Unknown command")
      end

    elseif cmd then
      if cmd == "auto" then
        controller:toggleAutopilot()
      elseif cmd == "autodiag" then
        controller:printAutopilotDiagnostics()
      elseif cmd == "calibrate" then
        local ok, err = pcall(function() positioningService:calibrate() end)
        if not ok then
          print("[ERROR] Calibration failed: " .. tostring(err))
        else
          print("[OK] Calibration saved. System is now precisely calibrated.")
        end
      elseif cmd == "cFire" then
        encryptionService:send("cannon_front", textutils.serialize({
          request = "cannon",
          action = "fire",
        }))
      elseif cmd == "cToggle" then
        frontCannon.allowFire = not frontCannon.allowFire
        print("Cannon fire at will " .. (frontCannon.allowFire and "enabled" or "disabled"))
      else
        print("Unknown command")
      end

    else
      print("Format: alt 100 | roll 0 | pitch 0")
    end
  end
end

--- Listens for network messages, forwarding setYaw requests to the cannon.
local function networkLoop()
  while true do
    local author, message = encryptionService:dispatch()
    if message then
      if message.request == "setYaw" then
        if author == frontCannon.config.id then
          frontCannon:setServoAngle(message.angle)
        end
        print("Received setYaw from " .. tostring(author) .. ": " .. textutils.serialize(message))
      elseif message[1] == "ok" then
        print("[Cannon] " .. "ok")
      elseif message[1] == "error" then
        print("[Cannon] " .. tostring(message[2]))
      end
    end
  end
end

local function rungui()
  gui:run()
end

os.sleep(1)
parallel.waitForAny(inputLoop, networkLoop, control_loop, rungui)
