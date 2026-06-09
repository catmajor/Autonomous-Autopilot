local D = require("config")
local basalt = require("basalt")

local GUI = {}
GUI.__index = GUI

function GUI:new()
  local self = setmetatable({}, GUI)
  D.MONITORS.MAIN.setTextScale(0.5)
  self.window = basalt.createFrame()
    :setSize("100%", "100%")
    :setTerm(D.MONITORS.MAIN)
  self.infoTabs = self.window:addTabControl()
    :setPosition(1, 1)
    :setSize(122, 38)
  self.dataTab = self.infoTabs:addTab("Data")
  self.dataTabContent = self:createDataTabContent(self.dataTab)
  self.autopilotTab = self.infoTabs:addTab("Autopilot")
  self.autopilotTabContent = self:createAutopilotTabContent(self.autopilotTab)
  return self
end

function GUI:createDataTabContent(tab)
  local content = {}
  content.currentPosText = tab:addLabel()
    :setPosition(2, 2)
    :setText("Current Position: ")
  content.currentPosValueText = tab:addLabel()
    :setPosition(2, 3)
    :setText("")
  content.balloonText = tab:addLabel()
    :setPosition(35, 2)
    :setText("Balloon")
  content.NEBar = tab:addProgressBar()
    :setPosition(35, 4)
    :setSize(2, 30)
    :setBackground(colors.gray)
    :setProgressColor(colors.red)
    :setDirection("up")
  content.NEText = tab:addLabel()
    :setPosition(35, 3)
    :setText("NE")
  content.NWBar = tab:addProgressBar()
    :setPosition(38, 4)
    :setSize(2, 30)
    :setBackground(colors.gray)
    :setProgressColor(colors.red)
    :setDirection("up")
  content.NWText = tab:addLabel()
    :setPosition(38, 3)
    :setText("NW")
  content.SEBar = tab:addProgressBar()
    :setPosition(41, 4)
    :setSize(2, 30)
    :setBackground(colors.gray)
    :setProgressColor(colors.red)
    :setDirection("up")
  content.SEText = tab:addLabel()
    :setPosition(41, 3)
    :setText("SE")
  content.SWBar = tab:addProgressBar()
    :setPosition(44, 4)
    :setSize(2, 30)
    :setBackground(colors.gray)
    :setProgressColor(colors.red)
    :setDirection("up")
  content.SWText = tab:addLabel()
    :setPosition(44, 3)
    :setText("SW")
  content.motorText = tab:addLabel()
    :setPosition(48, 2)
    :setText("Motors")
  content.EBar = tab:addProgressBar()
    :setPosition(48, 4)
    :setSize(2, 30)
    :setBackground(colors.gray)
    :setProgressColor(colors.red)
    :setDirection("up")
  content.EText = tab:addLabel()
    :setPosition(48, 3)
    :setText("L")
  content.WBar = tab:addProgressBar()
    :setPosition(51, 4)
    :setSize(2, 30)
    :setBackground(colors.gray)
    :setProgressColor(colors.red)
    :setDirection("up")
  content.WText = tab:addLabel()
    :setPosition(51, 3)
    :setText("R")
  return content
end

function GUI:createAutopilotTabContent(tab)
  content = {}
  content.autopilotText = tab:addLabel()
    :setPosition(2, 2)
    :setText("Autopilot: ")
  content.autopilotButton = tab:addButton()
    :setPosition(2, 3)
    :setSize(10, 1)
    :setText("Disabled")
  content.pathText = tab:addLabel()
    :setPosition(2, 4)
    :setText("Path: ")
  content.targetText = tab:addLabel()
    :setPosition(2, 5)
    :setText("Destination: ")
  content.targetValueText = tab:addLabel()
    :setPosition(2, 6)
    :setText("")
  content.distanceText = tab:addLabel()
    :setPosition(2, 7)
    :setText("Distance to Destination: ")
  content.currentText = tab:addLabel()
    :setPosition(2, 8)
    :setText("Current Waypoint: ")
  content.currentValueText = tab:addLabel()
    :setPosition(2, 9)
    :setText("")
  content.currentDistText = tab:addLabel()
    :setPosition(2, 10)
    :setText("Current Distance to Waypoint: ")
  content.map = tab:addFrame()
    :setPosition(35, 1)
    :setSize(87, 37)
    :setBackground(colors.lightGray)
  content.mapDisplay = content.map:addDisplay()
    :setSize(87, 37)
    :setPosition(1,1)
  content.mapWindow = content.mapDisplay:getWindow()
   return content
end

function GUI:update(info)
  if info.error then
    return
  end
  local autopilotTab = self.autopilotTabContent
  local dataTab = self.dataTabContent
  if info.autopilot ~= nil then
    local autoinfo = info.autopilot
    autopilotTab.pathText:setText("Path: " .. autoinfo.path.name)
    autopilotTab.targetValueText:setText(string.format("(%.1f, %.1f)", autoinfo.target.x, autoinfo.target.y))
    autopilotTab.currentValueText:setText(string.format("(%.1f, %.1f)", autoinfo.waypoint.x, autoinfo.waypoint.y))
    autopilotTab.distanceText:setText(string.format("Distance to Target: %.1f", (autoinfo.target - info.current[1]):magnitude()))
    autopilotTab.currentDistText:setText(string.format("Distance to Waypoint: %.1f", (autoinfo.waypoint - info.current[1]):magnitude()))
--    drawing = self:drawMap(autopilotTab.mapWindow, autoinfo.waypoints, info.current[1])
  else
    autopilotTab.pathText:setText("Path: None")
    autopilotTab.distanceText:setText("Distance to Target: N/A")
    autopilotTab.currentDistText:setText("Distance to Waypoint: N/A")
    autopilotTab.currentValueText:setText("N/A")
    autopilotTab.targetValueText:setText("N/A")
  end
  dataTab.NEBar:setProgress(info.NE * 100)
  dataTab.NWBar:setProgress(info.NW * 100)
  dataTab.SEBar:setProgress(info.SE * 100)
  dataTab.SWBar:setProgress(info.SW * 100)
  dataTab.EBar:setProgress(info.E * 100)
  dataTab.WBar:setProgress(info.W * 100)
  dataTab.currentPosValueText:setText(string.format("(%.1f, %.1f), (%.1f°)", info.current[1].x, info.current[1].y, info.current[2]*180/math.pi))
 end

function GUI:drawMap(display, path, current)
  display:clear()
  local minX, maxX, minY, maxY = 0, 0, 0, 0
  for _, point in ipairs(path) do
    minX = math.min(minX, point.x)
    maxX = math.max(maxX, point.x)
    minY = math.min(minY, point.y)
    maxY = math.max(maxY, point.y)
  end
  local scaleX = 87 / (maxX - minX)
  local scaleY = 37 / (maxY - minY)
  if current then
    paintutils.drawPixel(
      math.floor((current.x - minX) * scaleX) + 1,
      math.floor((current.y - minY) * scaleY) + 1,
      colors.red, window)
  end
end

function GUI:bindAutopilotToggle(callback)
  self.autopilotTabContent.autopilotButton:onClick(callback)
end

function GUI:setAutopilotButtonState(enabled)
  self.autopilotTabContent.autopilotButton:setText(enabled and "Enabled" or "Disabled")
end

function GUI:run()
  basalt.run()
end

return GUI
