--- GPS positioning service for the aircraft.
-- Converts Minecraft coordinates to the internal 2D navigation frame
-- and applies exponential smoothing.
local Vector = require("vector")
require("util")

local GPS = {}
GPS.__index = GPS

--- Converts MC world coords (x_mc, z_mc, yaw_mc) to internal nav frame.
-- Internal frame: +X = east, +Y = north, 0 heading = east, CCW positive.
local function convertMCCoords(x_mc, z_mc, yaw_mc)
  local x = x_mc
  local y = z_mc
  local yaw = math.rad(-yaw_mc - 180)
  return { Vector:new(x, y), wrap(yaw) }
end

function GPS:new(nav_table_str, alpha)
  self = setmetatable({}, GPS)
  self.filteredPos = nil
  self.alpha = alpha
  self.nav_table = peripheral.wrap(nav_table_str)
  return self
end

--- Returns the filtered { position Vector2D, yaw } from the navigation table.
function GPS:obtainPosition()
  local pos = sublevel.getLogicalPose().position
  local px, pz = pos.x, pos.z
  local yaw = self.nav_table.getRelativeAngle()
  local computerPos = convertMCCoords(px, pz, yaw)
  if not self.filteredPos then
    self.filteredPos = computerPos
  else
    self.filteredPos[2] = computerPos[2]
    self.filteredPos[1] = self.filteredPos[1] * (1 - self.alpha) + computerPos[1] * self.alpha
  end

  return self.filteredPos
end

return GPS
