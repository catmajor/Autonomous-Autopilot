--- Dubins path planner and Stanley steering controller for 2D navigation.
-- Generates optimal Dubins curves between (pose, yaw) pairs and
-- follows them using Stanley lateral control with a PID-like speed law.
local Vector = require("vector")
require("util")

-- ─────────────────────────────────────────────
-- Path segment base
-- ─────────────────────────────────────────────

local PathSegment = {}
PathSegment.__index = PathSegment

function PathSegment.new() error("PathSegment is abstract") end
function PathSegment:getLength() error("PathSegment is abstract") end
function PathSegment:getWaypoint(len) error("PathSegment is abstract") end
function PathSegment:getWaypoints(start, seg_len) error("PathSegment is abstract") end
function PathSegment:getTangent(len) error("PathSegment is abstract") end
function PathSegment:project(point) error("PathSegment is abstract") end

-- ─────────────────────────────────────────────
-- Circular arc segment
-- ─────────────────────────────────────────────

local Circle = {}
Circle.__index = Circle
setmetatable(Circle, { __index = PathSegment })

function Circle:new(vector_position, radius, direction, vector_start, vector_end)
  self = setmetatable({}, Circle)
  self.pos = vector_position
  self.r = radius
  self.dir = direction -- "r" (CW) or "l" (CCW)
  self.start_pos = vector_start
  self.end_pos = vector_end
  return self
end

function Circle:getLength()
  local a = self.start_pos - self.pos
  local b = self.end_pos - self.pos
  if self.dir == "r" then
    b, a = a, b
  end
  return self.r * ((math.atan(b.y, b.x) - math.atan(a.y, a.x)) % (2 * math.pi))
end

function Circle:getWaypoint(len)
  local a = self.start_pos - self.pos
  local r_vec = Vector:new(self.r, 0)
  local theta0 = math.atan(a.y, a.x)
  if self.dir == "l" then
    return self.pos + r_vec:rotate(theta0 + len / self.r)
  else
    return self.pos + r_vec:rotate(theta0 - len / self.r)
  end
end

function Circle:getWaypoints(start, seg_len)
  local a = self.start_pos - self.pos
  local r_vec = Vector:new(self.r, 0)
  local theta0 = math.atan(a.y, a.x)
  local waypoints = {}
  local max = self:getLength()
  if self.dir == "l" then
    while (start < max) do
      table.insert(waypoints, self.pos + r_vec:rotate(theta0 + start / self.r))
      start = start + seg_len
    end
  else
    while (start < max) do
      table.insert(waypoints, self.pos + r_vec:rotate(theta0 - start / self.r))
      start = start + seg_len
    end
  end
  return { leftover = start - max, segments = waypoints }
end

function Circle:getTangent(len)
  local a = self.start_pos - self.pos
  local r_vec = Vector:new(self.r, 0)
  local theta0 = math.atan(a.y, a.x)
  if self.dir == "l" then
    return r_vec:rotate(theta0 + len / self.r + math.pi / 2):normal()
  else
    return r_vec:rotate(theta0 - len / self.r - math.pi / 2):normal()
  end
end

function Circle:project(point)
  local v = point - self.pos
  local theta = math.atan(v.y, v.x)
  local a0 = math.atan(self.start_pos.y - self.pos.y, self.start_pos.x - self.pos.x)

  local dtheta
  if self.dir == "l" then
    dtheta = (theta - a0) % (2 * math.pi)
  else
    dtheta = (a0 - theta) % (2 * math.pi)
  end

  local len = clamp(dtheta * self.r, 0, self:getLength())
  local closest = self:getWaypoint(len)

  return {
    dist = (point - closest):magnitude(),
    len = len,
    point = closest,
  }
end

-- ─────────────────────────────────────────────
-- Line segment
-- ─────────────────────────────────────────────

local Line = {}
Line.__index = Line
setmetatable(Line, { __index = PathSegment })

function Line:new(vector_start, vector_end)
  self = setmetatable({}, Line)
  self.start_pos = vector_start
  self.dir = vector_end - vector_start
  return self
end

function Line:getLength()
  return self.dir:magnitude()
end

function Line:getWaypoint(len)
  return self.start_pos + self.dir:normal() * len
end

function Line:getWaypoints(start, seg_len)
  local n_dir = self.dir:normal()
  local waypoints = {}
  local max = self:getLength()
  local leftover = 0
  while (start < max) do
    table.insert(waypoints, self.start_pos + n_dir * start)
    start = start + seg_len
  end
  return { leftover = start - max, segments = waypoints }
end

function Line:getTangent(len)
  return self.dir:normal()
end

function Line:project(point)
  local v = self.dir
  local L = v:magnitude()
  local t = ((point - self.start_pos) * v) / (L * L)
  t = clamp(t, 0, 1)
  local closest = self.start_pos + v * t
  local dist = (closest - point):magnitude()
  return {
    dist = dist,
    len = t * L,
    point = closest,
  }
end

-- ─────────────────────────────────────────────
-- Infinite line (used for the straight extension after the final waypoint)
-- ─────────────────────────────────────────────

local InfiniteLine = {}
InfiniteLine.__index = InfiniteLine
setmetatable(InfiniteLine, { __index = Line })

function InfiniteLine:new(vector_start, vector_dir)
  self = setmetatable({}, InfiniteLine)
  self.start_pos = vector_start
  self.dir = vector_dir:normal()
  return self
end

function InfiniteLine:getLength()
  return math.huge
end

function InfiniteLine:getWaypoint(len)
  return self.start_pos + self.dir * len
end

function InfiniteLine:getWaypoints(start, seg_len)
  return { leftover = 0, segments = {} }
end

function InfiniteLine:project(point)
  local t = (point - self.start_pos) * self.dir
  t = math.max(t, 0)
  local closest = self.start_pos + self.dir * t
  return {
    dist = (point - closest):magnitude(),
    len = t,
    point = closest,
  }
end

-- ─────────────────────────────────────────────
-- Impossible segment (placeholder for invalid paths)
-- ─────────────────────────────────────────────

local ImpossibleSegment = {}
ImpossibleSegment.__index = ImpossibleSegment
setmetatable(ImpossibleSegment, { __index = PathSegment })

function ImpossibleSegment:new()
  self = setmetatable({}, ImpossibleSegment)
  return self
end

function ImpossibleSegment:getLength()
  return math.huge
end

-- ─────────────────────────────────────────────
-- Dubins path computation
-- ─────────────────────────────────────────────

--- Computes the optimal Dubins curve between two (position, yaw) pairs.
-- Evaluates all six path families (LSL, RSR, LSR, RSL, LRL, RLR) and
-- returns the shortest, plus terminal extension segments.
local function getDubinPath(X0, theta0, X1, theta1, radius)
  local end_normal = Vector:new(math.cos(theta1), math.sin(theta1))
  local endline = Line:new(X1 - end_normal * radius, X1)
  local oldX1 = X1
  X1 = X1 - end_normal * radius

  local r_vec = Vector:new(radius, 0)
  local R0 = X0 + r_vec:rotate(theta0 - math.pi / 2)
  local R1 = X1 + r_vec:rotate(theta1 - math.pi / 2)
  local L0 = X0 + r_vec:rotate(theta0 + math.pi / 2)
  local L1 = X1 + r_vec:rotate(theta1 + math.pi / 2)
  local r0r1 = R1 - R0
  local l0l1 = L1 - L0

  function RSR()
    local tr = r0r1:normal():rotate(math.pi / 2)
    local P0 = R0 + tr * radius
    local P1 = R1 + tr * radius
    return {
      Circle:new(R0, radius, "r", X0, P0),
      Line:new(P0, P1),
      Circle:new(R1, radius, "r", P1, X1),
    }
  end

  function LSL()
    local tr = l0l1:normal():rotate(-math.pi / 2)
    local P0 = L0 + tr * radius
    local P1 = L1 + tr * radius
    return {
      Circle:new(L0, radius, "l", X0, P0),
      Line:new(P0, P1),
      Circle:new(L1, radius, "l", P1, X1),
    }
  end

  function RSL()
    local r0l1 = L1 - R0
    local d = r0l1:magnitude()
    local ins = d ^ 2 / 4 - radius ^ 2
    if ins < 0 then return { ImpossibleSegment:new() } end
    local l = 2 * math.sqrt(ins)
    local tr = r0l1:normal():rotateTransform(l / d, 2 * radius / d)
    P0 = R0 + tr * radius
    P1 = L1 - tr * radius
    return {
      Circle:new(R0, radius, "r", X0, P0),
      Line:new(P0, P1),
      Circle:new(L1, radius, "l", P1, X1),
    }
  end

  function LSR()
    local l0r1 = R1 - L0
    local d = l0r1:magnitude()
    local ins = d ^ 2 / 4 - radius ^ 2
    if ins < 0 then return { ImpossibleSegment:new() } end
    local l = 2 * math.sqrt(ins)
    local tr = l0r1:normal():rotateTransform(-l / d, 2 * radius / d)
    P0 = L0 + tr * radius
    P1 = R1 - tr * radius
    return {
      Circle:new(L0, radius, "l", X0, P0),
      Line:new(P0, P1),
      Circle:new(R1, radius, "r", P1, X1),
    }
  end

  function RLR()
    local ins = 4 * radius ^ 2 - r0r1:magnitude() ^ 2 / 4
    if ins < 0 then return { ImpossibleSegment:new() } end
    local l = math.sqrt(ins)
    local n_to_m_circle_from_r0 = r0r1:normal():rotateTransform(l / (2 * radius), r0r1:magnitude() / (4 * radius))
    local C_m = R0 + 2 * radius * n_to_m_circle_from_r0
    P0 = (R0 + C_m) / 2
    P1 = (R1 + C_m) / 2
    return {
      Circle:new(R0, radius, "r", X0, P0),
      Circle:new(C_m, radius, "l", P0, P1),
      Circle:new(R1, radius, "r", P1, X1),
    }
  end

  function LRL()
    local ins = 4 * radius ^ 2 - l0l1:magnitude() ^ 2 / 4
    if ins < 0 then return { ImpossibleSegment:new() } end
    local l = math.sqrt(ins)
    local n_to_m_circle_from_l0 = l0l1:normal():rotateTransform(l / (2 * radius), l0l1:magnitude() / (4 * radius))
    local C_m = L0 + 2 * radius * n_to_m_circle_from_l0
    P0 = (L0 + C_m) / 2
    P1 = (L1 + C_m) / 2
    return {
      Circle:new(L0, radius, "l", X0, P0),
      Circle:new(C_m, radius, "r", P0, P1),
      Circle:new(L1, radius, "l", P1, X1),
    }
  end

  local paths = { RSR(), LSL(), RSL(), LSR(), RLR(), LRL() }
  local names = { "LSL", "RSR", "LSR", "RSL", "LRL", "RLR" }
  local best_len = math.huge
  local best_path = nil
  local best_name = nil

  for i = 1, #paths do
    local pathlen = 0
    for _, seg in pairs(paths[i]) do
      pathlen = pathlen + seg:getLength()
    end
    if pathlen < best_len then
      best_path = paths[i]
      best_len = pathlen
      best_name = names[i]
    end
  end

  table.insert(best_path, 4, endline)
  best_len = best_len + endline:getLength()
  table.insert(best_path, 5, InfiniteLine:new(oldX1, Vector:new(1, 0):rotate(theta1)))

  return { len = best_len, path = best_path, name = best_name, start_pos = { X0, theta0 }, end_pos = { oldX1, theta1 } }
end

-- ─────────────────────────────────────────────
-- Path utilities
-- ─────────────────────────────────────────────

local function generateWaypoints(path, seg_len)
  local waypoints = {}
  local leftover = 0
  for _, seg in pairs(path) do
    local result = seg:getWaypoints(leftover, seg_len)
    leftover = result.leftover
    table.move(result.segments, 1, #result.segments, #waypoints + 1, waypoints)
  end
  return waypoints
end

local function generateWaypoint(path, path_len)
  for _, seg in pairs(path) do
    local seg_len = seg:getLength()
    if path_len <= seg_len then
      return seg:getWaypoint(path_len)
    end
    path_len = path_len - seg_len
  end
end

local function getTangent(path, path_len)
  for _, seg in pairs(path) do
    local seg_len = seg:getLength()
    if path_len <= seg_len then
      return seg:getTangent(path_len)
    end
    path_len = path_len - seg_len
  end
end

--- Brute-force search for closest waypoint within a sliding window.
local function getClosestWaypoint(path, last_known_best, current_pos, seg_len, window_size)
  local last_dist = math.huge
  local total_len = 0
  local leftover = 0
  window_size = window_size or 0
  local window_min = last_known_best - window_size < 0 and 0 or last_known_best - window_size
  local window_max = last_known_best + window_size
  local cur = window_min
  while cur < window_max do
    local wp = generateWaypoint(path, cur)
    local dist = (wp - current_pos):magnitude()
    if dist < last_dist then
      last_dist = dist
      last_known_best = cur
    end
    cur = cur + seg_len
  end
  return last_known_best
end

--- Projects a point onto the path, searching only within a window around last_len.
local function projectPath(path, point, last_len, window)
  local best = nil
  local accumulated = 0
  for _, seg in ipairs(path) do
    local seg_start = accumulated
    local seg_end = accumulated + seg:getLength()

    if seg_start <= last_len + window and seg_end >= last_len - window then
      local proj = seg:project(point)
      local global_len = accumulated + proj.len
      if math.abs(global_len - last_len) <= window then
        if not best or proj.dist < best.dist then
          best = {
            dist = proj.dist,
            len = global_len,
            point = proj.point,
          }
        end
      end
    end
    accumulated = accumulated + seg:getLength()
  end
  return best
end

--- Stanley steering controller: computes the desired heading correction.
local function stanleyControl(path, pos, front_axle, proj, k, v)
  local path_dir = getTangent(path, proj.len)
  local theta_path = math.atan(path_dir.y, path_dir.x)
  local theta_e = wrap(theta_path - pos[2])
  local front_closest_wp = proj.point
  local cross_track_error = (front_axle - front_closest_wp) * path_dir:rotate(-math.pi / 2)
  local delta = theta_e + math.atan(k * cross_track_error / math.max(v, 0.1))
  return delta
end

-- ─────────────────────────────────────────────
-- Autopilot class
-- ─────────────────────────────────────────────

local Autopilot = {}
Autopilot.__index = Autopilot

function Autopilot:new(config)
  local self = setmetatable({}, Autopilot)
  self.path = nil
  self.destination = nil
  self.closest_len = 0
  if not config then
    error("provide config for autopilot")
  end
  self.config = config
  self.prevError = 0
  return self
end

--- Computes a Dubins path from start_pos to end_pos and generates waypoints.
-- start_pos/end_pos: { Vector2D, yaw }
function Autopilot:setDestination(start_pos, end_pos)
  self.path = getDubinPath(start_pos[1], start_pos[2], end_pos[1], end_pos[2], self.config.turn_radius)
  self.waypoints = generateWaypoints(self.path.path, self.config.path_len)
  table.insert(self.waypoints, end_pos[1])
  self.currentWaypoint = 1
  self.prevError = 0
  self.closest_len = 0
  self.front_axle_closest_len = 0
end

--- Advances the controller by dt. Returns motor commands { left, right }.
-- Uses Stanley steering with proportional speed law.
function Autopilot:update(dt, pos, vel)
  if not self.path then return end
  local proj = projectPath(self.path.path, pos[1], self.closest_len, self.config.turn_radius)
  self.closest_len = proj and proj.len or 0
  local remaining = (self.path.len - self.closest_len)
  if remaining < self.config.end_error then
    self.path = nil
    return { left = 0, right = 0 }
  end

  local front_axle = pos[1] + Vector:new(self.config.front_axle_offset, 0):rotate(pos[2])
  proj = projectPath(self.path.path, front_axle, self.front_axle_closest_len, self.config.turn_radius)
  self.front_axle_closest_len = proj.len

  local desired_heading = stanleyControl(
    self.path.path, pos, front_axle, proj,
    self.config.stanley_k, vel
  )

  local base = clamp(self.config.kp_dist * remaining, 0, 1)
  local deriv = (desired_heading - self.prevError)
  self.prevError = desired_heading
  local turn = desired_heading * self.config.kp - deriv * self.config.kd

  local left = base + clamp(turn, -1, 0)
  local right = base - clamp(turn, 0, 1)

  return {
    left = left,
    right = right,
    len = self.path.len,
    current_pos = pos,
    current_prog = self.closest_len,
    remaining = remaining,
  }
end

--- Prints autopilot diagnostics to the terminal.
function Autopilot:printDiagnostics()
  print("all coords are in x,y cartesian space")
  print("+x is east, +y is north")
  print("0 deg heading is east")
  print("Autopilot waypoint data available only after setDestination is called.")
  if self.path then
    print("current waypoint")
    self.waypoints[self.currentWaypoint]:print()
    print("destination")
    self.waypoints[#self.waypoints]:print()
    print("distance to destination " .. (self.waypoints[#self.waypoints]):magnitude())
    print("Chosen path " .. self.path.name)
  else
    print("no path")
  end
end

return Autopilot
