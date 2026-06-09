local Vector = require("vector")
local Autopilot = require("dubins_autopilot")
local function saveWaypointsCSV(filename, waypoints)

  local file = io.open(filename, "w")
  file:write("x,y\n")

  for _, wp in ipairs(waypoints) do
      file:write(wp.x .. "," .. wp.y .. "\n")
  end

  file:close()
  print("Saved waypoints -> " .. filename)
end

local start = Vector:new(0, 0)
local start_heading = math.rad(0)

local goal = Vector:new(1000 , 1000)
local goal_heading = math.rad(90)

--------------------------------------------------
-- Dynamic Bicycle Vehicle
--------------------------------------------------
Vehicle = {}
Vehicle.__index = Vehicle

function Vehicle:new(x, y, heading)
    local self = setmetatable({}, Vehicle)
    self.pos   = Vector:new(x, y)
    self.psi   = heading
    self.v     = 0.0
    self.vy    = 0.0
    self.r     = 0.0

    self.m     = 500
    self.m_a   = 300
    self.Iz    = 8000
    self.Iz_a  = 4000

    self.drag_x  = 50
    self.drag_y  = 200
    self.drag_r  = 3000   -- yaw drag from hull/fins (no rudder, so lower)

    self.thrust_max   = 300   -- max thrust per engine (N)
    self.engine_span  = 10    -- lateral distance between engines (m)

    return self
end

function Vehicle:update(control, dt)
    local left  = clamp(control.left  or 0, 0, 1)
    local right = clamp(control.right or 0, 0, 1)

    local F_left  = left  * self.thrust_max
    local F_right = right * self.thrust_max

    -- total forward thrust and differential yaw moment
    local thrust = F_left + F_right
    local Mz     = (F_right - F_left) * (self.engine_span / 2)
                 - self.drag_r * self.r

    local Fx = thrust - self.drag_x * self.v
    local Fy = -self.drag_y * self.vy

    local v_dot  = Fx / self.m
    local vy_dot = (Fy / (self.m + self.m_a)) - self.v * self.r
    local r_dot  = Mz / (self.Iz + self.Iz_a)

    self.v  = math.max(self.v  + v_dot  * dt, 0)
    self.vy = self.vy + vy_dot * dt
    self.r  = self.r  + r_dot  * dt

    self.psi = wrap(self.psi + self.r * dt)

    local vx_world = self.v  * math.cos(self.psi) - self.vy * math.sin(self.psi)
    local vy_world = self.v  * math.sin(self.psi) + self.vy * math.cos(self.psi)

    self.pos = self.pos + Vector:new(vx_world, vy_world) * dt
end--------------------------------------------------
-- STANLEY SIMULATION + VISUALIZATION
--------------------------------------------------
local function testStanleyController()

  print("\n===== STANLEY SIMULATION =====")

  --------------------------------------------------
  -- Build a known Dubins path
  --------------------------------------------------
  local start = Vector:new(100, 100)
  local goal  = Vector:new(0, 0)

  local start_heading = math.rad(0)
  local goal_heading  = 0 

  local radius = 100 
  local seg_len = 10

  
 
  --------------------------------------------------
  -- simulation state
  --------------------------------------------------
  local pos = Vector:new(start.x, start.y)
  local heading = start_heading

  local dt = 0.1
  local speed = 2.0

  local traj = {}

  --------------------------------------------------
  -- controller params
  --------------------------------------------------
  local lookahead = 1.0
  local k = -5

  --------------------------------------------------
  -- simulation loop
  --------------------------------------------------
  local vehicle = Vehicle:new(start.x, start.y, start_heading)

  local autopilot = Autopilot:new({
    turn_radius = radius,
    path_len = seg_len,
    front_axle_offset = 50,
    stanley_k = 0.5,
    L1_dist = 3,
    kp = 0.6,
    kd = 0,
    kp_dist = 200,
    end_error = 5,
    project_window = radius
  })

  autopilot:setDestination(
      {start, start_heading},
      {goal, goal_heading}
  )
 local path = autopilot.path.path

  print("Path type:", autopilot.path.name)


  local closest = 0
  for step = 1, 5000 do
    local control =
      autopilot:update(
          dt,
          {vehicle.pos, vehicle.psi},
          vehicle.v
      )
    if control then
      vehicle:update(control, dt)
    end
    print("step " .. step)
    vehicle.pos:print()
    table.insert(traj,
        Vector:new(vehicle.pos.x, vehicle.pos.y))  
  end
  --------------------------------------------------
  -- SAVE TRAJECTORY CSV
  --------------------------------------------------
  local file = io.open("trajectory.csv", "w")
  file:write("x,y\n")

  for _, p in ipairs(traj) do
    file:write(p.x .. "," .. p.y .. "\n")
  end

  file:close()

  print("Saved trajectory.csv")

  --------------------------------------------------
  -- ALSO SAVE PATH
  --------------------------------------------------
  saveWaypointsCSV("path.csv", autopilot.waypoints)

  print("===== SIMULATION COMPLETE =====")
end

testStanleyController()

