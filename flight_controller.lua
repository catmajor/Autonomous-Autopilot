local D = require("config")
local PID = require("pid")
local ThrusterGroups = require("thrust_groups")
local MonoThrusterGroup = ThrusterGroups.MonoThrusterGroup
local ComplexIonThrusterGroup = ThrusterGroups.ComplexIonThrusterGroup
local Autopilot = require("dubins_autopilot")
local Vector = require("vector")
local ComputerPositioningService = require("subsystems/find")

local FlightController = {}
FlightController.__index = FlightController

-- Converts a 3D world-space position and the contraption's live orientation into
-- the 2D (XZ) position + yaw format expected by the autopilot and velocity PID loops.
-- posWorld: vector from sublevel/GPS (3D world position of this computer)
-- orientation: quaternion from sublevel.getLastPose().orientation
-- frame: { forward, up, right } from positioningService
-- Returns: { Vector2D(x, z), yaw }
local function worldPosToNav(posWorld, angles)
    return { Vector:new(posWorld.x, posWorld.z), angles.yaw }
end

local function generateQuadThrustList(base_relay)
    return {
        function(value) base_relay.INNER.setPowerNormalized(value) end,
        function(value) base_relay.OUTER.setPowerNormalized(value) end,
    }
end

-- positioningService: fully constructed ComputerPositioningService instance
function FlightController.new(positioningService)
    local self = setmetatable({}, FlightController)
    self.positioningService = positioningService

    -- event listener lists
    self.onAutopilotToggle = {}

    -- PID controllers
    self.rollPID             = PID.new(D.CONFIGS.STABILIZATION.ROLL)
    self.pitchPID            = PID.new(D.CONFIGS.STABILIZATION.PITCH)
    self.altPID              = PID.new(D.CONFIGS.STABILIZATION.ALT)
    self.velParallelPID      = PID.new(D.CONFIGS.STABILIZATION.V_PARALLEL)
    self.velPerpendicularPID = PID.new(D.CONFIGS.STABILIZATION.V_PERPENDICULAR)

    -- targets
    self.targetVParallel      = 0
    self.targetVPerpendicular = 0
    self.targetRoll           = 0
    self.targetPitch          = 0
    self.targetAlt            = D.ALTITUDE.getHeight()
    self.endTargetAlt         = D.ALTITUDE.getHeight()

    -- Seed lastPos from positioning service
    local pose    = sublevel.getLastPose()
    local angles  = positioningService:getLiveAngles()
    local worldPos = ComputerPositioningService.findGivenContrapPosition(
        pose.position,
        sublevel.getCenterOfMass(),
        positioningService:getContraptionPos(),
        pose.orientation
    )[1]
    self.lastPos = worldPosToNav(worldPos, angles)

    -- thrusters
    self.NE = ComplexIonThrusterGroup:new(D.QUAD.NE, false)
    self.NW = ComplexIonThrusterGroup:new(D.QUAD.NW, true)
    self.SE = ComplexIonThrusterGroup:new(D.QUAD.SE, true)
    self.SW = ComplexIonThrusterGroup:new(D.QUAD.SW, false)

    self.autopilot        = Autopilot:new(D.CONFIGS.AUTOPILOT)
    self.autopilotEnabled = false

    return self
end

local thentime = os.epoch("utc") / 1000.0

function FlightController:update(dt)
    if dt > 1 then
        print("WARNING TAB OUT DETECTED MORE THAN 1 SECOND ELAPSED")
        print("TIME ELAPSED " .. dt .. " SECONDS")
        print("SKIPPING...")
        return { error = true }
    end

    local nowtime = os.epoch("utc") / 1000.0
    if (nowtime - thentime) > 0.25 then
        local diff = math.abs(self.endTargetAlt - self.targetAlt)
        if diff > 1 then
            if self.endTargetAlt > self.targetAlt then
                self.targetAlt = self.targetAlt + 1
            elseif self.endTargetAlt < self.targetAlt then
                self.targetAlt = self.targetAlt - 1
            end
        end
        thentime = nowtime
    end

    -- Get live pose and angles from positioning service
    local pose        = sublevel.getLastPose()
    local orientation = pose.orientation
    local trueToContrap = self.positioningService:getTrueToContrap()
    local angles      = ComputerPositioningService.getAngles(trueToContrap, orientation)

    -- Get this computer's current world position
    local worldPos = ComputerPositioningService.findGivenContrapPosition(
        pose.position,
        sublevel.getCenterOfMass(),
        self.positioningService:getContraptionPos(),
        orientation
    )[1]

    local pos = worldPosToNav(worldPos, angles)

    -- Velocity in world XZ, decomposed into parallel and perpendicular components
    local vWorld = sublevel.getVelocity()
    local vRaw = pose.orientation:inverse() * vWorld * vWorld:length()
    local vTrue = mulVectorMat(self.positioningService:getContrapToTrue(), vRaw)
    if vTrue.x ~= vTrue.x or vTrue.z ~= vTrue.z then
      vTrue = vector.new(0, 0, 0)
    end
    
    local parallel_v      = vTrue.z
    local perpendicular_v = vTrue.x

    -- Angles from positioning service (true frame, consistent sign convention)
    local roll  = angles.roll

    local pitch = angles.pitch
    --print(parallel_v, perpendicular_v)

    local height = D.ALTITUDE.getHeight()
    local inner_tar_pitch = math.atan(self.velParallelPID:update(self.targetVParallel, parallel_v, dt))
    local inner_tar_roll  = math.atan(self.velPerpendicularPID:update(self.targetVPerpendicular, perpendicular_v, dt))
    local thrust          = self.altPID:update(self.targetAlt, height, dt)
    local rollOut         = self.rollPID:update(inner_tar_roll, roll, dt)
    local pitchOut        = self.pitchPID:update(inner_tar_pitch, pitch, dt)

    local bases = D.CONFIGS.STABILIZATION.BASES
    local NE = bases.NE + thrust - rollOut - pitchOut
    local NW = bases.NW + thrust + rollOut - pitchOut
    local SE = bases.SE + thrust - rollOut + pitchOut
    local SW = bases.SW + thrust + rollOut + pitchOut
    self.NE:set(NE)
    self.NW:set(NW)
    self.SE:set(SE)
    self.SW:set(SW)

    local motors = { left = 0, right = 0 }
    if self.autopilotEnabled and self.autopilot.path ~= nil then
        --[[
        motors = self.autopilot:update(dt, pos, speed)
        self.E:set(motors.left)
        self.W:set(motors.right)
        ]]
    else
        --[[
        self.E:set(0)
        self.W:set(0)
        ]]
    end

    self.lastPos = pos

    return {
        autopilot = self.autopilot.path ~= nil and {
            waypoint     = self.autopilot.waypoints[self.autopilot.currentWaypoint] or nil,
            waypoints    = self.autopilot.waypoints,
            target       = self.autopilot.waypoints[#self.autopilot.waypoints] or nil,
            path         = self.autopilot.path,
        } or nil,
        current            = pos,
        angles             = angles,
        isManuallyCalibrated = self.positioningService.isManuallyCalibrated,
        NE = NE,
        NW = NW,
        SE = SE,
        SW = SW,
        E  = motors.left,
        W  = motors.right,
    }
end

function FlightController:toggleAutopilot()
    self.autopilotEnabled = not self.autopilotEnabled
    for _, callback in ipairs(self.onAutopilotToggle) do
        callback(self.autopilotEnabled)
    end
end

function FlightController:addAutopilotToggleListener(callback)
    table.insert(self.onAutopilotToggle, callback)
end

function FlightController:removeAutopilotToggleListener(callback)
    for i, cb in ipairs(self.onAutopilotToggle) do
        if cb == callback then
            table.remove(self.onAutopilotToggle, i)
            break
        end
    end
end

function FlightController:setAutopilotDestination(x, z, yaw)
    local pose    = sublevel.getLastPose()
    local angles  = ComputerPositioningService.getAngles(
        self.positioningService:getTrueToContrap(), pose.orientation
    )
    local worldPos = ComputerPositioningService.findGivenContrapPosition(
        pose.position,
        sublevel.getCenterOfMass(),
        self.positioningService:getContraptionPos(),
        pose.orientation
    )[1]
    local startPos = worldPosToNav(worldPos, angles)
    self.autopilot:setDestination(startPos, { Vector:new(x, z), yaw })
end

function FlightController:printAutopilotDiagnostics()
    self.autopilot:printDiagnostics()
end

return FlightController
