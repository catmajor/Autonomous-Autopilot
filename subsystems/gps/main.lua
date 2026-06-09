-- gps/main.lua
-- GPS subsystem runner. Asks on startup which GPS unit this computer is acting as,
-- then listens for gps_query messages and replies with this computer's world position.

package.path = package.path .. ";../?.lua"
package.path = package.path .. ";../../?.lua"
local ComputerPositioningService = require("subsystems/find")
local EncryptionService = require("subsystems/encryption_service")
local D = require("config")

-- Ask which GPS unit this is at startup
local gpsConfig
while true do
    print("Which GPS unit is this computer? Enter: gps1 / gps2 / gps3")
    local choice = read()
    if D.POSITIONING.GPS[choice:upper()] then
        gpsConfig = D.POSITIONING.GPS[choice:upper()]
        break
    else
        print("Invalid choice, please enter gps1, gps2, or gps3.")
    end
end

print("Starting as: " .. gpsConfig.HOSTNAME)

local encryptionService = EncryptionService:new(
    gpsConfig.MODEM,
    D.POSITIONING.ENV_PATH,
    gpsConfig.HOSTNAME,
    gpsConfig.PEERS
)

-- Load this GPS computer's contraption-space position from its local calibration file.
-- This is the contraptionPos written by the gps calibration process (find.lua diagnostic).
local vectorFile = fs.open(shell.dir() .. "/locator_contraption_vector.txt", "r")
local dummyVec = vector.new(0, 0, 0)
local contraptionPos = textutils.unserialize(vectorFile.readAll())
setmetatable(contraptionPos, getmetatable(dummyVec))
vectorFile.close()

local function obtainPosition()
    local pose       = sublevel.getLastPose()
    return ComputerPositioningService.findComputerPosition(
        pose.position, contraptionPos, pose.orientation
    )[1]
end

print("GPS service ready (" .. gpsConfig.HOSTNAME .. "), waiting for queries...")

while true do
    local senderName, requestMessage = encryptionService:receive()
    if senderName and requestMessage and requestMessage[1] == "gps_query" then
        print("Query received from: " .. tostring(senderName))
        local pos = obtainPosition()
        encryptionService:send(senderName, textutils.serialize({pos}))
        print("Position sent to: " .. tostring(senderName))
    end
end
