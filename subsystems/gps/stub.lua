package.path = package.path .. ";../?.lua"
local EncryptionService = require("encryption_service")

local function main()
  local encryptionService = EncryptionService:new(
    "top",
    "Autonomous-Autopilot/.env",
    "autopilot",
    {"gps"}
  )

  print("Receiver started, waiting for packets...")

  while true do
    local sender, message = encryptionService:receive(5)

    if sender then
      print("Got message from: " .. sender)
      print("Contents:")
      for k, v in pairs(message) do
        print(textutils.serialize(v))
      end
    else
      print("No message received (timeout)")
    end
  end
end

main()
