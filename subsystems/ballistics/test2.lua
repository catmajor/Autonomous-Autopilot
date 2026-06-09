local gearshift = peripheral.wrap("back")
local angleSensor = peripheral.wrap("top")

local testRpms = {30, 60, 120}

local function waitForCompletion()
    while true do
        local p = gearshift.getProgress()

        if p >= 1 then
            break
        end

        sleep(0.05)
    end

    sleep(0.2) -- allow final state to settle
end

for _, rpm in ipairs(testRpms) do
    print()
    print("================================")
    print("Testing RPM:", rpm)

    -- Reset angle if desired
    -- Uncomment if your setup supports it
    -- gearshift.rotate(360, -1)
    -- waitForCompletion()

    -- Set drive speed

    sleep(0.2)

    local startAngle = angleSensor.getTargetAngle()

    print("Start angle:", startAngle)

    gearshift.rotate(90, 1)

    waitForCompletion()

    local endAngle = angleSensor.getTargetAngle()
    local actual = endAngle - startAngle

    print(string.format("RPM = %d", rpm))
    print("Command = 90°")
    print("Actual = " .. tostring(actual))
end

print()
print("Done.")
