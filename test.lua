D = require("config")
local ThrusterGroups = require("thrust_groups")
local ComplexIonThrusterGroup = ThrusterGroups.ComplexIonThrusterGroup

local test_group = ComplexIonThrusterGroup:new(D.QUAD.SW, false)

test_group:set(0.109)

