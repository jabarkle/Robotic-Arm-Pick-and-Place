local sim = require('sim')

local targetHandle = nil
local posA = nil
local posB = nil
local goalPos = nil
local phase = 0
local stepSize = 0.002  -- speed: smaller = slower, larger = faster
local tolerance = 0.003 -- how close counts as "arrived" (meters)

function sysCall_init()
    targetHandle = sim.getObject('/UR5/UR5_target')
    local hA = sim.getObject('/PointA')
    local hB = sim.getObject('/PointB')
    posA = sim.getObjectPosition(hA, sim.handle_world)
    posB = sim.getObjectPosition(hB, sim.handle_world)

    -- Snap target to Point A immediately
    sim.setObjectPosition(targetHandle, sim.handle_world, posA)
    goalPos = posB
    phase = 1
    print("Starting: moving tip from Point A to Point B...")
end

function sysCall_actuation()
    if phase ~= 1 then return end

    local cur = sim.getObjectPosition(targetHandle, sim.handle_world)
    local dx = goalPos[1] - cur[1]
    local dy = goalPos[2] - cur[2]
    local dz = goalPos[3] - cur[3]
    local dist = math.sqrt(dx*dx + dy*dy + dz*dz)

    if dist < tolerance then
        print("Reached Point B! Movement complete.")
        phase = 2
        return
    end

    local s = math.min(stepSize, dist)
    sim.setObjectPosition(targetHandle, sim.handle_world, {
        cur[1] + dx/dist * s,
        cur[2] + dy/dist * s,
        cur[3] + dz/dist * s
    })
end
