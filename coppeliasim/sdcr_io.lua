-- Customization script "sdcr_io", attached to /world_visual in coppeliasim/scene.ttt.
-- This file is a readable copy of the script stored in the scene (keep both in sync).
--
-- Batched I/O for the ros2_control plugin sdcr_assignment1::CoppeliaSimSystem:
-- every ZeroMQ call is a network round trip (~0.7 ms VM <-> host), so the plugin calls
-- one function per read() and one per write() instead of one call per joint.
-- A customization script (not a simulation script) is loaded also while the
-- simulation is stopped, so sdcr_init() can be called from on_configure().
sim = require 'sim'

local joints = {}   -- joint handles, in the plugin's joint order
local sensor = -1   -- force sensor handle (SensONE), -1 if none

-- jointPaths: list of object paths; sensorPath: path or '' -> number of joints found
function sdcr_init(jointPaths, sensorPath)
    joints = {}
    for i, p in ipairs(jointPaths) do
        joints[i] = sim.getObject(p)
    end
    sensor = -1
    if sensorPath ~= '' then
        sensor = sim.getObject(sensorPath)
    end
    return #joints
end

-- modes[i]: 0 = leave the target alone, 1 = position target [rad], 2 = velocity target [rad/s]
function sdcr_write(modes, targets)
    for i, h in ipairs(joints) do
        if modes[i] == 1 then
            sim.setJointTargetPosition(h, targets[i])
        elseif modes[i] == 2 then
            sim.setJointTargetVelocity(h, targets[i])
        end
    end
end

-- -> {pos = {...}, vel = {...}, wrench = {fx, fy, fz, tx, ty, tz}, wrench_valid = bool,
--     running = bool (false after Stop was pressed in CoppeliaSim)}
function sdcr_read()
    local pos, vel = {}, {}
    for i, h in ipairs(joints) do
        pos[i] = sim.getJointPosition(h)
        vel[i] = sim.getJointVelocity(h)
    end
    local wrench, valid = {0, 0, 0, 0, 0, 0}, false
    if sensor ~= -1 then
        local res, f, t = sim.readForceSensor(sensor)
        if res & 1 == 1 then   -- bit 0: values available
            wrench = {f[1], f[2], f[3], t[1], t[2], t[3]}
            valid = true
        end
    end
    local running = sim.getSimulationState() ~= sim.simulation_stopped
    return {pos = pos, vel = vel, wrench = wrench, wrench_valid = valid, running = running}
end
