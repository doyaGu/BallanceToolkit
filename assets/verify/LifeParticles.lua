-- Legacy life particle emitters lack the last two timing inputs.
local edit = require("nmo._executor")
local model = edit.model()

local function parameter(node, kind, guid, name)
    return {operation = edit.add_parameter(node.id, kind, guid, name), handle = "parameter"}
end

local function upgrade(emitter)
    local mode = "1AD52A8E-5E741920"
    local delta = "47884C3F-432C2C20"
    local real_time = parameter(emitter, "input", mode, "Real-Time Mode")
    local time_step = parameter(emitter, "input", delta, "DeltaTime")
    local enabled = parameter(emitter.parent, "local", mode, "Real-Time Mode")
    local interval = parameter(emitter.parent, "local", delta, "DeltaTime")
    edit.set_parameter_value_from_handle(enabled.operation, "parameter", "1")
    edit.set_parameter_value_from_handle(interval.operation, "parameter", "20")
    edit.connect_parameter(enabled, real_time)
    edit.connect_parameter(interval, time_step)
end

for _, emitter in ipairs(model:find{proto = "SphericalParticleSystem"}) do
    if #emitter.pins == 34 then upgrade(emitter) end
end
