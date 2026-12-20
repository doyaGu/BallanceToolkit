-- Publish BML events as messages. Forwarding events preserve the original link delays.
local edit = require("nmo._executor").edit()
local model = edit.model

local function find(parent, name)
    for _, node in ipairs(parent.children) do
        if node.name == name then return node end
    end
    error(parent.name .. " has no " .. name)
end

local function next_node(output, name)
    for _, link in ipairs(output.links) do
        local target = link.target.node
        if not name or target.name == name then return target end
    end
    error(output.node.name .. " has no successor " .. tostring(name))
end

local function advance(node, steps)
    for i = 1, steps do node = next_node(node.outputs[1]) end
    return node
end

local function wait(graph, name)
    for _, node in ipairs(graph.children) do
        if node.name == "Wait Message" and node:value("Message") == name then return node end
    end
    error("Missing receiver " .. name)
end

local function notify(graph, output, event, forward, delay)
    local name = "BML/" .. event
    local sender = edit:bb(graph, "Send Message", name)
    edit:set(sender:pin("Message"), name, {manager_entry = {policy = "create_missing", schema = "message"}})
    edit:set(sender:pin("Dest"), graph.root.owner)
    if forward then
        for _, link in ipairs(output.links) do
            edit:unlink(link)
            edit:link(sender:output("Out"), link.target, link.delay, graph)
        end
    end
    edit:link(output, sender:input("In"), delay or 0, graph)
end

local function before(graph, node, event)
    notify(graph, node.outputs[1], event, true)
end

local function gameplay(events)
    local game = assert(model:find{name = "Gameplay_Ingame"}[1])
    for _, name in ipairs({"CamNav", "BallNav"}) do
        local graph = find(game, name .. " On/Off")
        for _, action in ipairs({"activate", "deactivate"}) do
            local message = name .. " " .. action
            notify(graph, wait(graph, message).outputs[1], message)
        end
    end
    local energy = assert(model:find{name = "Gameplay_Energy"}[1])
    local dispatch = find(energy, "Switch On Message")
    notify(energy, dispatch.outputs[4], "counter_active", true)
    notify(energy, dispatch.outputs[2], "counter_inactive", true)
    local life = wait(energy, "Life_Up")
    local sub = wait(energy, "Sub Life")
    before(energy, life, "pre_life_up")
    before(energy, sub, "pre_sub_life")
    before(energy, wait(energy, "Ball Off"), "ball_off")
    before(energy, wait(energy, "Extrapoint"), "extra_point")
    notify(energy, advance(life, 1).outputs[1], "post_life_up")
    notify(energy, advance(sub, 1).outputs[1], "post_sub_life")
    before(events, wait(events, "Level_Finish"), "level_finish")
    before(events, wait(events, "Game Over"), "game_over")
    local checkpoint = wait(events, "Checkpoint reached")
    before(events, checkpoint, "pre_checkpoint")
    local output = next_node(checkpoint.outputs[1], "set Resetpoint").outputs[1]
    local visited = {}
    while #output.links == 1 and output.links[1].target.node ~= events do
        assert(not visited[output])
        visited[output] = true
        local node = next_node(output)
        assert(#node.outputs == 1)
        output = node.outputs[1]
    end
    assert(#output.links <= 1)
    notify(events, output, "checkpoint", false, output.links[1] and output.links[1].delay)
end

local function base(graph)
    local switch = find(graph, "Switch On Message")
    local branches = {}
    for i, output in ipairs(switch.outputs) do branches[i] = next_node(output) end
    local exits = advance(find(graph, "DeleteCollisionSurfaces"), 1)
    local reset = find(graph, "reset Level")
    before(graph, branches[1], "pre_start_menu")
    before(graph, branches[2], "exit_game")
    before(graph, advance(branches[3], 2), "pre_load_level")
    before(reset, advance(next_node(reset.inputs[1]), 1), "pre_reset")
    before(graph, advance(branches[8], 4), "pre_exit")
    before(graph, next_node(exits.outputs[1]), "post_exit")
    before(graph, advance(branches[9], 4), "pre_next")
    before(graph, next_node(exits.outputs[2]), "post_next")
    before(graph, branches[11], "pre_end")
    for i, event in ipairs({"post_start_menu", false, "post_load_level", "start_level",
                            "post_reset", "pause", "unpause", false, false, "dead"}) do
        if event then notify(graph, branches[i].outputs[1], event) end
    end
    local scores = find(graph, "Highscore")
    local out = edit:io(scores, "output", "Out")
    for _, child in ipairs(scores.children) do
        if child.name == "Activate Script" then edit:link(child.outputs[1], out, 0, scores) end
    end
    notify(graph, out, "post_end")
end

local handler = model:find{name = "Event_handler"}[1]
if handler then base(handler) else gameplay(assert(model:find{name = "Gameplay_Events"}[1])) end
