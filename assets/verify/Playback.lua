-- BallanceTAS legacy recordings for the retail base.cmo.
-- nmo behavior run --physics ivp --path GAME --write SAVES --frames LIMIT
--     --lua Playback.lua GAME/base.cmo -- LEVEL RECORD.tas [WARMUP_LEVEL WARMUP.tas]

local function load_record(run, level, path)
    level = assert(math.tointeger(level), "missing level number")
    assert(level >= 1 and level <= 13, "invalid retail level")
    local file = assert(io.open(path, "rb"))
    local header, stream = file:read(4), file:read("a")
    file:close()
    assert(header and #header == 4, "missing recording header")
    local bytes = string.unpack("<I4", header)
    assert(bytes > 0 and bytes <= 0x7fffffff and bytes % 8 == 0, "invalid recording size")
    return {level = level, data = run:inflate(stream, bytes), count = bytes // 8}
end

local function input(record, frame)
    local dt, keys = string.unpack("<fI4", record.data, frame * 8 + 1)
    assert(dt > 0 and dt < math.huge and keys <= 255, "invalid input at frame " .. frame)
    return dt, keys
end

local target, current, phase, menu, frame
local loading_since = 0
local keyboard = {}

local function observe_menu(name)
    return function(active)
        if phase == "menu" and active ~= 0 then menu = name end
    end
end

function on_start(run)
    assert(#arg == 2 or #arg == 4, "expected LEVEL RECORD.tas [WARMUP_LEVEL WARMUP.tas]")
    target = load_record(run, arg[1], arg[2])
    current = target
    if #arg == 4 then
        assert((arg[3] == "") == (arg[4] == ""), "incomplete warmup arguments")
        if arg[3] ~= "" then current = load_record(run, arg[3], arg[4]) end
    end
    phase = "menu"
    run:set_delta(1000 / 30)

    -- BML skips the movie while preserving main loading and sound preloading.
    run:redirect("Default Level", nil, "Intro Start", "Intro Start", "Main Loading")
    run:redirect("Default Level", "Preload Sound", "Wait For All", "Intro Ende", "Activate Script")
    run:watch("activate", "Menu_Start", observe_menu("Menu_Start"))
    run:watch("activate", "Menu_Main", observe_menu("Menu_Main"))
    run:watch("execute", "BML/pre_load_level", function(result, parent)
        if phase == "loading" and parent == "Event_handler" and result == 0 then
            phase = "preload"
        end
    end)
    run:watch("execute", "BML/level_finish", function(result)
        if phase == "playing" and result == 0 then phase = "finished" end
    end)
end

local function preload(run)
    -- BallanceTAS normalizes owners once before the level's own loading scripts.
    run:order_owners_by_id()
    for _, material in ipairs({"Wood", "Stone", "Paper"}) do
        run:disconnect("Ball_Explosion_" .. material, "Set Position")
    end
    for i = 1, 6 do
        keyboard[i] = string.unpack("<I4", run:cell("Keyboard", 0, i - 1))
        assert(keyboard[i] > 0 and keyboard[i] < 256, "invalid keyboard scan code")
    end
    keyboard[7], keyboard[8] = 0x10, 0x01 -- Q and Escape
    phase, frame = "playing", 0
end

local function end_record(run)
    if current == target then
        print(('{"level":%d,"frames":%d,"finished":%s}'):format(
            current.level, frame, tostring(phase == "finished")))
        phase = "done"
        run:stop()
        return
    end
    assert(phase == "finished", "warmup ended before level finish")
    for _, code in ipairs(keyboard) do run:key(code, false) end
    current, phase, menu = target, "menu", nil
    loading_since = run.frame
    run:activate("Menu_End", "Exit")
    run:send("Exit Level", "Level")
    run:set_delta(1000 / 30)
end

function on_frame(run)
    if phase == "menu" or phase == "loading" then
        assert(run.frame - loading_since < 4096, "timed out waiting for " .. phase)
    end
    if phase == "menu" and menu then
        -- Menu_Main also has an Exit button with one output.
        run:activate(menu, "Exit", 0, 1, 0)
        run:set_integer("CurrentLevel", 0, 0, current.level)
        run:send("Load Level", "Level")
        run:send("Menu_Load", "All_Sound")
        run:set_delta((input(current, 0)))
        phase = "loading"
        return
    end
    if phase == "menu" or phase == "loading" then return end
    if phase == "preload" then
        preload(run)
    else
        -- Frame zero has already run. Start the next PSI at the retail 66 Hz interval.
        if frame == 0 then run:reset_physics_clock(1 / 66) end
        frame = frame + 1
    end
    if phase == "finished" or frame == current.count then return end_record(run) end

    local dt, keys = input(current, frame)
    run:set_delta(dt)
    for i, code in ipairs(keyboard) do
        run:key(code, (keys & (1 << (i - 1))) ~= 0)
    end
end

function on_end()
    assert(phase == "done", "playback interrupted during " .. phase)
end
