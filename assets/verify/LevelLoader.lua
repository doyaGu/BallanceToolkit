-- The custom level switch defaults to the game's CurrentLevel lookup.
local edit = require("nmo._executor").edit()
local graph = assert(edit.model:find{name = "Load LevelXX"}[1])
local entry = graph.inputs[1]
local loader = assert(graph:find{proto = "Object Load"}[1])
local link = assert(entry.links[1])
assert(#entry.links == 1 and link.target.node.name == "Get Cell")
local selector = edit:bb(graph, "Binary Switch", "Binary Switch")
edit:set(selector:pin("Condition"), false)
edit:unlink(link)
edit:link(entry, selector:input("In"))
edit:link(selector:output("True"), loader.inputs[1])
edit:link(selector:output("False"), link.target, link.delay)
