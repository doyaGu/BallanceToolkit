# Making a Ballance Map

This guide walks through making a level with the `ballance` command: setting
up, building a first level piece by piece, reading what the tools tell you,
and getting the level into the game. Every command and output below comes
from a real run.

For the details behind it, see [the level builder](ballance-level-builder.md)
(what each piece does and what the builder checks) and
[the level format](ballance-level-format.md) (what a level file holds).

## Set up once

You need Python 3.11 or newer, a libnmo build (its `nmo` command), and a copy
of Ballance. The toolkit takes the game's meshes and textures from your copy;
it never changes your game files unless you run `ballance install`.

```sh
pip install -e .                                   # in this repository
ballance config set nmo /path/to/libnmo-build/cli/nmo
ballance config set game /path/to/Ballance
ballance doctor --fix
```

`doctor` checks each part and says what is missing and how to fix it. With
`--fix` it also saves any setting it found on its own and extracts the game's
meshes into a cache, which takes a few seconds and happens once.

To watch a level in a window or play it yourself, the libnmo build needs
`-DNMO_VIEWER=ON`. Everything else works without it.

Tab completion saves remembering 40 commands and their options:
`ballance completion` says how to turn it on for zsh, bash or PowerShell.

## Your first level

```sh
ballance new first-level
cd first-level
ballance dev --try
```

`new` writes three things: `route.json`, the level itself; `pipeline.json`,
the steps a build runs; and `.ballance/`, a schema that lets editors such as
VS Code complete piece names and their fields as you type.

`dev` builds the level, then watches the folder and builds again each time
you save. `--try` makes the autopilot play each build through. Leave it
running in a terminal while you edit.

`dev` also serves a live preview at `http://127.0.0.1:8765/` (`--open` opens
it). It shows the level in 3D, with every piece numbered and coloured by
sector: drag to turn it, right-drag to pan, scroll to zoom. Click a piece to
see its JSON and open `route.json` at its line. After a trial, the preview
draws the ball's path.

### A route is a list of pieces

`route.json` starts with two sectors of plain road:

```json
{
  "$schema": "./.ballance/route.schema.json",
  "schema_version": 1,
  "name": "first-level",
  "start": {"x": 0.0, "z": 0.0, "heading": "+x"},
  "sectors": [
    [{"road": 25, "railings": "both"}],
    [{"road": 25, "railings": "both"}]
  ]
}
```

Each sector is a list of pieces laid end to end, starting where the last one
stopped. Each sector but the last ends in a checkpoint, and the last ends at
the balloon; the builder puts those in for you. To add a checkpoint, start a
new sector.

`ballance pieces` lists every piece, and `ballance pieces NAME` explains one
with its fields and an example you can paste:

```
$ ballance pieces area
Area (area, floors)
  A square or oblong floor, entered at one side's middle and left straight on or from a side. Areas hold fans, branches and blocks.
  fields:
    area      [along, across]
    exit      "straight" (default), "left" or "right"
    railings  true: a railing round each corner (15 across at least)
    ...
  example:
    {"area": [25, 25], "exit": "left", "railings": true, "elements": [{"kind": "P_Extra_Point", "at": [12.5, 5]}]},
```

`ballance pieces --gallery pieces/ --open` builds every example and puts them
on one page, each with a picture and a 3D view.

### Step 1: an area, a turn and a slope

Replace the first sector with a road into a square area that the track leaves
to the left, with an extra point in it, then a road going down 5:

```json
[
  {"road": 25, "railings": "both"},
  {"area": [25, 25], "exit": "left", "railings": true,
   "elements": [{"kind": "P_Extra_Point", "at": [12.5, 5]}]},
  {"road": 20, "drop": 5, "railings": "both"}
]
```

An element's `at` is how far along the piece it stands and how far to the
right of the middle (negative is left). Save, and `dev` rebuilds:

```
build    build/project
pack     build/first-level.nmo (61 KB, 0 errors, 0 warnings)
verify   passed
...
pipeline: passed
trial: finished in 0:07.6 as wood (the run took 5.8 s)
  sector 1   0:04.3
  sector 2   0:03.4
  passed P_Extra_Point_01 by, 6.4 units away, near sector 1's piece 2 (area)
```

The level builds and the autopilot finishes it. The autopilot follows the
track and does not go out of its way for rewards, so "passed ... by" means the
extra point is off the line the ball takes. That is often what you want: a
reward the player has to reach for.

### Step 2: a rail and a drop

Add a rail coming down 3, which ends in the air, dropping the ball 5 into a
small area:

```json
  {"rail": 30, "drop": 3},
  {"fall": 5},
  {"area": [15, 15]}
```

A fall has to land in something that catches the ball. Put a road after it
instead of the area and the build stops, naming the piece:

```
error: sector 1, piece 6 [route/position/sector/0/5 at /sectors/0/5]: a fall lands in an area, a diamond, on a log or in a trough
```

Sectors and pieces are counted from 1. The part in brackets is where the piece
is in `route.json` (`/sectors/0/5` is the sixth piece of the first sector),
and the live preview marks the piece in red. While the build is broken, `dev`
keeps watching, so fix the piece and save again.

### Step 3: ball changers and mechanisms

Make the second sector change the ball to paper, cross a row of tilting
slabs, change back to wood and push a drawbridge over:

```json
[
  {"road": 10},
  {"trafo": "paper"},
  {"road": 10},
  {"module": "P_Modul_41", "count": 4},
  {"road": 10},
  {"trafo": "wood"},
  {"road": 10},
  {"module": "P_Modul_25"},
  {"road": 20, "railings": "both"}
]
```

```
trial: finished in 0:20.8 as wood (the run took 6.0 s)
  sector 1   0:05.9
  sector 2   0:14.9
  stood still 2.1 s at 0:07.5, near sector 2's piece 2 (trafo)
  stood still 2.1 s at 0:13.2, near sector 2's piece 6 (trafo)
  passed P_Extra_Point_01 by, 6.2 units away, near sector 1's piece 2 (area)
```

Standing still for about 2 seconds on a ball changer is the change itself. A
long stand anywhere else is a problem; see [what the trial says](#what-the-trial-says).

Mechanisms only work for some balls. The builder warns when the ball reaching
one cannot get past it. Leave out the second ball changer, and:

```
warning: a paper ball can't push P_Modul_25's plank over; a wood or stone ball does
```

| Piece | Balls that get past it |
|---|---|
| `P_Modul_03` lift | wood |
| `P_Modul_08` swing | wood, paper |
| `P_Modul_17` rotating arm | wood, stone |
| `P_Modul_19` flaps | wood, stone |
| `P_Modul_25` drawbridge | wood, stone |
| `P_Modul_29` hung plates | wood, paper |
| `P_Modul_34` stone on a box | stone |
| `P_Modul_41` slabs | paper |
| `fan`, `tower`, `fan_shaft` | paper |
| `jump` | wood, stone |
| `spiral` | wood, paper |

Every original level turns the ball back to wood before the balloon, and the
builder warns if yours does not.

## Reading the results

### The build's lines

| Line | What it means |
|---|---|
| `build` | The route was laid out. Warnings are printed above it and counted here. |
| `pack` | The level file was written, with its size. Its own warnings are listed under it. |
| `verify` | The level file was checked: floors closed, markers in place, the builder's warnings. `review` lists each reason. |
| `camera` | The in-game camera was moved along the route, looking for things that hide the ball. |
| `preview` | Pictures of the level, in `build/preview/`. |
| `pipeline` | `passed`, `review` (it builds, but look at the reasons) or `failed`. |

A `review` from the camera alone is advice, not an error. Upright mechanisms
like the drawbridge hide the ball for a moment in the original levels too.
The views it worried about are in `build/camera_pov/`.

### What the trial says

`ballance try` plays the last build through without a window (`dev --try`
does it after every build). It prints the time to each checkpoint and to the
balloon, then each place something went wrong, with the nearest piece:

- **fell at** a time, in a sector, near a piece: the ball left the track there.
- **stood still N s**: the ball made no progress. About 2 seconds on a ball
  changer is normal. Minutes at a mechanism mean the ball cannot get past it,
  usually because it is the wrong ball. When the run ends this way, it says
  `did not finish` and `ballance try` exits with 1.
- **passed X by**: a reward the line the ball takes misses.

`--sector N` starts at a later sector, which is quicker when you are working
on the end of a level, and `--json` prints the whole result.

### Warnings worth knowing

- **`the builder does not read 'eixt' (did you mean 'exit'?)`**: a field with
  a typo, or one the piece does not have. It changes nothing, so the piece is
  built as if the field were not there. To keep a note in `route.json`, start
  its key with `_`, as in `"_note": "wider later"`; such keys are left alone.
- **`... is in the ball's way over ...`**: two pieces that do not follow one
  another are too close. Something within 4.5 above a floor, or a floor that
  overlaps another, is where the ball would hit it.
- **`a ... ball can't ...`**: the wrong ball for a mechanism, as above.
- **`a route piece names no known kind; did you mean 'raod' -> 'road'?`**: a
  piece name with a typo. This one stops the build.

`BALLANCE_DEBUG=1` before a command shows the full traceback behind an error,
which helps when reporting a bug in the toolkit.

## Reusing pieces

A group of pieces you lay more than once can go in `definitions` at the top of
`route.json`, with parameters, and be laid with `use`:

```json
"definitions": {
  "bend": {
    "parameters": {"side": "left", "length": 15},
    "pieces": [
      {"road": "${length}", "railings": "both"},
      {"turn": "${side}", "railing": true}
    ]
  }
},
"sectors": [
  [
    {"use": "bend"},
    {"road": 20},
    {"use": "bend", "with": {"side": "right", "length": 20}}
  ]
]
```

`"repeat": N` lays it N times, and `"mirror": true` swaps left and right.

## Trying it in the game

```sh
ballance play build/project --sector 2              # watch the autopilot, from sector 2
ballance play build/project --self                  # play it yourself
ballance dev --play                                 # a window after every build
ballance install build/first-level.nmo
```

`build/project` is the built level's folder that `dev` writes. `install`
copies the packed level into the game's `ModLoader/Maps` folder, so it needs
Ballance Mod Loader installed. `ballance install build/first-level.nmo --slot 3` replaces the
game's third level instead, after saving the original beside it as
`Level_03.NMO.orig`; `ballance install --restore 3` puts the original back.
While an original is replaced, the toolkit will not extract meshes again from
your game, since it takes them from the originals.

## Working on any level

These commands take an original's number, a `.nmo` file or a project folder,
and need no project:

```
$ ballance info build/first-level.nmo
first-level.nmo  (68 KB, 191 objects, 22 groups)
  2 sectors, 1 checkpoint
  sector  1: extra point
  sector  2: slabs x4, drawbridge, to paper, to wood
  physics: 15 floors, 3 rails, 1 stopper
  textures: 22 (0 inside the file, 22 from the game folder)
  no problems found
```

`info` reports what the game itself would not: elements in no sector (the game
never brings them in), checkpoint counts that do not fit the sectors, and
textures that name files the game lacks.

```sh
ballance compare old.nmo build/first-level.nmo     # what changed, object by object
ballance textures 3 --export pngs/                  # every texture as a PNG
ballance textures LEVEL --set Floor_Side=me.png -o out.nmo
ballance edit LEVEL -o out.nmo --move P_Box_01=10,0,4 --sector P_Box_01=2
```

`compare` lists objects added, removed, renamed, moved or moved between
sectors (`--raw` lists every field that differs). `edit` changes a copy and
names any problem its edits introduce.

## When the toolkit updates

A new version can describe some of the game's meshes differently. The next
build then extracts them again, once, and says so:

```
extracting the game meshes again into ... (Drawbridge changed)
```

If one of your original levels is replaced at the time, it asks you to
restore it first, because the meshes come from the originals.
