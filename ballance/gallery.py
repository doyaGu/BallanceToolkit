"""The piece gallery: every piece guide example built, drawn and put on a page.

`ballance pieces --gallery DIR` writes DIR/index.html, a picture of each
example in DIR/img, its 3D scene in DIR/scenes (scripts, so the page works
opened as a file) and the levels they were drawn from in DIR/levels.
"""

from __future__ import annotations

import base64
import contextlib
import html
import io
import json
import shutil
from pathlib import Path
from typing import Any, Callable

from PIL import Image, ImageChops, ImageDraw

from .route import guide
from .route.build import build
from .view.overlays import Label
from .view.preview import auto_scale
from .view.render import Camera, Textures, render
from .view.sheet import frame
from .view.web3d import TextureFolder, web_scene
from .extract.scene import load as load_scene

YAW, PITCH, WIDTH = 35.0, 42.0, 640
MARK = (255, 214, 64)
# what every level stands round its track, left out so the pieces fill the picture
SCENERY = ('Tower', 'Stick', 'Floor_Columns', 'Pillar', 'PE_Balloon', 'SkyLayer')


def piece_places(project: Path) -> dict[str, dict[str, Any]]:
    """Each authored piece's JSON pointer in a built level, with where it
    starts and ends, from the level's source_map.json."""
    data = json.loads((project / 'source_map.json').read_text(encoding='utf-8'))
    places: dict[str, dict[str, Any]] = {}
    for entity in data.get('entities', ()):
        source = entity.get('source') or {}
        pointer = source.get('pointer')
        if not pointer or pointer in places:
            continue
        entry = (entity.get('entry') or {}).get('position')
        end = (entity.get('end') or {}).get('position')
        if entry is None and end is None:
            continue
        places[pointer] = {
            'pointer': pointer,
            'kind': entity.get('kind'),
            'sector': entity.get('sector'),
            'entry': entry or end,
            'end': end or entry,
        }
    return places


def draw_example(
    project: Path, pointers: list[str], label: str, textures: Textures, out: Path
) -> None:
    """A view of a built example level, its example pieces marked."""
    scene = [  # a project folder needs no nmo
        obj for obj in load_scene(project, None, hidden=False) if not obj.name.startswith(SCENERY)
    ]
    points_file = project / 'route_points.json'
    route = json.loads(points_file.read_text(encoding='utf-8')) if points_file.is_file() else []
    framed = frame(scene, route, None, None)
    camera = Camera(
        YAW, PITCH, framed.bounds, auto_scale(framed.bounds, YAW, PITCH, max_width=WIDTH)
    )
    image = render(scene, textures, camera)
    places = piece_places(project)
    first = next((places[p] for p in pointers if p in places), None)
    if first is not None:
        x, y, z = first['entry']
        Label((x, y + 1.0, z), MARK, label).draw(ImageDraw.Draw(image), camera)
    out.parent.mkdir(parents=True, exist_ok=True)
    _trimmed(image).save(out)


def _trimmed(image, pad: int = 16):
    """The image cut to what is drawn on it, with pad round it."""
    background = image.getpixel((0, 0))
    plain = image.copy()
    plain.paste(background, (0, 0, *image.size))
    box = ImageChops.difference(image, plain).getbbox()
    if box is None:
        return image
    left, top, right, bottom = box
    return image.crop(
        (
            max(left - pad, 0),
            max(top - pad, 0),
            min(right + pad, image.width),
            min(bottom + pad, image.height),
        )
    )


def build_gallery(
    out: Path,
    elements: Path | None,
    game: Path | None,
    *,
    only: list[str] | None = None,
    log: Callable[[str], None] = print,
) -> list[dict[str, Any]]:
    """Build and draw the guide's examples (those named in only, or all) and
    write the page.  Returns one record per entry: its picture or its error."""
    chosen = [guide.find(name) for name in only] if only else list(guide.entries())
    textures = Textures((game / 'Textures') if game and (game / 'Textures').is_dir() else None)
    folder = TextureFolder(game / 'Textures' if game else None)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'scenes').mkdir(exist_ok=True)
    shutil.copyfile(Path(__file__).resolve().with_name('view3d.js'), out / 'view3d.js')
    used_textures: dict[str, bytes] = {}
    records: list[dict[str, Any]] = []
    for entry in chosen:
        name = guide.slug(entry)
        level = out / 'levels' / name
        shutil.rmtree(level, ignore_errors=True)
        picture = out / 'img' / f'{name}.png'
        record: dict[str, Any] = {'id': entry['id'], 'image': None, 'error': None, 'warnings': []}
        said = io.StringIO()
        try:
            with contextlib.redirect_stdout(said), contextlib.redirect_stderr(said):
                code = build(guide.example_route(entry), level, elements, name)
            if code != 0:
                raise RuntimeError(f'build exited {code}')
            draw_example(level, guide.featured_pointers(entry), entry['title'], textures, picture)
            record['image'] = str(picture.relative_to(out))
            with Image.open(picture) as drawn:
                record['width'], record['height'] = drawn.size
            scene_file = out / 'scenes' / f'{name}.js'
            used_textures.update(
                write_scene(level, guide.featured_pointers(entry), folder, scene_file, name)
            )
            record['scene'] = name
        except Exception as exc:  # one bad example must not stop the gallery
            record['error'] = str(exc)
        record['warnings'] = [
            line for line in said.getvalue().splitlines() if line.startswith('warning')
        ]
        status = 'error: ' + record['error'] if record['error'] else 'ok'
        log(f'  {entry["id"]:22} {status}')
        records.append(record)
    if only is None:
        uris = {
            key: 'data:image/png;base64,' + base64.b64encode(png).decode('ascii')
            for key, png in used_textures.items()
        }
        (out / 'scenes' / 'textures.js').write_text(
            f'window.BallanceTextures = {json.dumps(uris)};\n', encoding='utf-8'
        )
        (out / 'index.html').write_text(gallery_page(records), encoding='utf-8')
    return records


def write_scene(
    level: Path, featured: list[str], folder: TextureFolder, target: Path, name: str
) -> dict[str, bytes]:
    """Writes the example's 3D scene as a script that files it under its name
    in window.BallanceScenes, marking the featured pieces; returns the
    textures it uses, as PNGs by key."""
    scene = web_scene(load_scene(level, None), folder, skip=SCENERY)
    places = piece_places(level)
    marks = []
    for pointer in featured:
        place = places.get(pointer)
        if place is None:
            continue
        (ax, ay, az), (bx, by, bz) = place['entry'], place['end']
        marks.append(
            [round((ax + bx) / 2, 2), round(max(ay, by) + 1.0, 2), round((az + bz) / 2, 2)]
        )
    payload = {
        'meta': scene.meta,
        'data': base64.b64encode(scene.data).decode('ascii'),
        'marks': marks,
    }
    target.write_text(
        '(window.BallanceScenes = window.BallanceScenes || {})'
        f'[{json.dumps(name)}] = {json.dumps(payload)};\n',
        encoding='utf-8',
    )
    return scene.textures


_STYLE = """
/* The same plan sheet as `ballance dev`'s page: cool paper, slate ink, each
   piece drawn on a dark plate beside what it is and how to write it. */
:root { color-scheme: light; --paper:#eef1f4; --sheet:#f8fafb; --ink:#1d2a36; --ink-soft:#52606d;
  --rule:#c9d2da; --plate:#1b2230; --focus:#1f6fd1; --note:#7a4d00;
  font-family: system-ui, -apple-system, "Segoe UI", sans-serif; }
* { box-sizing: border-box; }
body { margin:0; background:var(--paper); color:var(--ink); font-size:15px; line-height:1.55;
  display:grid; grid-template-columns: 230px minmax(0, 1fr); }
:focus-visible { outline:2px solid var(--focus); outline-offset:2px; }
a { color:var(--focus); }
nav { position:sticky; top:0; height:100vh; overflow:auto; padding:24px 16px 24px 24px;
  border-right:1px solid var(--rule); background:var(--sheet); }
nav h1 { font-size:20px; margin:0 0 4px; letter-spacing:-0.01em; }
nav p { margin:0 0 16px; color:var(--ink-soft); font-size:14px; }
nav label { display:block; font-size:14px; font-weight:600; margin-bottom:4px; }
nav input { width:100%; font:inherit; font-size:14px; padding:5px 8px; border:1px solid var(--rule);
  border-radius:5px; background:#fff; color:var(--ink); }
nav ol { list-style:none; margin:16px 0 0; padding:0; }
nav li.group { margin-top:12px; font-weight:600; text-transform:capitalize; }
nav li.group ol { margin:2px 0 0; }
nav li.group li { font-weight:400; }
nav li a { display:block; padding:1px 0; text-decoration:none; color:var(--ink-soft); }
nav li a:hover { color:var(--ink); text-decoration:underline; }
main { padding:8px 40px 64px; max-width:1180px; }
h2 { font-size:22px; margin:40px 0 0; padding-bottom:6px; border-bottom:2px solid var(--ink);
  text-transform:capitalize; scroll-margin-top:16px; }
.piece { display:grid; grid-template-columns: 380px minmax(0, 1fr); gap:28px; padding:24px 0;
  border-bottom:1px solid var(--rule); scroll-margin-top:16px; }
.piece figure { position:relative; margin:0; background:var(--plate); border-radius:4px;
  display:flex;
  align-items:center; justify-content:center; min-height:220px; }
.piece figure .open3d { position:absolute; right:8px; bottom:8px; font:inherit; font-size:13px;
  padding:3px 12px; border:1px solid #fff3; border-radius:5px; background:#0009; color:#fff;
  cursor:pointer; }
.piece figure .open3d:hover { background:#000c; border-color:#fff8; }
dialog { width:min(1200px, 94vw); height:min(820px, 90vh); padding:0; border:0; border-radius:6px;
  background:var(--sheet); color:var(--ink); box-shadow:0 12px 48px #0006; }
dialog[open] { display:grid; grid-template-rows:auto 1fr; }
dialog::backdrop { background:#0b101899; }
dialog header { display:flex; align-items:center; gap:10px; padding:10px 14px;
  border-bottom:1px solid var(--rule); }
dialog header h2 { margin:0 auto 0 0; padding:0; border:0; font-size:17px; text-transform:none; }
dialog header button { font:inherit; font-size:14px; padding:3px 12px; border:1px solid var(--rule);
  border-radius:6px; background:#fff; color:var(--ink); cursor:pointer; }
.stage3d { position:relative; background:var(--plate); min-height:0; }
.stage3d canvas { position:absolute; inset:0; width:100%; height:100%; touch-action:none;
  cursor:grab; }
.stage3d canvas:active { cursor:grabbing; }
.stage3d .mark { position:absolute; left:0; top:0;
  transform:translate(var(--x), var(--y)) translate(-50%, -100%); pointer-events:none;
  background:#ffd640; color:#1d2a36; font-size:12px; font-weight:600; padding:1px 7px;
  border-radius:3px; white-space:nowrap; }
.stage3d .help { position:absolute; left:12px; bottom:10px; margin:0; font-size:13px;
  color:#c3ccd6; pointer-events:none; }
.stage3d .note3d { position:absolute; inset:0; display:grid; place-items:center; margin:0;
  color:#c3ccd6; }
.stage3d .note3d[hidden] { display:none; }
.piece figure img { max-width:100%; height:auto; display:block; }
.piece figure .missing { color:#ffb4ab; padding:24px; font-size:14px; }
.piece h3 { margin:0; font-size:19px; text-wrap:balance; }
.piece h3 code { font-size:14px; font-weight:400; color:var(--ink-soft); margin-left:8px; }
.piece p { margin:4px 0 0; max-width:65ch; }
.balls { color:var(--note); }
dl { display:grid; grid-template-columns: max-content minmax(0, 1fr); gap:2px 16px;
  margin:12px 0 0; font-size:14px; }
dt { font-family: ui-monospace, "SF Mono", Menlo, monospace; font-size:13px; color:var(--ink); }
dd { margin:0; color:var(--ink-soft); }
.example { position:relative; margin-top:14px; }
pre { margin:0; padding:10px 12px; background:var(--sheet); border:1px solid var(--rule);
  border-radius:4px;
  font:13px/1.5 ui-monospace, "SF Mono", Menlo, monospace; overflow:auto; }
.example button { position:absolute; top:6px; right:6px; font:inherit; font-size:13px;
  padding:2px 10px; border:1px solid var(--rule); border-radius:4px; background:#fff;
  color:var(--ink); cursor:pointer; }
.example button:hover { border-color:var(--ink-soft); }
.context { margin-top:8px; font-size:14px; color:var(--ink-soft); }
.context code { font-size:13px; color:var(--ink); }
@media (max-width: 900px) { body { display:block; } nav { position:static; height:auto; }
  main { padding:8px 20px 48px; } .piece { grid-template-columns:1fr; } }
"""

_SCRIPT = """
document.querySelectorAll('.example button').forEach(button => {
  button.addEventListener('click', async () => {
    await navigator.clipboard.writeText(button.parentElement.querySelector('code').textContent);
    button.textContent = 'Copied';
    setTimeout(() => { button.textContent = 'Copy'; }, 1500);
  });
});
const dialog = document.getElementById('viewer');
let view = null, marks = [], markTitle = '';
const loaded = new Map();
function script(src) {
  if (!loaded.has(src)) {
    loaded.set(src, new Promise((done, fail) => {
      const tag = document.createElement('script');
      tag.src = src; tag.onload = done;
      tag.onerror = () => fail(new Error(`${src} is missing: build the gallery again`));
      document.head.appendChild(tag);
    }));
  }
  return loaded.get(src);
}
function placeMarks(v) {
  const layer = document.getElementById('marks');
  layer.replaceChildren(...marks.map(at => {
    const p = v.project(at);
    const tag = document.createElement('span');
    tag.className = 'mark';
    tag.textContent = markTitle;
    if (!p) tag.hidden = true;
    else {
      tag.style.setProperty('--x', p[0].toFixed(1) + 'px');
      tag.style.setProperty('--y', p[1].toFixed(1) + 'px');
    }
    return tag;
  }));
}
async function open3d(name, title) {
  document.getElementById('viewer-title').textContent = title;
  const note = document.getElementById('note3d');
  note.hidden = false; note.textContent = 'Loading…';
  marks = []; markTitle = title;
  dialog.showModal();
  try {
    const scripts = ['view3d.js', 'scenes/textures.js', `scenes/${name}.js`];
    await Promise.all(scripts.map(script));
    const scene = window.BallanceScenes[name];
    const bytes = Uint8Array.from(atob(scene.data), c => c.charCodeAt(0));
    if (!view) view = new View3D(document.getElementById('canvas3d'), placeMarks);
    marks = scene.marks;
    view.load(scene.meta, bytes.buffer, key => (window.BallanceTextures || {})[key] || '');
    view.fit();
    note.hidden = true;
    document.getElementById('canvas3d').focus();
  } catch (error) {
    note.textContent = `The 3D view could not open: ${error.message}`;
  }
}
document.querySelectorAll('.open3d').forEach(button => {
  button.addEventListener('click', () => open3d(button.dataset.scene, button.dataset.title));
});
document.getElementById('close3d').addEventListener('click', () => dialog.close());
document.getElementById('fit3d').addEventListener('click', () => view && view.fit());
document.getElementById('top3d').addEventListener('click', () => view && view.top());
const filter = document.getElementById('filter');
filter.addEventListener('input', () => {
  const wanted = filter.value.trim().toLowerCase();
  document.querySelectorAll('.piece').forEach(piece => {
    piece.hidden = wanted !== '' && !piece.textContent.toLowerCase().includes(wanted);
  });
  document.querySelectorAll('main section').forEach(section => {
    section.hidden = !section.querySelector('.piece:not([hidden])');
  });
});
"""


_DIALOG = """
<dialog id="viewer" aria-labelledby="viewer-title">
  <header>
    <h2 id="viewer-title"></h2>
    <button type="button" id="fit3d" title="F">Whole Example</button>
    <button type="button" id="top3d" title="T">From Above</button>
    <button type="button" id="close3d">Close</button>
  </header>
  <div class="stage3d">
    <canvas id="canvas3d" tabindex="0" aria-label="The example in 3D. Arrow keys turn it, shift and
      arrows pan, plus and minus zoom, F shows all of it, T looks down on it."></canvas>
    <div id="marks"></div>
    <p class="note3d" id="note3d" hidden></p>
    <p class="help">Drag to turn, right-drag to pan, scroll to zoom. Esc closes.</p>
  </div>
</dialog>
"""


def piece_name(entry: dict[str, Any]) -> str:
    """What a route writes for the entry: its kind, or its module's name."""
    return entry['id'].split(':', 1)[1] if entry['id'].startswith('module:') else entry['kind']


def _piece(entry: dict[str, Any], record: dict[str, Any] | None) -> str:
    e = html.escape
    if record and record.get('image'):
        picture = (
            f'<img loading="lazy" src="{e(record["image"])}" '
            f'width="{record.get("width", 640)}" height="{record.get("height", 360)}" '
            f'alt="{e(entry["title"])}, built from the example">'
        )
    else:
        problem = (record or {}).get('error') or 'Not drawn: run `ballance pieces --gallery` again.'
        picture = f'<div class="missing">{e(problem)}</div>'
    fields = ''.join(
        f'<dt>{e(field)}</dt><dd>{e(text)}</dd>' for field, text in entry['fields'].items()
    )
    balls = f'<p class="balls">{e(entry["balls"])}</p>' if entry.get('balls') else ''
    context = ''
    if entry.get('before') or entry.get('after'):
        parts = []
        if entry.get('before'):
            joined = ', '.join(json.dumps(p) for p in entry['before'])
            parts.append(f'Comes after <code>{e(joined)}</code>')
        if entry.get('after'):
            joined = ', '.join(json.dumps(p) for p in entry['after'])
            parts.append(f'goes on to <code>{e(joined)}</code>')
        context = f'<p class="context">In the picture it {"; it ".join(parts)}.</p>'
    if record and record.get('scene'):
        picture += (
            f'<button type="button" class="open3d" data-scene="{e(record["scene"])}" '
            f'data-title="{e(entry["title"])}">View in 3D</button>'
        )
    return (
        f'<article class="piece" id="{e(guide.slug(entry))}"><figure>{picture}</figure><div>'
        f'<h3>{e(entry["title"])}<code translate="no">{e(piece_name(entry))}</code></h3>'
        f'<p>{e(entry["summary"])}</p>{balls}<dl>{fields}</dl>'
        '<div class="example"><pre><code translate="no">'
        f'{e(guide.example_text(entry))}</code></pre>'
        f'<button type="button">Copy</button></div>{context}</div></article>'
    )


def gallery_page(records: list[dict[str, Any]]) -> str:
    e = html.escape
    by_id = {record['id']: record for record in records}
    groups = guide.grouped()
    contents = ''.join(
        f'<li class="group"><a href="#{e(group)}">{e(group)}</a><ol>'
        + ''.join(f'<li><a href="#{e(guide.slug(m))}">{e(m["title"])}</a></li>' for m in members)
        + '</ol></li>'
        for group, members in groups
    )
    sections = ''.join(
        f'<section id="{e(group)}" aria-labelledby="{e(group)}-title">'
        f'<h2 id="{e(group)}-title">{e(group)}</h2>'
        + ''.join(_piece(entry, by_id.get(entry['id'])) for entry in members)
        + '</section>'
        for group, members in groups
    )
    count = sum(len(members) for _, members in groups)
    return (
        '<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">'
        '<meta name="viewport" content="width=device-width, initial-scale=1">'
        '<meta name="theme-color" content="#eef1f4">'
        f'<title>Ballance pieces</title><style>{_STYLE}</style></head><body>'
        '<nav aria-label="Pieces"><h1>Ballance pieces</h1>'
        f'<p>{count} pieces a route can lay. Each example builds as shown;'
        ' copy one into a sector.</p>'
        '<label for="filter">Filter</label>'
        '<input id="filter" type="search" autocomplete="off" placeholder="paper, rail, lift…">'
        f'<ol>{contents}</ol></nav>'
        f'<main>{sections}</main>{_DIALOG}<script>{_SCRIPT}</script></body></html>\n'
    )
