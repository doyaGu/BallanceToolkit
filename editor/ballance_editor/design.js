/* Draft-only visual tools. Preview and apply use the same revision and compiler. */
(() => {
    const dialog = $('designDialog');
    const body = $('designBody');
    const info = $('designInfo');
    const preview = $('designPreview');
    const apply = $('designApply');
    let model;
    let revision;
    let read;
    let render;
    let approved;
    let pending = false;
    function add(parent, tag, text = '') {
        const e = document.createElement(tag);
        e.textContent = text;
        parent.append(e);
        return e;
    }
    function row(parent = body) {
        const e = add(parent, 'div');
        e.className = 'designRow';
        return e;
    }
    function button(parent, text, fn) {
        const b = add(parent, 'button', text);
        b.onclick = fn;
        return b;
    }
    function field(parent, title, value = '', type = 'text') {
        const label = add(parent, 'label', title);
        const el = add(label, Array.isArray(type) ? 'select' : 'input');
        if (Array.isArray(type)) {
            for (const item of type) {
                el.add(new Option(...(Array.isArray(item) ? item : [item, item])));
            }
        } else {
            el.type = type;
            if (type === 'number') {
                el.step = 'any';
            }
        }
        if (type === 'checkbox') {
            el.checked = !!value;
        } else {
            el.value = value ?? '';
        }
        return el;
    }
    function list(parent, items, make) {
        const rows = [];
        function insert(item) {
            const line = row(parent);
            const data = make(line, item);
            rows.push(data);
            button(line, '移除', () => {
                rows.splice(rows.indexOf(data), 1);
                line.remove();
                invalidate();
            });
        }
        items.forEach(insert);
        return { insert, rows };
    }
    function invalidate() {
        approved = null;
        apply.hidden = true;
        info.textContent = '';
    }
    function clear(tab) {
        invalidate();
        body.replaceChildren();
        render = null;
        for (const id of ['designRoad', 'designLatch', 'designGraph']) {
            $(id).classList.toggle('active', id === tab);
        }
    }
    function draw(svg, points = []) {
        svg.replaceChildren();
        function node(parent, tag, attrs) {
            const e = document.createElementNS('http://www.w3.org/2000/svg', tag);
            for (const [k, v] of Object.entries(attrs)) {
                e.setAttribute(k, v);
            }
            parent.append(e);
            return e;
        }
        const coords = [...model.lines, ...model.branches, model.checkpoints, points].flat();
        if (!coords.length) {
            return;
        }
        const xs = coords.map((p) => p[0]);
        const zs = coords.map((p) => p[2]);
        const x = Math.min(...xs);
        const z = Math.min(...zs);
        const w = Math.max(...xs) - x;
        const h = Math.max(...zs) - z;
        const k = Math.min(660 / Math.max(1, w), 218 / Math.max(1, h));
        const pos = (p) => [400 + (p[0] - x - w / 2) * k, 136 + (p[2] - z - h / 2) * k];
        function path(line, stroke, width) {
            node(svg, 'polyline', {
                points: line.map((p) => pos(p).join(',')).join(' '),
                stroke,
                'stroke-width': width,
                'stroke-linecap': 'round',
                fill: 'none',
            });
        }
        model.lines.forEach((line) => path(line, '#607184', 5));
        model.branches.forEach((line) => path(line, '#88a69d', 3));
        for (const [i, p] of model.checkpoints.entries()) {
            const [u, v] = pos(p);
            node(svg, 'path', {
                d: 'M ' + u + ' ' + (v - 7) + ' l 7 7 -7 7 -7 -7 Z',
                fill: '#90bafa',
            });
            node(svg, 'text', {
                x: u + 12,
                y: v + 4,
                fill: '#90bafa',
                'font-size': 12,
            }).textContent = 'CP ' + (i + 1);
        }
        if (points.length) {
            path(points, '#ffc877', 4);
        }
        for (const a of model.areas) {
            const [u, v] = pos(a.point);
            const group = node(svg, 'g', { transform: 'translate(' + u + ' ' + v + ')' });
            const active = a.name && [$('linkFrom').value, $('linkTo').value].includes(a.name);
            node(group, 'circle', {
                r: 8,
                fill: active ? '#ffcc83' : '#9de5cf',
                stroke: '#13181d',
                'stroke-width': 2,
            });
            node(group, 'text', {
                y: v > 136 ? 22 : -13,
                fill: '#c7d3dd',
                'text-anchor': 'middle',
                'font-size': 13,
            }).textContent = 'S' + a.sector + ' · ' + (a.name || '未命名');
            group.onclick = () => {
                if (!a.name) {
                    if (a.editable) {
                        $('areaNameChoice').value = a.pointer;
                        $('areaNewName').focus();
                    }
                    return;
                }
                const target =
                    a.sector < model.areas.find((x) => x.name === $('linkFrom').value)?.sector;
                const input = target ? $('linkTo') : $('linkFrom');
                if (Array.from(input.options).some((o) => o.value === a.name)) {
                    input.value = a.name;
                    input.onchange();
                }
            };
        }
    }
    function roads() {
        clear('designRoad');
        const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
        svg.setAttribute('viewBox', '0 0 800 272');
        body.append(svg);
        // Preserve the zoom while switching ports or previewing a road.
        let view = [0, 0, 800, 272];
        function setView(rect) {
            view = rect;
            svg.setAttribute('viewBox', view.join(' '));
        }
        svg.addEventListener(
            'wheel',
            (e) => {
                e.preventDefault();
                const cursor = new DOMPoint(e.clientX, e.clientY).matrixTransform(
                    svg.getScreenCTM().inverse()
                );
                const [x, y, w, h] = view;
                const factor = Math.min(800, Math.max(30, w * (e.deltaY > 0 ? 1.2 : 1 / 1.2))) / w;
                setView([
                    cursor.x + (x - cursor.x) * factor,
                    cursor.y + (y - cursor.y) * factor,
                    w * factor,
                    h * factor,
                ]);
            },
            { passive: false }
        );
        svg.ondblclick = () => setView([0, 0, 800, 272]);
        let drag;
        svg.onpointerdown = (e) => {
            if (e.target.closest('g')) {
                return;
            }
            svg.setPointerCapture(e.pointerId);
            drag = [e.clientX, e.clientY, view];
        };
        svg.onpointermove = (e) => {
            if (!drag) {
                return;
            }
            const [x, y, [a, b, w, h]] = drag;
            const scale = w / svg.getBoundingClientRect().width;
            setView([a + (x - e.clientX) * scale, b + (y - e.clientY) * scale, w, h]);
        };
        svg.onlostpointercapture = () => {
            drag = null;
        };
        const usable = model.areas.filter((a) => a.name && a.ports.length);
        const opts = (areas) => areas.map((a) => ['S' + a.sector + ' · ' + a.name, a.name]);
        const sources = usable.filter((a) => a.editable && usable.some((b) => b.sector < a.sector));
        const line = row();
        const id = field(line, '回路 ID', 'Return' + (model.branches.length + 1));
        const src = field(line, '从后区', sources.at(-1)?.name, opts(sources));
        src.id = 'linkFrom';
        const side = field(line, '出口', '', []);
        const dst = field(line, '回到前区', '', []);
        dst.id = 'linkTo';
        const dest = field(line, '入口', '', []);
        function ports(a, input) {
            input.replaceChildren(new Option('自动', ''));
            for (const p of a?.ports || []) {
                input.add(new Option({ left: '左', right: '右', straight: '前' }[p], p));
            }
        }
        dst.onchange = () => {
            invalidate();
            ports(
                usable.find((a) => a.name === dst.value),
                dest
            );
            draw(svg);
        };
        src.onchange = () => {
            const a = sources.find((n) => n.name === src.value);
            ports(a, side);
            dst.replaceChildren(
                ...opts(usable.filter((b) => b.sector < a?.sector)).map(
                    (pair) => new Option(...pair)
                )
            );
            dst.onchange();
        };
        src.onchange();
        line.oninput = () => draw(svg);
        add(
            body,
            'p',
            '点击平台选择端点。滚轮缩放，拖动平移，双击复位。蓝色菱形为存档点，灰线按零件端点示意。'
        );
        if (!sources.length) {
            add(body, 'p', '需要在两个不同小节各放一个有空闲侧面的命名平台。');
        }
        const unnamed = model.areas.filter((a) => !a.name && a.editable);
        if (unnamed.length) {
            const names = row();
            const pick = field(
                names,
                '未命名平台',
                unnamed[0].pointer,
                unnamed.map((a) => ['S' + a.sector + ' · ' + a.pointer.split('/').pop(), a.pointer])
            );
            pick.id = 'areaNameChoice';
            const name = field(names, '平台名');
            name.id = 'areaNewName';
            button(names, '命名到草稿', () =>
                commit('name_area', { pointer: pick.value, name: name.value })
            );
        }
        read = () => [
            'connect',
            {
                source: src.value,
                target: dst.value,
                side: side.value,
                target_side: dest.value,
                edge_id: id.value,
            },
        ];
        render = (r) => {
            draw(svg, r.points);
            const label = { left: '左侧', right: '右侧', straight: '正前方' };
            info.textContent =
                r.source +
                ' → ' +
                r.target +
                ' · ' +
                label[r.side] +
                ' → ' +
                label[r.target_side] +
                ' · ' +
                r.length.toFixed(2) +
                ' 单位。回路双向可走，请实测是否形成捷径。';
        };
    }
    function latches(selected = '') {
        clear('designLatch');
        const old = model.latches.find((l) => l.id === selected);
        const head = row();
        const choose = field(head, '机关', selected, [
            ['新建', ''],
            ...model.latches.map((l) => l.id),
        ]);
        choose.onchange = () => latches(choose.value);
        const id = field(head, 'ID', selected);
        id.readOnly = !!old;
        const mode = field(head, '触发方式', old?.mode || 'all', [
            ['同时满足', 'all'],
            ['任一满足', 'any'],
            ['依次触发', 'sequence'],
            ['累计收集', 'collect'],
        ]);
        const sector = field(head, '小节', old?.sector || 1, 'number');
        const ms = field(head, '移动毫秒', old?.duration_ms || 1000, 'number');
        if (old) {
            button(head, '删除机关', () => commit('remove_latch', { id: selected }));
        }
        const options = add(body, 'datalist');
        options.id = 'objectNames';
        for (const name of new Set([
            ...model.props,
            ...Object.keys(model.objects),
            'Ball_Wood',
            'Ball_Paper',
            'Ball_Stone',
        ])) {
            const option = add(options, 'option');
            option.value = name;
        }
        function object(parent, title, value) {
            const input = field(parent, title, value);
            input.setAttribute('list', options.id);
            return input;
        }
        add(body, 'h3', '触发条件 · 按行顺序检测');
        const sensors = list(add(body, 'div'), old?.sensors || [{}], (line, s) => {
            const actor = object(line, '物体 / 玩家球', s.body || 'Ball_Wood');
            const socket = object(line, '感应点', s.socket);
            const radius = field(line, '半径', s.radius ?? 1.5, 'number');
            return () => ({
                body: actor.value,
                socket: socket.value,
                radius: Number(radius.value),
            });
        });
        button(body, '＋ 条件', () => sensors.insert({}));
        add(body, 'h3', '联动目标 · 从模型原位移动到世界坐标');
        const moves = list(add(body, 'div'), old?.moves || [{}], (line, m) => {
            const target = object(line, '运动模型', m.target);
            const xyz = ['X', 'Y', 'Z'].map((k, i) => field(line, k, m.to?.[i] ?? 0, 'number'));
            const solid = field(line, '实体碰撞', m.solid || 'never', [
                ['移动前', 'before'],
                ['移动后', 'after'],
                ['无', 'never'],
            ]);
            target.onchange = () => {
                const pos = model.objects[target.value];
                if (pos) {
                    xyz.forEach((e, i) => {
                        e.value = pos[i];
                    });
                }
            };
            return () => ({
                target: target.value,
                from: target.value === m.target ? m.from : model.objects[target.value],
                to: xyz.map((e) => Number(e.value)),
                solid: solid.value,
            });
        });
        button(body, '＋ 联动目标', () => moves.insert({}));
        read = () => {
            if (!old && model.latches.some((l) => l.id === id.value)) {
                throw Error('机关 ID 已存在');
            }
            return [
                'save_latch',
                {
                    ...old,
                    kind: 'latch',
                    id: id.value,
                    sector: Number(sector.value),
                    duration_ms: Number(ms.value),
                    mode: mode.value,
                    sensors: sensors.rows.map((f) => f()),
                    moves: moves.rows.map((f) => f()),
                },
            ];
        };
        render = () => {
            info.textContent = '条件和动作格式有效。应用时将重建关卡，检查模型碰撞和脚本引用。';
        };
    }
    function graph() {
        clear('designGraph');
        const current = model.progression || {
            regions: { Start: 1, Finish: model.sectors },
            start: 'Start',
            finish: ['Finish'],
            edges: [{ id: 'walk', from: 'Start', to: 'Finish' }],
        };
        const line = row();
        const start = field(line, '起点', current.start);
        const finish = field(line, '终点', current.finish.join(','));
        const flags = field(line, '状态名', (current.flags || []).join(','));
        const initial = field(line, '初始开启', (current.initial || []).join(','));
        const split = (input) =>
            input.value
                .split(/[,，]/)
                .map((s) => s.trim())
                .filter(Boolean);
        add(body, 'p', '多个名称用逗号分开。这里验证声明的解谜逻辑，不会改变关卡触发器。');
        add(body, 'h3', '区域');
        const regions = list(
            add(body, 'div'),
            Object.entries(current.regions),
            (line, [name, n]) => {
                const region = field(line, '名称', name);
                const sector = field(line, '小节', n, 'number');
                return () => [region.value, Number(sector.value)];
            }
        );
        button(body, '＋ 区域', () => regions.insert(['', 1]));
        add(body, 'h3', '连线与状态变化');
        const edges = list(add(body, 'div'), current.edges, (line, e) => {
            const id = field(line, 'ID', e.id);
            const from = field(line, '从', e.from);
            const to = field(line, '到', e.to);
            const both = field(line, '双向', e.both, 'checkbox');
            const changes = Object.entries({
                needs: '须开启',
                excludes: '须关闭',
                set: '开启',
                clear: '关闭',
            }).map(([k, v]) => [k, field(line, v, (e[k] || []).join(','))]);
            return () => ({
                id: id.value,
                from: from.value,
                to: to.value,
                both: both.checked,
                ...Object.fromEntries(changes.map(([k, v]) => [k, split(v)])),
            });
        });
        button(body, '＋ 连线', () => edges.insert({}));
        read = () => {
            const names = Object.fromEntries(regions.rows.map((f) => f()));
            if (Object.keys(names).length !== regions.rows.length) {
                throw Error('区域名重复');
            }
            return [
                'progression',
                {
                    regions: names,
                    edges: edges.rows.map((f) => f()),
                    start: start.value,
                    finish: split(finish),
                    flags: split(flags),
                    initial: split(initial),
                },
            ];
        };
        render = (r) => {
            info.textContent = [
                r.status === 'passed' ? '通过' : '发现问题',
                r.states + ' 个状态 · ' + r.trapped_states + ' 个死局',
                '最短路径 ' + (r.shortest?.join(' → ') ?? '无解'),
                r.unreachable_regions.length ? '无法到达 ' + r.unreachable_regions.join('、') : '',
                r.unreachable_edges.length ? '无法使用 ' + r.unreachable_edges.join('、') : '',
                ...r.examples.map((e) => '死局 ' + e.region + ' · ' + e.path.join(' → ')),
            ]
                .filter(Boolean)
                .join('\n');
        };
    }
    async function commit(action, piece) {
        if (pending || busy) {
            return;
        }
        if (revision !== state.revision) {
            info.textContent = '草稿已变化，请重新打开面板';
            return;
        }
        dialog.close();
        await documentAction(action, piece);
    }
    body.addEventListener('input', invalidate);
    body.addEventListener('click', (event) => {
        if (event.target.tagName === 'BUTTON') {
            invalidate();
        }
    });
    preview.onclick = async () => {
        if (pending) {
            return;
        }
        invalidate();
        pending = true;
        const version = read;
        try {
            const [action, piece] = read();
            info.textContent = '正在检查…';
            const result = await api('/design', { revision, action, piece });
            if (version !== read || JSON.stringify(piece) !== JSON.stringify(read()[1])) {
                return;
            }
            render(result);
            approved = [action, piece];
            apply.hidden = false;
        } catch (error) {
            info.textContent = error.message;
        } finally {
            pending = false;
        }
    };
    apply.onclick = () => {
        if (approved) {
            commit(...approved);
        }
    };
    $('designRoad').onclick = roads;
    $('designLatch').onclick = () => latches();
    $('designGraph').onclick = graph;
    $('designClose').onclick = () => dialog.close();
    $('designOpen').onclick = async () => {
        if (busy || before) {
            notify('请先返回当前草稿');
            return;
        }
        revision = state.revision;
        try {
            model = await api('/design', { revision });
            roads();
            dialog.showModal();
        } catch (error) {
            notify(error.message);
        }
    };
})();
