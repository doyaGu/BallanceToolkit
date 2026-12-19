'use strict';
/* A built level in 3D, for the live preview and the piece gallery.

   new View3D(canvas, onFrame) draws into a canvas; load(meta, buffer, textureUrl)
   takes what btk::view::build_web_scene (btk) writes.  Drag to turn, right-drag or
   shift-drag to pan, wheel to zoom; with the canvas focused, arrow keys turn
   (shift: pan), + and - zoom, F frames the level and T looks down on it.
   Ballance's world is left-handed (yaw 0 looks along +Z with +X on the
   right), as the 2D previews draw it.  onFrame runs after every draw so a
   page can place its markers with project(). */
(function () {
  // Lit as Virtools' fixed pipeline lights a level: one sun and an ambient
  // floor, the texture modulating emissive + diffuse, specular added on top.
  // Textures named *_Environment are sampled by the view's reflection
  // (Virtools' reflect texgen), which makes rails look like polished metal.
  const VS = `#version 300 es
in vec3 p; in vec3 n; in vec2 uv;
uniform mat4 m;
uniform vec3 shift;
out vec3 normal; out vec2 tc; out vec3 world;
void main() { world = p + shift; gl_Position = m * vec4(world, 1.); normal = n; tc = uv; }`;
  const FS = `#version 300 es
precision mediump float;
in vec3 normal; in vec2 tc; in vec3 world;
uniform sampler2D tex; uniform float hasTex; uniform float environment;
uniform vec4 diffuse; uniform vec3 emissive; uniform vec3 specular; uniform float power;
uniform vec3 eye; uniform mat3 view;
uniform float fade; uniform float cut; uniform vec3 background;
out vec4 o;
const vec3 SUN = vec3(.35, .8, -.5);
void main() {
  vec3 nn = dot(normal, normal) > 1e-8 ? normalize(normal) : vec3(0., 1., 0.);
  vec3 toEye = normalize(eye - world);
  if (dot(nn, toEye) < 0.) nn = -nn;  // faces seen from behind light as their front
  vec3 sun = normalize(SUN);
  vec2 coords = tc;
  if (environment > .5) {
    // RCKMaterial::TexGenEffect "reflect": the camera-space reflection, scaled by
    // 0.4 about the texture's middle with V flipped (as libnmo's render_draw.c)
    vec3 r = reflect(-toEye, nn) * view;
    coords = vec2(.5 + .4 * r.x, .5 - .4 * r.y);
  }
  vec4 t = hasTex > .5 ? texture(tex, coords) : vec4(1.);
  float alpha = t.a * diffuse.a;
  if (alpha < cut) discard;
  vec3 lit = min(emissive + diffuse.rgb * (.4 + .6 * max(dot(nn, sun), 0.)), vec3(1.15));
  float shine = power > 1.5 ? pow(max(dot(nn, normalize(sun + toEye)), 0.), power) : 0.;
  vec3 colour = t.rgb * lit + specular * shine * .35;
  o = vec4(mix(background, colour, fade), alpha);
}`;
  // The ball's path from a test run: round dots, each its sector's colour.
  const PATH_VS = `#version 300 es
in vec3 p; in vec3 c;
uniform mat4 m; uniform float size;
out vec3 colour;
void main() { gl_Position = m * vec4(p, 1.); gl_PointSize = size; colour = c; }`;
  const PATH_FS = `#version 300 es
precision mediump float;
in vec3 colour;
out vec4 o;
void main() {
  vec2 d = gl_PointCoord - .5;
  float r = dot(d, d);
  if (r > .25) discard;
  o = vec4(mix(colour, vec3(1.), r > .16 ? .0 : .25), 1.);
}`;
  const FOV = 40 * Math.PI / 180;
  const BACKGROUND = [0.106, 0.133, 0.188];

  const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

  class View3D {
    constructor(canvas, onFrame) {
      this.canvas = canvas;
      this.onFrame = onFrame || (() => {});
      const gl = canvas.getContext('webgl2', {antialias: true});
      if (!gl) throw new Error('This browser has no WebGL 2, which the 3D view needs.');
      this.gl = gl;
      const shader = (type, src) => {
        const s = gl.createShader(type);
        gl.shaderSource(s, src);
        gl.compileShader(s);
        if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) throw new Error(gl.getShaderInfoLog(s));
        return s;
      };
      const link = (vs, fs) => {
        const program = gl.createProgram();
        gl.attachShader(program, shader(gl.VERTEX_SHADER, vs));
        gl.attachShader(program, shader(gl.FRAGMENT_SHADER, fs));
        gl.linkProgram(program);
        if (!gl.getProgramParameter(program, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(program));
        return program;
      };
      const program = link(VS, FS);
      this.program = program;
      this.pathProgram = link(PATH_VS, PATH_FS);
      this.pathU = {m: gl.getUniformLocation(this.pathProgram, 'm'), size: gl.getUniformLocation(this.pathProgram, 'size')};
      this.pathAttrs = ['p', 'c'].map(k => gl.getAttribLocation(this.pathProgram, k));
      this.pathVao = gl.createVertexArray();
      this.pathBuffers = [gl.createBuffer(), gl.createBuffer()];
      this.pathCount = 0;
      this.u = Object.fromEntries(['m', 'shift', 'tex', 'hasTex', 'environment', 'diffuse', 'emissive', 'specular',
        'power', 'eye', 'view', 'fade', 'cut', 'background']
        .map(k => [k, gl.getUniformLocation(program, k)]));
      this.attrs = ['p', 'n', 'uv'].map(k => gl.getAttribLocation(program, k));
      this.vao = gl.createVertexArray();
      this.buffers = [gl.createBuffer(), gl.createBuffer(), gl.createBuffer()];
      this.textures = new Map();
      this.meta = null;
      this.sector = null;
      this.camera = {target: [0, 0, 0], yaw: 35, pitch: 42, dist: 100};
      this.pending = false;
      this._listen();
      new ResizeObserver(() => this.redraw()).observe(canvas);
    }

    load(meta, buffer, textureUrl) {
      const gl = this.gl;
      const first = this.meta === null;
      this.meta = meta;
      const n = meta.triangles * 3;
      const blocks = [new Float32Array(buffer, 0, n * 3), new Float32Array(buffer, n * 12, n * 3),
        new Float32Array(buffer, n * 24, n * 2)];
      this.positions = blocks[0];
      this.shifts = new Map();
      gl.bindVertexArray(this.vao);
      blocks.forEach((data, i) => {
        gl.bindBuffer(gl.ARRAY_BUFFER, this.buffers[i]);
        gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
        gl.enableVertexAttribArray(this.attrs[i]);
        gl.vertexAttribPointer(this.attrs[i], i === 2 ? 2 : 3, gl.FLOAT, false, 0, 0);
      });
      gl.bindVertexArray(null);
      for (const batch of meta.batches) {
        if (batch.texture && !this.textures.has(batch.texture)) this._texture(batch.texture, textureUrl(batch.texture));
      }
      if (first) this.fit();
      this.redraw();
    }

    // Ray-test the actual triangle ranges. Multiple material batches may
    // belong to one object. Distances are in the same basis as project().
    pick(clientX, clientY) {
      const r = this.canvas.getBoundingClientRect(), k = Math.tan(FOV / 2);
      const x = (2 * (clientX - r.left) - r.width) * k / r.height;
      const y = (1 - 2 * (clientY - r.top) / r.height) * k;
      const {forward, right, up, eye} = this._basis();
      const dir = forward.map((v,i) => v + x * right[i] + y * up[i]);
      const sub = (a,b) => [a[0]-b[0],a[1]-b[1],a[2]-b[2]];
      const p = this.positions, vertex = n => p.subarray(n, n+3);
      let nearest = Infinity, hit = null;
      for (const b of this.meta.batches) {
        if (!b.object) continue;
        const origin = sub(eye, this.shifts.get(b.object) || [0,0,0]);
        for (let n=b.first*9; n<(b.first+b.count)*9; n+=9) {
          const a=vertex(n), u=sub(vertex(n+3),a), v=sub(vertex(n+6),a);
          const h=cross(dir,v), det=dot(u,h);
          if (Math.abs(det)<1e-8) continue;
          const s=sub(origin,a), f=dot(s,h)/det;
          if (f<0 || f>1) continue;
          const q=cross(s,u), g=dot(dir,q)/det;
          if (g<0 || f+g>1) continue;
          const t=dot(v,q)/det;
          if (t>Math.max(.05,this.camera.dist*.01) && t<nearest) {
            nearest=t; hit=b.object;
          }
        }
      }
      return hit;
    }

    locate(name, focus=false) {
      this.selected=name;
      const lo=[Infinity,Infinity,Infinity], hi=lo.map(v=>-v);
      for(const b of this.meta.batches) if(b.object===name) {
        for(let n=b.first*9;n<(b.first+b.count)*9;n++) {
          const i=n%3, p=this.positions[n];
          lo[i]=Math.min(lo[i],p); hi[i]=Math.max(hi[i],p);
        }
      }
      this.redraw();
      if(!Number.isFinite(lo[0]))return null;
      const shift=this.shifts.get(name)||[0,0,0];
      const center=lo.map((v,i)=>(v+hi[i])*.5+shift[i]);
      if(focus)this.lookAt(center,Math.max(35,Math.hypot(...lo.map((v,i)=>hi[i]-v))*2));
      return center;
    }

    _texture(key, url) {
      const gl = this.gl;
      this.textures.set(key, null);
      const image = new Image();
      image.onload = () => {
        const tex = gl.createTexture();
        gl.bindTexture(gl.TEXTURE_2D, tex);
        gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA, gl.RGBA, gl.UNSIGNED_BYTE, image);
        gl.generateMipmap(gl.TEXTURE_2D);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.LINEAR_MIPMAP_LINEAR);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, gl.REPEAT);
        gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, gl.REPEAT);
        this.textures.set(key, tex);
        this.redraw();
      };
      image.src = url;
    }

    /* Shows a path: points as x, y, z triples and colours as r, g, b in 0..1, one a point. */
    setPath(points, colours) {
      const gl = this.gl;
      gl.bindVertexArray(this.pathVao);
      [points, colours].forEach((data, i) => {
        gl.bindBuffer(gl.ARRAY_BUFFER, this.pathBuffers[i]);
        gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
        gl.enableVertexAttribArray(this.pathAttrs[i]);
        gl.vertexAttribPointer(this.pathAttrs[i], 3, gl.FLOAT, false, 0, 0);
      });
      gl.bindVertexArray(null);
      this.pathCount = points.length / 3;
      this.redraw();
    }

    /* Frames the whole level from the usual three-quarter view. */
    fit() {
      if (!this.meta) return;
      this._frame(35, 42);
    }

    /* Looks straight down, +X to the right and +Z up the screen, like the plan. */
    top() {
      this._frame(0, 90);
    }

    /* Turns to yaw and pitch and backs off just far enough to see every corner of the bounds. */
    _frame(yaw, pitch) {
      if (!this.meta) return;
      const [low, high] = this.meta.bounds;
      const c = this.camera;
      c.target = low.map((v, i) => (v + high[i]) / 2);
      c.yaw = yaw; c.pitch = pitch; c.dist = 1;
      const {forward, right, up} = this._basis();
      const tanV = Math.tan(FOV / 2);
      const aspect = (this.canvas.clientWidth || 1) / (this.canvas.clientHeight || 1);
      let dist = 5;
      for (const x of [low[0], high[0]]) for (const y of [low[1], high[1]]) for (const z of [low[2], high[2]]) {
        const d = [x - c.target[0], y - c.target[1], z - c.target[2]];
        const ahead = dot(d, forward);
        dist = Math.max(dist, ahead + Math.abs(dot(d, up)) / tanV, ahead + Math.abs(dot(d, right)) / (tanV * aspect));
      }
      c.dist = dist * 1.06;
      this.redraw();
    }

    /* Moves the view's centre to a point, keeping the angle; closer when far out. */
    lookAt(point, dist) {
      this.camera.target = point.slice();
      if (dist) this.camera.dist = Math.min(this.camera.dist, dist);
      this.redraw();
    }

    /* Fades every sector but this one (null: none). */
    setSector(sector) {
      this.sector = sector;
      this.redraw();
    }

    _basis() {
      const c = this.camera, y = c.yaw * Math.PI / 180, p = c.pitch * Math.PI / 180;
      const forward = [Math.sin(y) * Math.cos(p), -Math.sin(p), Math.cos(y) * Math.cos(p)];
      const right = [Math.cos(y), 0, -Math.sin(y)];
      let up = cross(forward, right);
      if (up[1] < 0) up = up.map(v => -v);
      const eye = c.target.map((v, i) => v - forward[i] * c.dist);
      return {forward, right, up, eye};
    }

    _matrix() {
      const {forward, right, up, eye} = this._basis();
      const w = this.canvas.width || 1, h = this.canvas.height || 1;
      const f = 1 / Math.tan(FOV / 2), aspect = w / h;
      const near = Math.max(this.camera.dist * 0.01, 0.05), far = this.camera.dist * 4 + 2000;
      const back = forward.map(v => -v);
      const rows = [right, up, back];
      const view = rows.map(r => [...r, -dot(r, eye)]);
      // perspective on view rows, column-major for WebGL
      const P = [
        [f / aspect, 0, 0, 0],
        [0, f, 0, 0],
        [0, 0, (far + near) / (near - far), 2 * far * near / (near - far)],
        [0, 0, -1, 0],
      ];
      const V = [...view, [0, 0, 0, 1]];
      const M = P.map(pr => [0, 1, 2, 3].map(col => pr.reduce((s, pv, k) => s + pv * V[k][col], 0)));
      this.clip = M;
      return new Float32Array([0, 1, 2, 3].flatMap(col => M.map(row => row[col])));
    }

    /* Where a world point shows on the canvas, in CSS pixels; null behind the camera. */
    project(point) {
      const M = this.clip;
      if (!M) return null;
      const v = [...point, 1];
      const [x, y, , w] = M.map(row => dot4(row, v));
      if (w <= 0.01) return null;
      const r = this.canvas.getBoundingClientRect();
      return [(x / w * 0.5 + 0.5) * r.width, (0.5 - y / w * 0.5) * r.height];
    }

    redraw() {
      if (this.pending) return;
      this.pending = true;
      requestAnimationFrame(() => { this.pending = false; this._draw(); });
    }

    _draw() {
      const gl = this.gl, canvas = this.canvas;
      const scale = window.devicePixelRatio || 1;
      const w = Math.round(canvas.clientWidth * scale), h = Math.round(canvas.clientHeight * scale);
      if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
      gl.viewport(0, 0, w, h);
      gl.clearColor(...BACKGROUND, 1);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      const matrix = this._matrix();
      if (this.meta) {
        gl.useProgram(this.program);
        gl.bindVertexArray(this.vao);
        gl.uniformMatrix4fv(this.u.m, false, matrix);
        const {right, up, forward, eye} = this._basis();
        // mat3 columns are right, up, back, so r * view gives view-space coordinates
        gl.uniformMatrix3fv(this.u.view, false, new Float32Array([...right, ...up, ...forward.map(v => -v)]));
        gl.uniform3fv(this.u.eye, eye);
        gl.uniform3fv(this.u.background, BACKGROUND);
        gl.uniform1i(this.u.tex, 0);
        gl.enable(gl.DEPTH_TEST);
        const pass = (blend) => {
          for (const b of this.meta.batches) {
            if (b.blend !== blend) continue;
            const tex = b.texture ? this.textures.get(b.texture) : null;
            gl.activeTexture(gl.TEXTURE0);
            gl.bindTexture(gl.TEXTURE_2D, tex || null);
            gl.uniform1f(this.u.hasTex, tex ? 1 : 0);
            gl.uniform1f(this.u.environment, b.environment ? 1 : 0);
            gl.uniform3fv(this.u.shift, this.shifts.get(b.object) || [0,0,0]);
            gl.uniform4fv(this.u.diffuse, b.diffuse);
            gl.uniform3fv(this.u.emissive, b.object && this.selected===b.object ? [.15,.6,.45] : b.emissive);
            gl.uniform3fv(this.u.specular, b.specular);
            gl.uniform1f(this.u.power, b.power);
            gl.uniform1f(this.u.fade, this.sector === null || b.sector === this.sector || b.sector === 0 ? 1 : 0.35);
            gl.uniform1f(this.u.cut, blend ? 0.02 : 0.5);
            gl.drawArrays(gl.TRIANGLES, b.first * 3, b.count * 3);
          }
        };
        gl.disable(gl.BLEND);
        gl.depthMask(true);
        pass(false);
        if (this.pathCount) {
          gl.useProgram(this.pathProgram);
          gl.bindVertexArray(this.pathVao);
          gl.uniformMatrix4fv(this.pathU.m, false, matrix);
          gl.uniform1f(this.pathU.size, 5 * (window.devicePixelRatio || 1));
          gl.drawArrays(gl.POINTS, 0, this.pathCount);
          gl.useProgram(this.program);
          gl.bindVertexArray(this.vao);
        }
        gl.enable(gl.BLEND);
        gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
        gl.depthMask(false);
        pass(true);
        gl.depthMask(true);
        gl.bindVertexArray(null);
      }
      this.onFrame(this);
    }

    _pan(dx, dy) {
      const {right, up} = this._basis();
      const per = 2 * this.camera.dist * Math.tan(FOV / 2) / (this.canvas.clientHeight || 1);
      this.camera.target = this.camera.target.map((v, i) => v - right[i] * dx * per + up[i] * dy * per);
      this.redraw();
    }

    _turn(dx, dy) {
      const c = this.camera;
      c.yaw = (c.yaw + dx * 0.4) % 360;
      c.pitch = Math.min(90, Math.max(5, c.pitch + dy * 0.3));
      this.redraw();
    }

    _zoom(factor) {
      this.camera.dist = Math.min(1e5, Math.max(2, this.camera.dist * factor));
      this.redraw();
    }

    _listen() {
      const canvas = this.canvas;
      let drag = null;
      canvas.addEventListener('contextmenu', e => e.preventDefault());
      canvas.addEventListener('pointerdown', e => {
        drag = {x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey};
        canvas.setPointerCapture(e.pointerId);
      });
      canvas.addEventListener('pointermove', e => {
        if (!drag) return;
        const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
        drag.x = e.clientX; drag.y = e.clientY;
        if (drag.pan) this._pan(dx, dy); else this._turn(dx, dy);
      });
      const end = () => { drag = null; };
      canvas.addEventListener('pointerup', end);
      canvas.addEventListener('pointercancel', end);
      canvas.addEventListener('wheel', e => {
        e.preventDefault();
        this._zoom(Math.exp(e.deltaY * (e.deltaMode === 1 ? 0.05 : 0.0015)));
      }, {passive: false});
      canvas.addEventListener('keydown', e => {
        const step = 24;
        const keys = {
          ArrowLeft: () => (e.shiftKey ? this._pan(step, 0) : this._turn(-step / 2, 0)),
          ArrowRight: () => (e.shiftKey ? this._pan(-step, 0) : this._turn(step / 2, 0)),
          ArrowUp: () => (e.shiftKey ? this._pan(0, step) : this._turn(0, step / 2)),
          ArrowDown: () => (e.shiftKey ? this._pan(0, -step) : this._turn(0, -step / 2)),
          '+': () => this._zoom(0.85), '=': () => this._zoom(0.85), '-': () => this._zoom(1 / 0.85),
          f: () => this.fit(), F: () => this.fit(), t: () => this.top(), T: () => this.top(),
        };
        if (keys[e.key] && !e.metaKey && !e.ctrlKey && !e.altKey) { e.preventDefault(); keys[e.key](); }
      });
    }
  }

  function dot4(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]; }

  window.View3D = View3D;
})();
