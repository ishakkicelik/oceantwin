// Vectors, matrices (column major) and small helpers for WebGL 2.
'use strict';
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const mulS = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const unit = a => mulS(a, 1 / (Math.hypot(...a) || 1));
const clamp = (x, lo, hi) => Math.max(lo, Math.min(hi, x));
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); };

const M4 = {
  mul(a, b) {
    const o = new Float32Array(16);
    for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++)
      o[c * 4 + r] = a[r] * b[c * 4] + a[4 + r] * b[c * 4 + 1] + a[8 + r] * b[c * 4 + 2] + a[12 + r] * b[c * 4 + 3];
    return o;
  },
  perspective(fov, aspect, near, far) {
    const t = 1 / Math.tan(fov / 2);
    return new Float32Array([t / aspect, 0, 0, 0, 0, t, 0, 0, 0, 0, (far + near) / (near - far), -1, 0, 0, 2 * far * near / (near - far), 0]);
  },
  ortho(r, near, far) {
    return new Float32Array([1 / r, 0, 0, 0, 0, 1 / r, 0, 0, 0, 0, -2 / (far - near), 0, 0, 0, -(far + near) / (far - near), 1]);
  },
  lookAt(eye, at, up) {
    const z = unit(sub(eye, at)), x = unit(cross(up, z)), y = cross(z, x);
    return new Float32Array([x[0], y[0], z[0], 0, x[1], y[1], z[1], 0, x[2], y[2], z[2], 0, -dot(x, eye), -dot(y, eye), -dot(z, eye), 1]);
  },
  inverse(m) { // Gauss-Jordan in double precision
    const a = [];
    for (let r = 0; r < 4; r++) { a.push([m[r], m[4 + r], m[8 + r], m[12 + r], 0, 0, 0, 0]); a[r][4 + r] = 1; }
    for (let c = 0; c < 4; c++) {
      let p = c;
      for (let r = c; r < 4; r++) if (Math.abs(a[r][c]) > Math.abs(a[p][c])) p = r;
      [a[c], a[p]] = [a[p], a[c]];
      const d = a[c][c];
      for (let k = 0; k < 8; k++) a[c][k] /= d;
      for (let r = 0; r < 4; r++) if (r !== c) { const f = a[r][c]; for (let k = 0; k < 8; k++) a[r][k] -= f * a[c][k]; }
    }
    const o = new Float32Array(16);
    for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) o[c * 4 + r] = a[r][4 + c];
    return o;
  },
  apply: (m, p) => [0, 1, 2, 3].map(r => m[r] * p[0] + m[4 + r] * p[1] + m[8 + r] * p[2] + m[12 + r]),
  identity: new Float32Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
};

const canvas = document.getElementById('gl');
const gl = canvas.getContext('webgl2', {antialias: false, powerPreference: 'high-performance'});
function fail(text) {
  const e = document.getElementById('message');
  e.textContent = text;
  e.hidden = false;
  throw new Error(text);
}
if (!gl || !gl.getExtension('EXT_color_buffer_float') || !gl.getExtension('OES_texture_float_linear'))
  fail('This viewer needs WebGL 2 with float textures. Please turn on hardware acceleration in the browser.');
const ANISO = gl.getExtension('EXT_texture_filter_anisotropic');
const HEAD = '#version 300 es\nprecision highp float; precision highp int; precision highp sampler2D; precision highp sampler3D; precision highp samplerCube; precision highp sampler2DShadow;\n';
const QUAD_VS = HEAD + 'out vec2 uv; void main() { uv = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2); gl_Position = vec4(uv * 2. - 1., 0., 1.); }';

function program(vertex, fragment) {
  const p = gl.createProgram();
  for (const [type, source] of [[gl.VERTEX_SHADER, vertex], [gl.FRAGMENT_SHADER, fragment]]) {
    const s = gl.createShader(type);
    gl.shaderSource(s, source);
    gl.compileShader(s);
    if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) fail('Shader error: ' + gl.getShaderInfoLog(s));
    gl.attachShader(p, s);
  }
  gl.linkProgram(p);
  if (!gl.getProgramParameter(p, gl.LINK_STATUS)) fail('Shader link error: ' + gl.getProgramInfoLog(p));
  const u = {};
  let units = 0;
  for (let i = 0; i < gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i++) {
    const a = gl.getActiveUniform(p, i), sampler = [gl.SAMPLER_2D, gl.SAMPLER_3D, gl.SAMPLER_CUBE, gl.SAMPLER_2D_SHADOW].includes(a.type);
    u[a.name.replace('[0]', '')] = {at: gl.getUniformLocation(p, a.name), type: a.type, unit: sampler ? units : -1, size: a.size};
    if (sampler) units++;
  }
  return {p, u};
}

const shared = {}; // uniforms that many programs need
let active = null;
function use(prog, values = {}) {
  if (active !== prog) { gl.useProgram(prog.p); active = prog; }
  for (const k in active.u) { const v = k in values ? values[k] : shared[k]; if (v !== undefined) set(k, v); }
}
function set(name, v) {
  const u = active.u[name];
  if (!u) return;
  if (u.unit >= 0) {
    gl.activeTexture(gl.TEXTURE0 + u.unit);
    gl.bindTexture(u.type === gl.SAMPLER_3D ? gl.TEXTURE_3D : u.type === gl.SAMPLER_CUBE ? gl.TEXTURE_CUBE_MAP : gl.TEXTURE_2D, v);
    gl.uniform1i(u.at, u.unit);
    return;
  }
  switch (u.type) {
    case gl.FLOAT: if (u.size > 1) gl.uniform1fv(u.at, v); else gl.uniform1f(u.at, v); break;
    case gl.INT: gl.uniform1i(u.at, v); break;
    case gl.INT_VEC2: gl.uniform2iv(u.at, v); break;
    case gl.FLOAT_VEC2: gl.uniform2fv(u.at, v); break;
    case gl.FLOAT_VEC3: gl.uniform3fv(u.at, v); break;
    case gl.FLOAT_VEC4: gl.uniform4fv(u.at, v); break;
    case gl.FLOAT_MAT4: gl.uniformMatrix4fv(u.at, false, v); break;
  }
}

const FORMATS = {
  rgba16f: [gl.RGBA16F, gl.RGBA, gl.HALF_FLOAT], rgba32f: [gl.RGBA32F, gl.RGBA, gl.FLOAT], rg16f: [gl.RG16F, gl.RG, gl.HALF_FLOAT],
  r32f: [gl.R32F, gl.RED, gl.FLOAT], r16f: [gl.R16F, gl.RED, gl.HALF_FLOAT], rgba8: [gl.RGBA8, gl.RGBA, gl.UNSIGNED_BYTE],
  depth: [gl.DEPTH_COMPONENT24, gl.DEPTH_COMPONENT, gl.UNSIGNED_INT]
};
function texture(w, h, format, {filter = 'linear', wrapS = 'clamp', wrapT = wrapS, data = null, compare = false} = {}) {
  const t = gl.createTexture(), [inner, outer, type] = FORMATS[format], W = {clamp: gl.CLAMP_TO_EDGE, repeat: gl.REPEAT};
  gl.activeTexture(gl.TEXTURE15);
  gl.bindTexture(gl.TEXTURE_2D, t);
  gl.texImage2D(gl.TEXTURE_2D, 0, inner, w, h, 0, outer, type, data);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, {nearest: gl.NEAREST, linear: gl.LINEAR, mipmap: gl.LINEAR_MIPMAP_LINEAR}[filter]);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, filter === 'nearest' ? gl.NEAREST : gl.LINEAR);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_S, W[wrapS]);
  gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_WRAP_T, W[wrapT]);
  if (compare) gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_COMPARE_MODE, gl.COMPARE_REF_TO_TEXTURE);
  if (filter === 'mipmap' && ANISO) gl.texParameterf(gl.TEXTURE_2D, ANISO.TEXTURE_MAX_ANISOTROPY_EXT, 8);
  return t;
}
function mipmap(t) {
  gl.activeTexture(gl.TEXTURE15);
  gl.bindTexture(gl.TEXTURE_2D, t);
  gl.generateMipmap(gl.TEXTURE_2D);
}
function target(w, h, colors, depth = null) {
  const f = gl.createFramebuffer();
  gl.bindFramebuffer(gl.FRAMEBUFFER, f);
  colors.forEach((t, i) => gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0 + i, gl.TEXTURE_2D, t, 0));
  gl.drawBuffers(colors.length ? colors.map((_, i) => gl.COLOR_ATTACHMENT0 + i) : [gl.NONE]);
  if (depth) gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.DEPTH_ATTACHMENT, gl.TEXTURE_2D, depth, 0);
  return {f, w, h, colors, depth};
}
function into(t) {
  gl.bindFramebuffer(gl.FRAMEBUFFER, t ? t.f : null);
  gl.viewport(0, 0, t ? t.w : canvas.width, t ? t.h : canvas.height);
}
function release(t) {
  for (const x of t.colors || []) gl.deleteTexture(x);
  if (t.depth) gl.deleteTexture(t.depth);
  gl.deleteFramebuffer(t.f);
}

// layout: number of floats of each attribute, in the order of their locations
function geometry(data, index, layout, mode = gl.TRIANGLES) {
  const buffers = [gl.createBuffer(), index ? gl.createBuffer() : null].filter(Boolean), vao = gl.createVertexArray(), stride = layout.reduce((a, c) => a + c, 0) * 4;
  gl.bindVertexArray(vao);
  gl.bindBuffer(gl.ARRAY_BUFFER, buffers[0]);
  gl.bufferData(gl.ARRAY_BUFFER, data instanceof Float32Array ? data : new Float32Array(data), gl.STATIC_DRAW);
  let o = 0;
  layout.forEach((n, i) => { gl.enableVertexAttribArray(i); gl.vertexAttribPointer(i, n, gl.FLOAT, false, stride, o); o += n * 4; });
  if (index) {
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, buffers[1]);
    gl.bufferData(gl.ELEMENT_ARRAY_BUFFER, index instanceof Uint32Array ? index : new Uint32Array(index), gl.STATIC_DRAW);
  }
  gl.bindVertexArray(null);
  return {vao, buffers, n: index ? index.length : data.length * 4 / stride, indexed: !!index, mode};
}
function discard(g) { if (!g) return; g.buffers.forEach(b => gl.deleteBuffer(b)); gl.deleteVertexArray(g.vao); }
// Many copies of a shape. data holds the values of each copy, size of them for every one.
function instanced(g, data, size, at) {
  const own = gl.createBuffer(); gl.bindVertexArray(g.vao); gl.bindBuffer(gl.ARRAY_BUFFER, own); gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
  for (let k = 0; k < size / 4; k++) { gl.enableVertexAttribArray(at + k); gl.vertexAttribPointer(at + k, 4, gl.FLOAT, false, size * 4, 16 * k); gl.vertexAttribDivisor(at + k, 1); }
  gl.bindVertexArray(null); return {...g, buffers: [...g.buffers, own], copies: data.length / size};
}
function draw(g) {
  gl.bindVertexArray(g.vao);
  if (g.copies !== undefined) { if (g.copies) gl.drawElementsInstanced(g.mode, g.n, gl.UNSIGNED_INT, 0, g.copies); } else if (g.indexed) gl.drawElements(g.mode, g.n, gl.UNSIGNED_INT, 0); else gl.drawArrays(g.mode, 0, g.n);
}
const NOTHING = gl.createVertexArray();
function fullscreen() { gl.bindVertexArray(NOTHING); gl.drawArrays(gl.TRIANGLES, 0, 3); }
// Disc of triangles around the camera, dense in the middle.
function disc(rings, segments, r0, r1) {
  const v = [0, 0], i = [], at = (k, s) => 1 + k * segments + (s + segments) % segments;
  for (let k = 0; k < rings; k++) {
    const r = r0 * Math.pow(r1 / r0, k / (rings - 1));
    for (let s = 0; s < segments; s++) { const a = 2 * Math.PI * (s + .5 * (k % 2)) / segments; v.push(r * Math.cos(a), r * Math.sin(a)); }
  }
  for (let s = 0; s < segments; s++) i.push(0, at(0, s + 1), at(0, s));
  for (let k = 0; k + 1 < rings; k++) for (let s = 0; s < segments; s++)
    i.push(at(k, s), at(k, s + 1), at(k + 1, s), at(k, s + 1), at(k + 1, s + 1), at(k + 1, s));
  return geometry(v, i, [2]);
}
