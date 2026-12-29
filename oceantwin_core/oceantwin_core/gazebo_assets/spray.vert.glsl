vulkan_layout( OGRE_POSITION ) in vec4 vertex; // number of the cloud of drops, number of the corner
uniform mat4 viewproj_matrix; uniform vec3 camera_position; uniform float uTime;
out gl_PerVertex { vec4 gl_Position; };
vulkan_layout( location = 0 ) out block { vec3 at; float white; } outVs;
//COMMON
uniform vec4 uSplash[8 * SHIPS]; // speed at which the water rose along the stem, every 0.1 s, the newest first
float rnd(float a, float b) { return fract(sin(a * 12.9898 + b * 78.233) * 43758.5453); }
// Water that a bow throws up. The speed of the drops comes from the theory of Wagner for the jet of a wedge that enters the
// water, 2 dc/dt = pi w / tan(deadrise), with the speed w that the simulator found at the stem. The part that becomes drops
// and their size are chosen for the picture. A drop knows only its number, so nothing has to be stored.
void main() {
  gl_Position = vec4(0., 0., -9., 1.); outVs.at = vec3(0.); outVs.white = 0.; if (vertex.z != 0.) return;
  float id = vertex.x; int s = int(id) / CLOUDS, m = 8 * s; float L = uShip[m + 4], b = uShip[m + 5]; vec4 way = uHull[4 * s + 3]; if (L <= 0.) return;
  float life = clamp(.55 + .22 * sqrt(L), .7, 3.4) * (.7 + .6 * rnd(id, 1.)), turn = uTime / life + rnd(id, 2.), round_ = floor(turn), age = (turn - round_) * life, now = id + 131. * mod(round_, 97.);
  float past = min(age * 10., 30.9); int j = int(past); float w = mix(uSplash[8 * s + j / 4][j % 4], uSplash[8 * s + (j + 1) / 4][(j + 1) % 4], past - float(j));
  float wide = min(b, 1.); // a narrow hull such as that of a small catamaran throws up less water, and not so high (chosen)
  if (rnd(now, 3.) > wide * smoothstep(.25, 1.7, w)) return;
  float X = 1. - .5 * rnd(now, 4.) * rnd(now, 5.), side = rnd(now, 6.) < .5 ? -1. : 1., y = side * .5 * b * (1. - pow(max(2. * X - 1., 0.), 2.)) + (rnd(now, 7.) < .5 ? -1. : 1.) * uShip[m + 7];
  vec2 f = vec2(cos(uShip[m + 2]), sin(uShip[m + 2])), l = vec2(-f.y, f.x), p = vec2(uShip[m], uShip[m + 1]) + f * (.5 * L * X) + l * y - way.xy * age;
  float jet = min(3.1416 * w / .364, 24.) * (.12 + .38 * rnd(now, 8.)) * sqrt(wide), up = radians(mix(38., 78., rnd(now, 9.))), slow = .5 + .12 * sqrt(L);
  vec2 go = l * side * jet * cos(up) + f * jet * .3 * (rnd(now, 10.) - .2) + .45 * way.xy; float h = jet * sin(up) * age - 4.9 * age * age;
  vec3 D; vec2 g; float B; waves(p, uTime - age, .3, D, g, B); D *= chart(p).g; if (h < -.05 * sqrt(L)) return;
  p += go * slow * (1. - exp(-age / slow)); float size = .034 * pow(L, .72) * sqrt(wide) * (.6 + .9 * rnd(now, 11.)) * (1. + 1.6 * age / life);
  vec3 o = vec3(p, D.z + h), e = normalize(camera_position - o), right = normalize(cross(vec3(0., 0., 1.), e)), top = cross(e, right); int c = int(vertex.y); vec2 q = vec2(c == 1 || c == 2 ? 1. : -1., c > 1 ? 1. : -1.);
  outVs.at = vec3(q, now); outVs.white = smoothstep(0., .06, age) * pow(1. - age / life, .8); gl_Position = viewproj_matrix * vec4(o + (right * q.x + top * q.y) * size, 1.);
}
