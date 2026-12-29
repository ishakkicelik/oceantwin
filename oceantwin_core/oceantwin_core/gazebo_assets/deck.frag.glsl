#define FRAGMENT
vulkan_layout( location = 0 ) in block { vec3 world; vec3 at; vec3 flow; } inPs;
vulkan_layout( location = 0 ) out vec4 fragColour;
uniform vec3 camera_position; uniform float uTime; uniform sampler2D uFoam;
//COMMON
//FOAM
// Water on deck: a thin clear layer that reflects the sky, with foam where it runs fast. The pattern moves with the water. Two
// pictures take turns, so that it never tears.
void main() {
  float h = inPs.at.z; if (h < .004) discard;
  vec3 world = inPs.world, V = camera_position - world; float dist = length(V); V /= dist; float px = max(length(fwidth(inPs.at.xy)), 1e-4), speed = length(inPs.flow.xy);
  vec3 n = normalize(cross(dFdx(world), dFdy(world))); if (n.z < 0.) n = -n;
  float amount = clamp(.85 * inPs.flow.z * (.55 + .9 * fbm(inPs.at.xy * .35)), 0., .85), rough = clamp(.06 + .09 * speed, 0., .42) * smoothstep(.0, .08, h) / (1. + 5. * px); vec2 net = vec2(0.), g = vec2(0.);
  for (int i = 0; i < 2; i++) { float a = uTime * .8 + .5 * float(i), f = fract(a), w = 1. - abs(2. * f - 1.); vec2 p = inPs.at.xy - inPs.flow.xy * (f - .5) * 1.25 + 5.3 * floor(a);
    net += w * foamNet(p * 1.6, amount, px * 1.6); float e = .07, b = fbm(p * 2.6); g += w * vec2(fbm((p + vec2(e, 0.)) * 2.6) - b, fbm((p + vec2(0., e)) * 2.6) - b) / e; }
  n = normalize(n - vec3(g * rough, 0.)); float nv = max(dot(n, V), .02), R = .02 + .98 * pow(1. - nv, 5.); vec3 r = reflect(-V, n); r.z = abs(r.z); vec3 mirrored = env(r, 1.5 + 4. * rough), day = daylight();
  float bubbles = amount * smoothstep(.02, .3, h), path = h * (1. + 1. / max(nv, .3)); vec3 T = exp(-(ABSORB + .35 * SCATTER) * path - vec3(1.9, 1.3, 1.35) * bubbles * path);
  vec3 body = day * (vec3(.036, .085, .082) * .55 + vec3(.06) * bubbles) * (1. - T), white = (SUN_LIGHT * max(dot(n, SUN), .1) + SKY_LIGHT) / PI * (.52 + .30 * net.y);
  vec3 glitter = SUN_LIGHT * min(40. * pow(max(dot(r, SUN), 0.), 900.), 60.); float cover = clamp(net.x, 0., 1.), t = dot(T, vec3(.3, .4, .3)), alpha = 1. - (1. - R) * (1. - cover) * t;
  vec3 col = (R * mirrored + glitter * (1. - cover) + (1. - R) * mix(body, white, cover)) / max(alpha, .02);
  fragColour = vec4(display(throughAir(col, world, camera_position)), alpha * smoothstep(.004, .03, h));
}
