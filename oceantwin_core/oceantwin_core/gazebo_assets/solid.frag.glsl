#define FRAGMENT
vulkan_layout( location = 0 ) in block { vec3 world; vec3 normal; vec2 uv; float depth; } inPs;
vulkan_layout( location = 0 ) out vec4 fragColour;
uniform vec3 camera_position; uniform float uTime; uniform vec4 uColor, uFinish; // finish: metal, roughness, own light, layer of the picture
#ifdef PICTURE
uniform sampler2DArray uPicture;
#endif
//COMMON
//UNDER
void main() {
  vec3 p = inPs.world, V = camera_position - p, n = inPs.normal, T; float s = length(V), z = inPs.depth + camera_position.z - p.z; V /= s; bool glass = uColor.a < .5; if (glass && s < .3) discard; if (dot(n, n) < .01) n = cross(dFdx(p), dFdy(p)); n = normalize(n);
  vec3 base = glass ? vec3(.012) : uColor.rgb; // glass looks dark from outside, a camera behind it sees through it
#ifdef PICTURE
  base *= texture(uPicture, vec3(inPs.uv, uFinish.w)).rgb;
#endif
  vec3 glow = haze(camera_position, -V, s, inPs.depth, T), c = wetSurface(p, n, V, z, s * .0012, base, uFinish.x, glass ? .12 : uFinish.y) + base * uFinish.z * daylight() * .3;
  fragColour = vec4(shown(c * T + glow, lens(inPs.depth, camera_position)), 1.);
}
