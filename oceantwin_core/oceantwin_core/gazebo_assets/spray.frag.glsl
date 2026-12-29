#define FRAGMENT
vulkan_layout( location = 0 ) in block { vec3 at; float white; } inPs;
vulkan_layout( location = 0 ) out vec4 fragColour;
//COMMON
void main() {
  float d = length(inPs.at.xy); if (d > 1. || inPs.white < .01) discard;
  vec2 q = inPs.at.xy * 2.3 + vec2(mod(inPs.at.z, 61.) * 3.1, mod(inPs.at.z, 47.) * 1.7); float cloud = fbm(q), drops = smoothstep(.62, .78, noise(q * 5.3)) * smoothstep(.3, .5, cloud);
  float a = inPs.white * (1. - smoothstep(.35, 1., d)) * clamp(1.5 * smoothstep(.34, .72, cloud) * .55 + .8 * drops, 0., 1.); if (a < .01) discard;
  fragColour = vec4(display((SUN_LIGHT * .42 + SKY_LIGHT) / PI * .78), a);
}
