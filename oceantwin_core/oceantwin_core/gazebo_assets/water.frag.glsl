#define FRAGMENT
vulkan_layout( location = 0 ) in block { vec3 at; float layer; float depth; } inPs;
vulkan_layout( location = 0 ) out vec4 fragColour;
uniform mat4 viewproj_matrix; uniform vec3 camera_position; uniform float uTime; uniform int uStep;
//COMMON
//UNDER
// The water in front of the things that Gazebo draws with materials of its own and that have no copy with solid.frag.glsl. Along
// a line of sight with the direction d light is lost with the coefficient c, and the daylight changes with exp(K d.z s). What is
// left of an object at the distance s is T = exp(-(c - K d.z) s), and the water adds its own light G (1 - T), G: endless water.
// The distance is only known to the depth buffer. So LAYERS surfaces around the camera write their T into the fourth channel of
// the picture, and the depth test keeps the last one in front of the object. This runs once for red, green and blue.
// Step 0: daylight at the depth of the camera, 1 to 3: layers of one color, 4 to 6: the color is mixed, 7: water without an object.
void main() {
  vec3 d = normalize(inPs.at), K = attenuation(); vec3 open = lens(inPs.depth, camera_position); gl_FragDepth = gl_FragCoord.z;
  if (uStep == 0) { fragColour = vec4(.5 * open * blend(lightAt(inPs.depth) / daylight()), 1.); return; } // the plugin adds it twice
  if (uStep > 3 && uStep < 7) { fragColour = vec4(shown(waterGlow(d, inPs.depth), open), 1.); return; }
  vec3 T3, loss = max(PATH - K * d.z, .2 * ABSORB); float T = 0., s = 1e7;
  if (uStep < 4) { T = 1. - (inPs.layer + grain()) / float(LAYERS); s = -log(max(T, 1e-5)) / loss[uStep - 1]; }
  vec4 q = viewproj_matrix * vec4(camera_position + d * s, 1.), e = viewproj_matrix * vec4(camera_position + inPs.at * 5., 1.);
  float z = q.z / q.w, here = e.z / e.w; // the range of the depth buffer is -1 to 1 or 0 to 1
  gl_FragDepth = clamp(abs(gl_FragCoord.z - here) < abs(gl_FragCoord.z - .5 * here - .5) ? z : .5 * z + .5, 0., 1.);
  fragColour = uStep == 7 ? vec4(shown(haze(camera_position, d, 400., inPs.depth, T3), open), 1.) : vec4(0., 0., 0., inPs.layer > float(LAYERS) - 1.5 ? 0. : max(T - .5 / float(LAYERS), 0.));
}
