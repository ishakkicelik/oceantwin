vulkan_layout( OGRE_POSITION ) in vec4 vertex;
uniform mat4 viewproj_matrix; uniform vec3 camera_position; uniform float uTime, uBelow; uniform float uCenter[2];
out gl_PerVertex { vec4 gl_Position; };
vulkan_layout( location = 0 ) out block { vec3 world; vec2 at; float height; float below; } outVs;
//COMMON
//UNDER
// The sea is drawn twice: uBelow 0 for cameras in air, 1 for cameras under water. The second one comes after the haze of the water.
void main() {
  outVs.world = vec3(0.); outVs.at = vec2(0.); outVs.height = 0.; outVs.below = uBelow; gl_Position = vec4(0., 0., -9., 1.); if ((depthOf(camera_position, uTime) > 0.) != (uBelow > .5)) return;
  vec2 p = vec2(uCenter[0], uCenter[1]) + vertex.xy; float cut = max(length(vertex.xy) * .031, .02);
  vec3 D; vec2 g; float B; waves(p, uTime, cut, D, g, B); D *= chart(p).g; returned(p, uTime, cut, D.z, g); kelvin(p, cut, D.z, g); float crest; D.z += bowWave(p, crest); D.xy *= away(p);
  outVs.at = p; outVs.world = vec3(p + D.xy, D.z); outVs.height = D.z; gl_Position = viewproj_matrix * vec4(outVs.world, 1.);
}
