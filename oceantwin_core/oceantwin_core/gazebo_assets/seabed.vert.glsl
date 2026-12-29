vulkan_layout( OGRE_POSITION ) in vec4 vertex;
uniform mat4 viewproj_matrix; uniform vec3 camera_position; uniform float uTime;
out gl_PerVertex { vec4 gl_Position; };
vulkan_layout( location = 0 ) out block { vec3 world; float depth; } outVs;
//COMMON
//UNDER
void main() {
  outVs.world = vec3(0.); outVs.depth = 0.; gl_Position = vec4(0., 0., -9., 1.); if (camera_position.z > 20.) return;
  outVs.depth = depthOf(camera_position, uTime); if (outVs.depth <= 0.) return;
  vec2 p = camera_position.xy + vertex.xy; outVs.world = vec3(p, chart(p).r); gl_Position = viewproj_matrix * vec4(outVs.world, 1.);
}
