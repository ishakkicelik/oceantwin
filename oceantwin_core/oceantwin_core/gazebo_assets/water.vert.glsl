vulkan_layout( OGRE_POSITION ) in vec4 vertex; // corner of a cube
vulkan_layout( OGRE_TEXCOORD0 ) in vec2 uv0;   // x: number of the layer
uniform mat4 viewproj_matrix; uniform vec3 camera_position; uniform float uTime;
out gl_PerVertex { vec4 gl_Position; };
vulkan_layout( location = 0 ) out block { vec3 at; float layer; float depth; } outVs;
//COMMON
//UNDER
void main() {
  outVs.at = vec3(1., 0., 0.); outVs.layer = uv0.x; outVs.depth = 0.; gl_Position = vec4(0., 0., -9., 1.); if (abs(vertex.x) > 2.) return;
  outVs.depth = depthOf(camera_position, uTime); if (outVs.depth <= 0.) return;
  outVs.at = vertex.xyz; gl_Position = viewproj_matrix * vec4(camera_position + vertex.xyz * 5., 1.);
}
