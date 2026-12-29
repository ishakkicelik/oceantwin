vulkan_layout( OGRE_POSITION ) in vec4 vertex; vulkan_layout( OGRE_NORMAL ) in vec3 normal; vulkan_layout( OGRE_TEXCOORD0 ) in vec2 uv0;
uniform mat4 world_matrix, viewproj_matrix; uniform vec3 camera_position; uniform float uTime;
out gl_PerVertex { vec4 gl_Position; };
vulkan_layout( location = 0 ) out block { vec3 world; vec3 normal; vec2 uv; float depth; } outVs;
//COMMON
//UNDER
// A second copy of everything solid for cameras under water. It lies .02 % closer to the camera than the one that Gazebo draws.
void main() {
  outVs.world = vec3(0.); outVs.normal = vec3(0.); outVs.uv = vec2(0.); outVs.depth = 0.; gl_Position = vec4(0., 0., -9., 1.); if (camera_position.z > 20.) return;
  outVs.depth = depthOf(camera_position, uTime); if (outVs.depth <= 0.) return;
  outVs.world = (world_matrix * vec4(vertex.xyz, 1.)).xyz; outVs.normal = mat3(world_matrix) * normal; outVs.uv = uv0; gl_Position = viewproj_matrix * vec4(camera_position + (outVs.world - camera_position) * .9998, 1.);
}
