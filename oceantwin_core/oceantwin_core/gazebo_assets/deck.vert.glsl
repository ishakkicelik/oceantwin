vulkan_layout( OGRE_POSITION ) in vec4 vertex; // point of the deck in the axes of the ship: forward, port, up
vulkan_layout( OGRE_TEXCOORD0 ) in vec2 uv0;   // x: number of the point
uniform mat4 world_matrix; uniform mat4 worldviewproj_matrix;
uniform vec4 uDeck[DECK_POINTS]; // depth of the water, its speed forward and to port, foam
out gl_PerVertex { vec4 gl_Position; };
vulkan_layout( location = 0 ) out block { vec3 world; vec3 at; vec3 flow; } outVs;
// Water on deck. Depth and speed come from oceantwin_core/deck.py, only the foam is made for the picture.
void main() {
  vec4 d = uDeck[int(uv0.x + .5)], p = vec4(vertex.xyz + vec3(0., 0., max(d.x, 0.) + .005), 1.);
  outVs.world = (world_matrix * p).xyz; outVs.at = vec3(vertex.xy, d.x); outVs.flow = d.yzw; gl_Position = worldviewproj_matrix * p;
}
