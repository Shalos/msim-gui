#version 450

// The triangle of fullscreen.vert at the far plane (depth 1): a pass that tests depth "less or equal" draws where
// nothing nearer was drawn.
void main()
{
    vec2 corner = vec2(float((gl_VertexIndex << 1) & 2), float(gl_VertexIndex & 2));
    gl_Position = vec4(corner * 2.0 - 1.0, 1.0, 1.0);
}
