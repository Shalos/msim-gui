#version 450

// One triangle that covers the whole target: vertices 0, 1, 2 at (-1, -1), (3, -1), (-1, 3) in clip space.
// No vertex buffer; draw three vertices.
void main()
{
    vec2 corner = vec2(float((gl_VertexIndex << 1) & 2), float(gl_VertexIndex & 2));
    gl_Position = vec4(corner * 2.0 - 1.0, 0.0, 1.0);
}
