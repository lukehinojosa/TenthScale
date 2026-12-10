// Each tree shares its kind's shape and brings its own placing, whose unused corner carries how light its leaves are
in vec3 vertexPosition;
in vec3 vertexNormal;
in vec4 vertexColor; // alpha marks the leaves
in mat4 instanceTransform;

uniform mat4 mvp;
uniform mat4 matModel;

out vec3 fragPosition;
out vec3 fragNormal;
out vec3 fragColor;

void main()
{
    mat4 placed = instanceTransform;
    float shade = placed[0][3];
    placed[0][3] = 0.0;
    vec4 local = placed * vec4(vertexPosition, 1.0);
    fragPosition = vec3(matModel * local);
    mat3 turn = mat3(matModel) * mat3(placed);
    fragNormal = transpose(inverse(turn)) * vertexNormal;
    fragColor = vertexColor.rgb * mix(1.0, shade, vertexColor.a);
    gl_Position = mvp * local;
}
