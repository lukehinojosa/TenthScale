// Each building shares one box and brings its own placing, whose unused corner carries its look
in vec3 vertexPosition;
in vec3 vertexNormal;
in mat4 instanceTransform;

uniform mat4 mvp;
uniform mat4 matModel;

out vec3 fragPosition;
out vec3 fragNormal;
out vec3 fragMetres; // across, up, and through the building from the middle of its base
out vec3 fragFacing; // which way the face points, in the building's own axes
out vec3 fragSize;
out float fragLook;

const float FOOT = 3.0; // metres the walls carry on below the ground

void main()
{
    mat4 placed = instanceTransform;
    fragLook = placed[0][3];
    placed[0][3] = 0.0;
    vec3 size = vec3(length(placed[0].xyz), length(placed[1].xyz), length(placed[2].xyz));
    float above = max(vertexPosition.y, 0.0);
    float sink = min(vertexPosition.y, 0.0) * FOOT;
    vec4 local = placed * vec4(vertexPosition.x, above, vertexPosition.z, 1.0);
    local.xyz += placed[1].xyz / size.y * sink;
    fragMetres = vec3(vertexPosition.x * size.x, above * size.y + sink, vertexPosition.z * size.z);
    fragFacing = vertexNormal;
    fragSize = size;
    fragPosition = vec3(matModel * local);
    mat3 turn = mat3(matModel) * mat3(placed);
    fragNormal = transpose(inverse(turn)) * vertexNormal;
    gl_Position = mvp * local;
}
