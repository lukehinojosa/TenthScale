in vec3 vertexPosition;
in vec2 vertexTexCoord;
in vec3 vertexNormal;

uniform mat4 mvp;
uniform mat4 matModel;

out vec2 fragTexCoord;
out vec3 fragNormal;
out vec3 fragPosition;
out vec3 fragLocal; // the mesh's own position: metres from the centre of a ground patch

void main()
{
    fragTexCoord = vertexTexCoord;
    fragPosition = vec3(matModel * vec4(vertexPosition, 1.0));
    fragNormal = mat3(matModel) * vertexNormal;
    fragLocal = vertexPosition;
    gl_Position = mvp * vec4(vertexPosition, 1.0);
}
