// Follows noise.frag. A moon or a star: its map lit by the Sun from one side, or a star glowing by its own light.
// On a ground patch, craters and speckled dust are added up close.
in vec2 fragTexCoord;
in vec3 fragNormal;
in vec3 fragPosition;
in vec3 fragLocal;

uniform sampler2D texture0;
uniform vec3 sunDirection;
uniform vec3 fillLight; // toward the neighbour lighting the night side, as long as its light is strong
uniform float glow; // 1 for a star
uniform float detail; // 1 on a ground patch
uniform vec3 patchOrigin; // the patch's centre on the body, wrapped to within one period
uniform vec3 patchEast;
uniform vec3 patchUp;
uniform vec3 patchSouth;

out vec4 finalColor;

const float PERIOD = 8192.0; // metres, a whole number of every layer's cells
const float LIGHT = 1.7;
const float GROUND_LIGHT = 0.9; // the ground is seen far closer than the map, so it's kept from washing out
const float NIGHT_SKY = 0.02; // starlight, all that reaches the night side of a body with no neighbour to light it

void main()
{
    vec3 color = texture(texture0, fragTexCoord).rgb;
    vec3 n = normalize(fragNormal);
    float strength = LIGHT;
    if (detail > 0.5)
    {
        vec3 surface = patchOrigin + patchEast * fragLocal.x + patchUp * fragLocal.y + patchSouth * fragLocal.z;
        float footprint = max(length(fwidth(fragLocal)), 1e-3);
        float height = 0.0;
        float size = 1024.0;
        for (int i = 0; i < 5; i++)
        {
            height += craterLayer(surface / size, PERIOD / size) * size * 0.4 * keepLayer(size, footprint);
            size *= 0.25;
        }
        height += (layered(surface, 16.0, 6, footprint, PERIOD) - 0.5) * 0.6;
        n = bumped(n, fragPosition, height);
        color *= 0.75 + 0.5 * layered(surface + 100.0, 64.0, 7, footprint, PERIOD);
        strength = GROUND_LIGHT;
    }
    float light = max(dot(n, sunDirection), 0.0) + max(dot(n, fillLight), 0.0);
    finalColor = vec4(color * mix(0.02 + NIGHT_SKY + strength * light, 1.0, glow), 1.0);
}
