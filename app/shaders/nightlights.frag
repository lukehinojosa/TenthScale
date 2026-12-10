// Follows atmosphere.frag. Light reaching a surface besides the Sun's: the night sky, a bright neighbour such as the
// Moon, burning engines, and the windows of the city round the planting site.
#define MAX_FLAMES 4

uniform vec3 fillLight; // toward the neighbour lighting the night side, as long as its light is strong
uniform int flameCount;
uniform vec3 flamePosition[MAX_FLAMES];
uniform vec3 flameColor[MAX_FLAMES];
uniform float flameRange[MAX_FLAMES];
uniform sampler2D cityGlow; // how much window light falls on the ground round the city's site
uniform vec3 glowCentre;
uniform vec3 glowEast; // scaled so crossing the whole map is a step of 1
uniform vec3 glowSouth;
uniform float glowStrength; // 0 where there's no city to light

const vec3 NIGHT_SKY = vec3(0.018, 0.022, 0.034);
const vec3 MOONLIGHT = vec3(0.8, 0.88, 1.0);
const vec3 WINDOW_LIGHT = vec3(1.0, 0.72, 0.4);

vec3 otherLight(vec3 position, vec3 n)
{
    vec3 light = NIGHT_SKY + MOONLIGHT * max(dot(n, fillLight), 0.0);
    for (int i = 0; i < MAX_FLAMES; i++)
    {
        if (i >= flameCount)
        {
            break;
        }
        vec3 toFlame = flamePosition[i] - position;
        float distance = max(length(toFlame), 1e-3);
        float falloff = clamp(1.0 - distance / flameRange[i], 0.0, 1.0);
        light += flameColor[i] * falloff * falloff * max(dot(n, toFlame / distance), 0.0);
    }

    // Windows only shine once the Sun is down where the light falls
    vec2 spot = vec2(dot(position - glowCentre, glowEast), dot(position - glowCentre, glowSouth)) + 0.5;
    if (glowStrength > 0.0 && spot.x > 0.0 && spot.y > 0.0 && spot.x < 1.0 && spot.y < 1.0)
    {
        float night = 1.0 - smoothstep(-0.12, 0.08, dot(normalize(position - planetCentre), sunDirection));
        light += WINDOW_LIGHT * texture(cityGlow, spot).r * glowStrength * night;
    }
    return light;
}
