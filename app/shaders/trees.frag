// Follows nightlights.frag: trees lit by the same reddened sunlight as the ground and seen through the same air
in vec3 fragPosition;
in vec3 fragNormal;
in vec3 fragColor;

uniform vec3 cameraPosition;

out vec4 finalColor;

void main()
{
    vec3 n = normalize(fragNormal);
    vec3 toCamera = cameraPosition - fragPosition;
    float distance = length(toCamera);
    vec3 view = toCamera / distance;

    // Leaves let some light round to their shaded side, so it isn't lit as flatly as a hard surface
    vec3 offset = fragPosition - planetCentre;
    vec3 sunlight = sunThrough(offset, max(length(offset) - world.x, 1.0));
    float facing = dot(n, sunDirection);
    float light = max(facing, 0.0) * 0.75 + (facing * 0.5 + 0.5) * 0.25;
    float daylight = smoothstep(-0.1, 0.2, dot(normalize(offset), sunDirection));
    vec3 color = fragColor * (0.04 + 0.06 * daylight + 1.3 * light * sunlight + otherLight(fragPosition, n));

    vec3 camera = cameraPosition - planetCentre;
    vec2 span = airSpan(camera, -view, distance);
    vec3 scattered = vec3(0.0);
    vec3 through = vec3(1.0);
    if (span.y > 0.0)
    {
        scatter(camera - view * span.x, -view, span.y, scattered, through);
    }
    finalColor = vec4(color * through + (1.0 - exp(-scattered)), 1.0);
}
