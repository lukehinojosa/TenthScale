// Follows nightlights.frag: walls lit like the ground and seen through the same air, with windows that glow at night
in vec3 fragPosition;
in vec3 fragNormal;
in vec3 fragMetres;
in vec3 fragFacing;
in vec3 fragSize;
in float fragLook;

uniform vec3 cameraPosition;

out vec4 finalColor;

const float STOREY = 3.6;
const float BAY = 3.2;
const float PANES = 0.36; // of a wall, the share that's window
const vec3 GLASS = vec3(0.07, 0.09, 0.12);
const vec3 SKY_IN_GLASS = vec3(0.25, 0.33, 0.45);
const vec3 WARM = vec3(1.0, 0.72, 0.36);
const vec3 PALE = vec3(1.0, 0.88, 0.6);

float hash(vec3 p)
{
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.x + p.y) * p.z);
}

vec3 wallColor(float look)
{
    vec3 concrete = mix(vec3(0.6, 0.6, 0.58), vec3(0.74, 0.68, 0.56), fract(look * 3.7));
    vec3 brick = vec3(0.52, 0.34, 0.27);
    return mix(concrete, brick, step(0.78, fract(look * 5.3))) * (0.8 + 0.3 * fract(look * 11.1));
}

void main()
{
    vec3 n = normalize(fragNormal);
    vec3 toCamera = cameraPosition - fragPosition;
    float distance = length(toCamera);
    vec3 view = toCamera / distance;

    vec3 albedo = wallColor(fragLook);
    float window = 0.0;
    float glow = 0.0;
    vec3 light = WARM;
    if (fragFacing.y > 0.5)
    {
        albedo *= 0.6; // flat roofs, tarred dark
    }
    else
    {
        // Rows of storeys and columns of bays, centred along the wall, with a parapet left blank at the top
        bool side = abs(fragFacing.x) > 0.5;
        float wide = side ? fragSize.z : fragSize.x;
        float across = (side ? fragMetres.z : fragMetres.x) + wide * 0.5;
        float bays = max(floor((wide - 1.0) / BAY), 1.0);
        float storeys = max(floor((fragSize.y - 0.8) / STOREY), 1.0);
        vec2 grid = vec2((across - (wide - bays * BAY) * 0.5) / BAY, fragMetres.y / STOREY);
        vec2 cell = floor(grid);
        vec2 inCell = fract(grid);
        float inside = step(0.0, grid.x) * step(grid.x, bays) * step(0.0, grid.y) * step(grid.y, storeys);
        vec2 blurred = max(fwidth(grid), vec2(1e-4));
        vec2 open = smoothstep(vec2(0.2, 0.3) - blurred, vec2(0.2, 0.3) + blurred, inCell);
        open *= 1.0 - smoothstep(vec2(0.8, 0.85) - blurred, vec2(0.8, 0.85) + blurred, inCell);
        float pane = open.x * open.y * inside;

        // Each building has its own share of windows lit, and each lit window its own warmth
        float face = dot(fragFacing, vec3(1.0, 2.0, 3.0)) + fragLook * 97.0;
        float share = 0.2 + 0.45 * fract(fragLook * 7.31);
        float lit = step(hash(vec3(cell, face)), share);
        light = mix(WARM, PALE, hash(vec3(cell, face + 5.0)));

        // Far off the windows shrink below a pixel, so they blur into an even share rather than shimmer
        float far = smoothstep(0.3, 0.7, max(blurred.x, blurred.y));
        window = mix(pane, PANES * inside, far);
        glow = mix(pane * lit, PANES * inside * share, far);
        light = mix(light, mix(WARM, PALE, 0.5), far);
    }

    vec3 offset = fragPosition - planetCentre;
    vec3 up = normalize(offset);
    vec3 sunlight = sunThrough(offset, max(length(offset) - world.x, 1.0));
    float daylight = smoothstep(-0.1, 0.2, dot(up, sunDirection));
    float night = 1.0 - smoothstep(-0.12, 0.08, dot(up, sunDirection));
    vec3 surface = mix(albedo, GLASS, window);
    vec3 color = surface * (0.04 + 0.08 * daylight + 1.3 * max(dot(n, sunDirection), 0.0) * sunlight + otherLight(fragPosition, n));
    color += window * SKY_IN_GLASS * 0.25 * daylight * sunlight * (0.3 + 0.7 * pow(1.0 - max(dot(n, view), 0.0), 3.0));
    color += glow * light * night * 1.8;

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
