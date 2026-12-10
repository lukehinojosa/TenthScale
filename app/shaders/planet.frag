// Follows atmosphere.frag, whose air it sees the ground through, and noise.frag for the detail up close
in vec2 fragTexCoord;
in vec3 fragNormal;
in vec3 fragPosition;
in vec3 fragLocal;

uniform sampler2D texture0; // day
uniform sampler2D texture1; // night lights
uniform sampler2D texture2; // relief, with east in red and south in green
uniform sampler2D texture3; // clouds
uniform sampler2D texture4; // water
uniform vec3 cameraPosition;
uniform vec3 padPosition;
uniform vec3 localColor;
uniform vec3 pole; // the planet's north
uniform float detail; // 1 on the ground patch, whose own positions are metres from its middle
uniform vec3 patchOrigin; // the patch's middle on the body, wrapped to within one period
uniform vec3 patchEast;
uniform vec3 patchUp;
uniform vec3 patchSouth;
uniform float time;

out vec4 finalColor;

const float RELIEF = 2.5; // how strongly the relief map tilts the light
const float PERIOD = 96000.0; // metres, a whole number of every layer's cells
const vec3 DEEP_WATER = vec3(0.015, 0.06, 0.1);
const vec3 SKY = vec3(0.3, 0.5, 0.85);
const vec3 DRY_GRASS = vec3(0.42, 0.39, 0.24);
const vec3 DIRT = vec3(0.3, 0.25, 0.17);
const vec3 SAND = vec3(0.68, 0.62, 0.48);
const vec3 WET_SAND = vec3(0.5, 0.44, 0.33);
const vec3 SHALLOW_WATER = vec3(0.05, 0.2, 0.2);
const float SHORE = 0.5; // where the coast value turns from land to sea
const float BEACH = 0.45; // where the sand starts, inland of the shore
const float DRY_FROM = 700.0; // metres from the pad, inside which the coarse map's water is ignored
const float DRY_TO = 1400.0;
const float DRY_WOBBLE = 600.0; // how far the edge of that dry ground wanders

void main()
{
    vec3 up = normalize(fragNormal);
    vec3 toCamera = cameraPosition - fragPosition;
    float distance = length(toCamera);
    vec3 view = toCamera / distance;
    vec3 sun = sunDirection;

    vec3 day = texture(texture0, fragTexCoord).rgb;
    vec3 lights = texture(texture1, fragTexCoord).rgb;
    float cloud = texture(texture3, fragTexCoord).r;
    float water = texture(texture4, fragTexCoord).r;

    // Clouds painted on the ground look like snow from underneath, so they only show from high up
    cloud *= smoothstep(4000.0, 20000.0, world.z);

    // Mountains catch the light on the sides facing the sun
    vec3 east = cross(pole, up);
    east = dot(east, east) > 1e-8 ? normalize(east) : vec3(1.0, 0.0, 0.0);
    vec3 south = cross(east, up);
    vec2 tilt = (texture(texture2, fragTexCoord).rg * 2.0 - 1.0) * RELIEF;
    vec3 n = normalize(up + east * tilt.x + south * tilt.y);
    vec3 waterNormal = up;
    vec3 seaColor = DEEP_WATER;

    // The pad stands on dry land, whatever the coarse map says
    float fromPad = length(fragPosition - padPosition);
    float dry = smoothstep(DRY_FROM, DRY_TO, fromPad);

    // Up close the maps are a blur, so grass, dirt, a ragged coast, and waves are made up from where the point is
    float close = detail * (1.0 - smoothstep(8000.0, 40000.0, distance));
    if (detail > 0.5)
    {
        vec3 surface = patchOrigin + patchEast * fragLocal.x + patchUp * fragLocal.y + patchSouth * fragLocal.z;
        float footprint = max(length(fwidth(fragLocal)), 1e-3);
        dry = smoothstep(DRY_FROM, DRY_TO, fromPad + (layered(surface, 400.0, 3, footprint, PERIOD) - 0.5) * DRY_WOBBLE);
        float broad = layered(surface, 1500.0, 4, footprint, PERIOD);
        float fine = layered(surface, 30.0, 6, footprint, PERIOD);
        float tiny = layered(surface, 2.0, 3, footprint, PERIOD);
        vec3 grass = mix(localColor * 0.85, localColor * 1.1, smoothstep(0.25, 0.75, fine));
        grass = mix(grass, DRY_GRASS, smoothstep(0.5, 0.75, broad) * 0.5);
        grass = mix(grass, DIRT, smoothstep(0.62, 0.72, fine * 0.6 + broad * 0.4) * 0.4);
        grass *= 0.85 + 0.3 * tiny;
        day = mix(day, mix(grass, day, 0.25), close);
        n = normalize(mix(n, up, close));
        n = bumped(n, fragPosition, (fine * 0.8 + tiny * 0.1) * close);

        // Sharp edges between grass, sand, and sea, softened only by a pixel so they don't flicker
        float coast = (water + (layered(surface, 600.0, 5, footprint, PERIOD) - 0.5) * 0.7) * dry;
        float edge = max(fwidth(coast), 1e-4);
        float sea = smoothstep(SHORE - edge, SHORE + edge, coast);
        float sand = smoothstep(BEACH - edge, BEACH + edge, coast) * (1.0 - sea);
        vec3 beach = mix(SAND, WET_SAND, smoothstep(SHORE - 0.03, SHORE, coast)) * (0.9 + 0.2 * tiny);
        day = mix(day, beach, sand * close);
        n = normalize(mix(n, up, sand * close));
        seaColor = mix(SHALLOW_WATER, DEEP_WATER, smoothstep(SHORE, SHORE + 0.1, coast));
        water = mix(water, sea, close);
        vec3 drift = vec3(time * 1.3, 0.0, time * 0.7);
        float waves = layered(surface + drift, 12.0, 3, footprint, PERIOD) * 0.5 + layered(surface - drift * 0.6, 50.0, 2, footprint, PERIOD) * 1.5;
        waterNormal = bumped(up, fragPosition, waves * close);

        // Up close the buildings' windows carry a city's light, leaving only a faint glow on the streets
        lights = mix(lights, lights * 0.06 * (1.0 - sea), close);
    }

    water *= dry;

    // Sunlight reaching the ground, reddened by the air it came through
    vec3 offset = fragPosition - planetCentre;
    vec3 sunlight = sunThrough(offset, max(length(offset) - world.x, 1.0));
    float lit = smoothstep(-0.08, 0.2, dot(up, sun));
    vec3 color = day * (0.03 + 1.4 * max(dot(n, sun), 0.0) * sunlight + otherLight(fragPosition, n));

    // Water up close: dark below, mirroring the sky more at a glancing look, with the Sun glinting off the waves
    float facing = max(dot(waterNormal, view), 0.0);
    float mirror = 0.02 + 0.98 * pow(1.0 - facing, 5.0);
    vec3 sea = seaColor * (0.03 + 1.4 * max(dot(waterNormal, sun), 0.0) * sunlight + otherLight(fragPosition, waterNormal));
    sea = mix(sea, SKY * (0.05 + 0.9 * max(dot(up, sun), 0.0)) * sunlight, mirror);
    sea += sunlight * pow(max(dot(reflect(-sun, waterNormal), view), 0.0), 400.0) * 3.0;
    color = mix(color, sea, water * close);

    float glint = pow(max(dot(reflect(-sun, up), view), 0.0), 60.0) * water * (1.0 - cloud) * (1.0 - close);
    color += sunlight * glint * 0.5;
    color = mix(color, vec3(0.03) + 1.3 * max(dot(up, sun), 0.0) * sunlight, cloud);
    color += pow(lights, vec3(1.3)) * vec3(1.0, 0.85, 0.6) * (1.0 - lit) * (1.0 - cloud * 0.85) * 1.5;

    // The air between the eye and the ground dims it and lays the sky's colour over it
    vec3 camera = cameraPosition - planetCentre;
    vec2 span = airSpan(camera, -view, distance);
    vec3 light = vec3(0.0);
    vec3 through = vec3(1.0);
    if (span.y > 0.0)
    {
        scatter(camera - view * span.x, -view, span.y, light, through);
    }
    finalColor = vec4(color * through + (1.0 - exp(-light)), 1.0);
}
