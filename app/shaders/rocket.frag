// Painted and bare metal rocket parts, lit like lit.frag and mirroring the sky and ground round them.
// The texture coordinate holds the finish and the way round the part, then the height up it; colour alpha is the share of that height.
#define MAX_POINT_LIGHTS 8
#define PLAIN 0
#define PAINT 1
#define BRUSHED 2
#define CAPSULE 3
#define ENGINE 4
#define ANODISED 5
#define CARBON 6
#define NOSE 7

in vec3 fragPosition;
in vec2 fragTexCoord;
in vec4 fragColor;
in vec3 fragNormal;

uniform vec3 viewPos;
uniform vec3 sunDirection;
uniform vec3 sunColor;
uniform vec3 ambientLight;
uniform int pointLightCount;
uniform vec3 pointLightPosition[MAX_POINT_LIGHTS];
uniform vec3 pointLightColor[MAX_POINT_LIGHTS];
uniform float pointLightRange[MAX_POINT_LIGHTS];

uniform vec3 upDirection;
uniform vec3 skyColor;
uniform vec3 groundColor;

out vec4 finalColor;

const float PI = 3.14159265;

float hash(vec2 p)
{
    return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

// A thin groove repeating every so often along a coordinate, softened to the pixel so it doesn't shimmer
float groove(float coordinate, float every, float width)
{
    float along = coordinate / every;
    float fromLine = abs(fract(along + 0.5) - 0.5) * every;
    float blur = fwidth(coordinate) * 1.5;
    return 1.0 - smoothstep(width, width + blur, fromLine);
}

// The sky and ground as a mirror would show them, bright at the horizon
vec3 surroundings(vec3 direction)
{
    float height = dot(direction, upDirection);
    vec3 horizon = skyColor * 1.25 + groundColor * 0.3;
    if (height > 0.0)
    {
        return mix(horizon, skyColor * 0.75, sqrt(height));
    }
    return mix(horizon, groundColor, smoothstep(0.0, 0.2, -height));
}

struct Surface
{
    vec3 albedo;
    float metal;
    float rough;
};

Surface finishOf(int finish, float around, float height, float share, vec3 base)
{
    Surface s = Surface(base, 0.0, 0.6);
    float turn = around * 2.0 * PI;
    float speckle = hash(vec2(floor(around * 400.0), floor(height * 60.0)));
    if (finish == PAINT)
    {
        // Gloss paint, faintly showing the weld seams and stiffening stringers underneath
        s.rough = 0.3;
        float lines = max(groove(around, 1.0 / 8.0, 0.0005) * 0.4, groove(height, 1.0, 0.003));
        s.albedo *= 1.0 - 0.1 * lines;
        s.rough += 0.15 * lines;
    }
    else if (finish == NOSE)
    {
        s.rough = 0.3;
        if (share > 0.88)
        {
            s.albedo = vec3(0.55, 0.56, 0.58);
            s.metal = 1.0;
            s.rough = 0.35;
        }
    }
    else if (finish == BRUSHED)
    {
        // Streaks run along the span; edges are worn shinier
        float streak = hash(vec2(floor(height * 900.0), 1.0));
        s.albedo *= 0.9 + 0.12 * streak;
        s.metal = 1.0;
        s.rough = 0.28 + 0.12 * streak;
    }
    else if (finish == CAPSULE)
    {
        // Corrugated metal shingles over a dark heat shield
        s.metal = 1.0;
        s.rough = 0.38 + 0.08 * speckle;
        float lines = max(groove(around, 1.0 / 24.0, 0.0008), groove(height, 0.14, 0.004));
        s.albedo *= 1.0 - 0.35 * lines;
        if (share < 0.07)
        {
            s.albedo = vec3(0.12, 0.08, 0.06);
            s.metal = 0.0;
            s.rough = 0.85;
        }
    }
    else if (finish == ENGINE)
    {
        // Close-set cooling tubes, darkened and tinted by heat toward the nozzle's lip
        s.metal = 1.0;
        s.rough = 0.42;
        float tube = 0.5 + 0.5 * cos(turn * 96.0);
        s.albedo *= 0.78 + 0.22 * tube;
        vec3 heat = mix(vec3(0.42, 0.3, 0.42), vec3(0.62, 0.42, 0.24), share * 2.0);
        s.albedo = mix(s.albedo, heat, (1.0 - smoothstep(0.0, 0.5, share)) * 0.7);
        s.rough += 0.2 * (1.0 - share);
    }
    else if (finish == ANODISED)
    {
        // A ring of bright bolts round the joint
        s.metal = 1.0;
        s.rough = 0.45;
        float bolt = length(vec2((fract(around * 24.0) - 0.5) * 0.16, share - 0.5)) < 0.12 ? 1.0 : 0.0;
        s.albedo = mix(s.albedo, vec3(0.8), bolt);
        s.rough = mix(s.rough, 0.25, bolt);
    }
    else if (finish == CARBON)
    {
        float weave = step(0.5, fract(around * 40.0 + floor(height * 40.0) * 0.5));
        s.albedo *= 0.85 + 0.3 * weave;
        s.rough = 0.4;
    }
    return s;
}

void main()
{
    int finish = int(floor(fragTexCoord.x + 0.001));
    float around = (fragTexCoord.x - float(finish)) / 0.98;
    Surface s = finishOf(finish, around, fragTexCoord.y, fragColor.a, fragColor.rgb);

    vec3 n = normalize(fragNormal);
    vec3 v = normalize(viewPos - fragPosition);
    if (dot(n, v) < 0.0)
    {
        n = -n;
    }
    float nv = max(dot(n, v), 0.001);
    vec3 f0 = mix(vec3(0.04), s.albedo, s.metal);
    vec3 diffuseColor = s.albedo * (1.0 - s.metal);
    float shine = 2.0 / max(s.rough * s.rough * s.rough * s.rough, 0.0005) - 2.0;

    vec3 light = vec3(0.0);
    vec3 shineLight = vec3(0.0);
    for (int i = -1; i < MAX_POINT_LIGHTS; i++)
    {
        vec3 l;
        vec3 color;
        if (i < 0)
        {
            l = normalize(sunDirection);
            color = sunColor;
        }
        else
        {
            if (i >= pointLightCount)
            {
                break;
            }
            vec3 toLight = pointLightPosition[i] - fragPosition;
            float distance = length(toLight);
            float falloff = clamp(1.0 - distance / pointLightRange[i], 0.0, 1.0);
            l = toLight / distance;
            color = pointLightColor[i] * falloff * falloff;
        }
        float nl = max(dot(n, l), 0.0);
        vec3 h = normalize(l + v);
        vec3 fresnel = f0 + (1.0 - f0) * pow(1.0 - max(dot(h, v), 0.0), 5.0);
        float spread = (shine + 8.0) / (8.0 * PI) * pow(max(dot(n, h), 0.0), shine);
        light += color * nl;
        shineLight += color * nl * fresnel * spread;
    }

    // Light from the sky above and the ground below, and their reflection, blurred the rougher the finish
    float upward = dot(n, upDirection) * 0.5 + 0.5;
    vec3 around3 = ambientLight * mix(0.45, 1.0, upward);
    vec3 r = reflect(-v, n);
    vec3 mirrored = mix(surroundings(r), mix(groundColor, skyColor, upward), s.rough * s.rough);
    vec3 grazing = f0 + (max(vec3(1.0 - s.rough), f0) - f0) * pow(1.0 - nv, 5.0);
    vec3 color = diffuseColor * (light + around3) + shineLight + mirrored * grazing * (1.0 - s.rough * 0.5);
    if (finish == PLAIN)
    {
        color = s.albedo * (light + around3);
    }
    finalColor = vec4(color, 1.0);
}
