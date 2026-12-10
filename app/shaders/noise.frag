// Put ahead of the planet and globe shaders: noise for ground detail finer than their maps, worked out from where
// each point is on the body so it holds still as the camera moves. Lattices repeat every period cells.
float hash13(vec3 p)
{
    p = fract(p * 0.1031);
    p += dot(p, p.zyx + 31.32);
    return fract((p.x + p.y) * p.z);
}

vec3 hash33(vec3 p)
{
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.xxy + p.yxx) * p.zyx);
}

float latticeHash(vec3 cell, float period)
{
    return hash13(mod(cell, period));
}

// Smooth noise between 0 and 1, one hill or hollow per cell
float valueNoise(vec3 p, float period)
{
    vec3 cell = floor(p);
    vec3 f = p - cell;
    vec3 u = f * f * (3.0 - 2.0 * f);
    float a = latticeHash(cell, period);
    float b = latticeHash(cell + vec3(1.0, 0.0, 0.0), period);
    float c = latticeHash(cell + vec3(0.0, 1.0, 0.0), period);
    float d = latticeHash(cell + vec3(1.0, 1.0, 0.0), period);
    float e = latticeHash(cell + vec3(0.0, 0.0, 1.0), period);
    float g = latticeHash(cell + vec3(1.0, 0.0, 1.0), period);
    float h = latticeHash(cell + vec3(0.0, 1.0, 1.0), period);
    float k = latticeHash(cell + vec3(1.0, 1.0, 1.0), period);
    return mix(mix(mix(a, b, u.x), mix(c, d, u.x), u.y), mix(mix(e, g, u.x), mix(h, k, u.x), u.y), u.z);
}

// How much of a layer this size to keep: none once it's too fine for one pixel, which would only shimmer
float keepLayer(float size, float footprint)
{
    return smoothstep(1.0, 2.0, size / (footprint * 2.0));
}

// Layers of noise from largest down, each half the size and half as strong; footprint is a pixel's width in metres
float layered(vec3 p, float largest, int layers, float footprint, float period)
{
    float total = 0.0;
    float weights = 0.0;
    float weight = 1.0;
    float size = largest;
    for (int i = 0; i < layers; i++)
    {
        total += mix(0.5, valueNoise(p / size, period / size), keepLayer(size, footprint)) * weight;
        weights += weight;
        weight *= 0.55;
        size *= 0.5;
    }
    return total / weights;
}

// Bowls with raised rims, some cells holding one: the height in cells, 0 on flat ground
float craterLayer(vec3 p, float period)
{
    vec3 cell = floor(p);
    vec3 f = p - cell;
    float height = 0.0;
    for (int x = -1; x <= 1; x++)
    {
        for (int y = -1; y <= 1; y++)
        {
            for (int z = -1; z <= 1; z++)
            {
                vec3 near = cell + vec3(float(x), float(y), float(z));
                vec3 pick = hash33(mod(near, period));
                if (hash13(mod(near, period) + 17.0) > 0.45)
                {
                    continue;
                }
                float radius = 0.15 + 0.35 * pick.z * pick.z;
                float d = length(near + pick - p) / radius;
                if (d < 1.5)
                {
                    float bowl = d < 1.0 ? d * d - 1.0 : 0.0;
                    float rim = exp(-(d - 1.0) * (d - 1.0) * 30.0) * 0.25;
                    height += (bowl * 0.5 + rim) * radius;
                }
            }
        }
    }
    return height;
}

// A surface normal tilted by a height field, from how the height and position change across neighbouring pixels
vec3 bumped(vec3 normal, vec3 position, float height)
{
    vec3 dx = dFdx(position);
    vec3 dy = dFdy(position);
    vec3 r1 = cross(dy, normal);
    vec3 r2 = cross(normal, dx);
    float det = dot(dx, r1);
    vec3 slope = sign(det) * (dFdx(height) * r1 + dFdy(height) * r2);
    return normalize(abs(det) * normal - slope);
}
