#include "flight/Scatter.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace tenth::scatter
{
    namespace
    {
        /*
        // Author(s): Luke Hinojosa
        // Purpose: Mixes bits of a hash
        // Luke Hinojosa: all of it
        */
        std::uint32_t mix(std::uint32_t h)
        {
            h ^= h >> 16;
            h *= 0x7feb352dU;
            h ^= h >> 15;
            h *= 0x846ca68bU;
            h ^= h >> 16;
            return h;
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Repeatable random number from whole numbers
    // Luke Hinojosa: all of it
    */
    double random01(int a, int b, int c, std::uint32_t salt)
    {
        std::uint32_t h = mix((std::uint32_t)a * 0x9e3779b1U ^ salt);
        h = mix(h ^ (std::uint32_t)b * 0x85ebca77U);
        h = mix(h ^ (std::uint32_t)c * 0xc2b2ae3dU);
        return (h & 0xffffff) / (double)0x1000000;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Smooth step between two edges
    // Luke Hinojosa: all of it
    */
    double smoothstep(double edge0, double edge1, double x)
    {
        const double t = std::clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0);
        return t * t * (3.0 - 2.0 * t);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Smooth noise at a point
    // Luke Hinojosa: all of it
    */
    double valueNoise(const Vec3d& p, std::uint32_t salt)
    {
        const Vec3d cell = { std::floor(p.x), std::floor(p.y), std::floor(p.z) };
        const int x = (int)cell.x;
        const int y = (int)cell.y;
        const int z = (int)cell.z;
        const double u = smoothstep(0.0, 1.0, p.x - cell.x);
        const double v = smoothstep(0.0, 1.0, p.y - cell.y);
        const double w = smoothstep(0.0, 1.0, p.z - cell.z);
        const auto lerp = [](double a, double b, double t)
        {
            return a + (b - a) * t;
        };
        const auto at = [&](int dx, int dy, int dz)
        {
            return random01(x + dx, y + dy, z + dz, salt);
        };
        const double bottom = lerp(lerp(at(0, 0, 0), at(1, 0, 0), u), lerp(at(0, 1, 0), at(1, 1, 0), u), v);
        const double top = lerp(lerp(at(0, 0, 1), at(1, 0, 1), u), lerp(at(0, 1, 1), at(1, 1, 1), u), v);
        return lerp(bottom, top, w);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Visits spots round a site
    // Luke Hinojosa: all of it
    */
    void forEachSpot(const SurfaceFrame& site, double radius, double spacing, double jitter, double reach, double clear,
                     const std::function<void(const Spot&)>& visit)
    {
        const Vec3d middle = site.origin.normalized();
        const double siteLatitude = std::asin(std::clamp(middle.y, -1.0, 1.0));
        const double siteLongitude = std::atan2(-middle.z, middle.x);
        const double rowAngle = spacing / radius;
        const double span = reach / radius;
        const int firstRow = (int)std::floor((siteLatitude - span) / rowAngle);
        const int lastRow = (int)std::ceil((siteLatitude + span) / rowAngle);
        for (int row = firstRow; row <= lastRow; row++)
        {
            const double rowLatitude = (row + 0.5) * rowAngle;
            if (std::abs(rowLatitude) >= 0.5 * std::numbers::pi)
            {
                continue;
            }
            const double across = std::cos(rowLatitude);
            const int cells = std::max(1, (int)std::floor(2.0 * std::numbers::pi * radius * across / spacing));
            const double cellAngle = 2.0 * std::numbers::pi / cells;
            const double spanAcross = std::min(std::numbers::pi, span / std::max(across, 1e-6));
            int first = (int)std::floor((siteLongitude - spanAcross + std::numbers::pi) / cellAngle);
            int last = (int)std::ceil((siteLongitude + spanAcross + std::numbers::pi) / cellAngle);
            if (last - first >= cells)
            {
                first = 0;
                last = cells - 1;
            }
            for (int j = first; j <= last; j++)
            {
                Spot spot;
                spot.row = row;
                spot.cell = ((j % cells) + cells) % cells;
                const double latitude = (row + 0.5 + (spot.random(1) - 0.5) * jitter) * rowAngle;
                const double longitude = (spot.cell + 0.5 + (spot.random(2) - 0.5) * jitter) * cellAngle - std::numbers::pi;
                spot.onBody = SurfaceFrame::direction(latitude, longitude) * radius;
                spot.base = site.toLocal(spot.onBody);
                spot.distance = std::hypot(spot.base.x, spot.base.z);
                if (spot.distance > reach || spot.distance < clear)
                {
                    continue;
                }
                visit(spot);
            }
        }
    }
}
