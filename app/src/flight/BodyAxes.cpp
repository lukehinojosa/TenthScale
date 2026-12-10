#include "flight/BodyAxes.h"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace tenth
{
    namespace
    {
        // Turns v about a unit axis by angle radians
        Vec3d turned(const Vec3d& v, const Vec3d& axis, double angle)
        {
            const double c = std::cos(angle);
            const double s = std::sin(angle);
            return v * c + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - c));
        }

        bool isMoon(const SolarSystem& system, BodyId id)
        {
            const BodyId parent = system.body(id).parent;
            return parent != NO_BODY && system.body(parent).parent != NO_BODY;
        }
    }

    BodyAxes bodyAxes(const SolarSystem& system, BodyId id, double time)
    {
        BodyAxes axes;
        if (isMoon(system, id))
        {
            const BodyId parent = system.body(id).parent;
            const Vec3d toParent = (system.positionAt(parent, time) - system.positionAt(id, time)).normalized();
            const Vec3d north = Vec3d{ 0.0, 1.0, 0.0 } - toParent * toParent.y;
            if (north.lengthSquared() <= 1e-12)
            {
                return axes;
            }
            axes.x = toParent;
            axes.y = north.normalized();
            axes.z = axes.x.cross(axes.y);
            return axes;
        }
        const BodyInfo& info = system.body(id);
        if (info.spinPeriod > 0.0)
        {
            const double angle = 2.0 * std::numbers::pi * std::fmod(time / info.spinPeriod, 1.0);
            axes.x = { std::cos(angle), 0.0, -std::sin(angle) };
            axes.z = { std::sin(angle), 0.0, std::cos(angle) };
        }

        // Then tipped over as one, carrying +Y onto the north pole
        const Vec3d up = { 0.0, 1.0, 0.0 };
        const Vec3d hinge = up.cross(info.north);
        if (hinge.lengthSquared() > 1e-24)
        {
            const Vec3d axis = hinge.normalized();
            const double tilt = std::acos(std::clamp(up.dot(info.north.normalized()), -1.0, 1.0));
            axes.x = turned(axes.x, axis, tilt);
            axes.y = turned(axes.y, axis, tilt);
            axes.z = turned(axes.z, axis, tilt);
        }
        return axes;
    }

    Vec3d bodySpin(const SolarSystem& system, BodyId id, double time)
    {
        if (isMoon(system, id))
        {
            // Facing its planet, a moon turns once each time round it
            const BodyId parent = system.body(id).parent;
            const Vec3d offset = system.positionAt(id, time) - system.positionAt(parent, time);
            const Vec3d motion = system.velocityAt(id, time) - system.velocityAt(parent, time);
            const double distanceSquared = offset.lengthSquared();
            return distanceSquared > 0.0 ? offset.cross(motion) / distanceSquared : Vec3d{};
        }
        const BodyInfo& info = system.body(id);
        return info.spinPeriod > 0.0 ? info.north.normalized() * (2.0 * std::numbers::pi / info.spinPeriod) : Vec3d{};
    }

    Vec3d surfaceVelocity(const SolarSystem& system, BodyId id, double time, const Vec3d& position)
    {
        return bodySpin(system, id, time).cross(position);
    }

    SurfaceFrame toBodyFrame(const SurfaceFrame& frame, const BodyAxes& axes)
    {
        return { axes.toBody(frame.origin), axes.toBody(frame.east), axes.toBody(frame.up), axes.toBody(frame.south) };
    }

    SurfaceFrame fromBodyFrame(const SurfaceFrame& frame, const BodyAxes& axes)
    {
        return { axes.fromBody(frame.origin), axes.fromBody(frame.east), axes.fromBody(frame.up), axes.fromBody(frame.south) };
    }
}
