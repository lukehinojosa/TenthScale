#pragma once

#include "flight/SurfaceFrame.h"
#include "shared/SolarSystem.h"

namespace tenth
{
    // How a body's surface is turned in the Solar System's axes at a moment. A moon keeps the middle of its map
    // toward its planet; a spinning body turns about its north; anything else keeps the axes as they are.
    struct BodyAxes
    {
        Vec3d x = { 1.0, 0.0, 0.0 };
        Vec3d y = { 0.0, 1.0, 0.0 };
        Vec3d z = { 0.0, 0.0, 1.0 };

        Vec3d toBody(const Vec3d& v) const { return { v.dot(x), v.dot(y), v.dot(z) }; }
        Vec3d fromBody(const Vec3d& v) const { return x * v.x + y * v.y + z * v.z; }
    };
    BodyAxes bodyAxes(const SolarSystem& system, BodyId id, double time);

    // How fast those axes turn, in radians per second about each of the Solar System's axes
    Vec3d bodySpin(const SolarSystem& system, BodyId id, double time);

    // How fast the ground, and the air over it, moves at a position relative to the body's centre
    Vec3d surfaceVelocity(const SolarSystem& system, BodyId id, double time, const Vec3d& position);

    // A frame on the body's surface, or a scene's axes, given in the body's turning axes instead of the Solar
    // System's, and back
    SurfaceFrame toBodyFrame(const SurfaceFrame& frame, const BodyAxes& axes);
    SurfaceFrame fromBodyFrame(const SurfaceFrame& frame, const BodyAxes& axes);
}
