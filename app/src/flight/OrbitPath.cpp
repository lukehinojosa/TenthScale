#include "flight/OrbitPath.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

namespace tenth
{
    namespace
    {
        constexpr double TWO_PI = 2.0 * std::numbers::pi;
        constexpr double PARABOLIC = 1e-9; // this close to escape speed, the path is treated as a parabola
        constexpr double ROUND = 1e-9; // below this eccentricity there's no periapsis or apoapsis worth marking
        constexpr double OPEN_REACH = 0.99; // an open path with nothing to stop it is drawn this share of the way out
        constexpr int SOLVE_STEPS = 50;
        constexpr double SOLVED = 1e-13;

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Time share of an ellipse to an angle
        // Luke Hinojosa: all of it
        */
        // How far round an ellipse as a share of its lap's time, counting whole laps so later passes come out later
        double ellipseMean(double angle, double e)
        {
            const double laps = std::floor((angle + std::numbers::pi) / TWO_PI);
            const double within = angle - laps * TWO_PI;
            const double E = 2.0 * std::atan2(std::sqrt(1.0 - e) * std::sin(within * 0.5), std::sqrt(1.0 + e) * std::cos(within * 0.5));
            return E - e * std::sin(E) + laps * TWO_PI;
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Time share of an open curve to an angle
        // Luke Hinojosa: all of it
        */
        // The same for an open curve, which has no laps
        double hyperbolaMean(double angle, double e)
        {
            const double F = 2.0 * std::atanh(std::sqrt((e - 1.0) / (e + 1.0)) * std::tan(angle * 0.5));
            return e * std::sinh(F) - F;
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Time measure of a parabola to an angle
        // Luke Hinojosa: all of it
        */
        // Tangent of half the angle, as a parabola measures time
        double parabolaMean(double angle)
        {
            const double d = std::tan(angle * 0.5);
            return d + d * d * d / 3.0;
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Distance from the focus at an angle
    // Luke Hinojosa: all of it
    */
    double Conic::radiusAt(double angle) const
    {
        return semiLatus / (1.0 + eccentricity * std::cos(angle));
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Position at an angle round the curve
    // Luke Hinojosa: all of it
    */
    Vec3d Conic::positionAt(double angle) const
    {
        return (towardPeriapsis * std::cos(angle) + along * std::sin(angle)) * radiusAt(angle);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Velocity at an angle round the curve
    // Luke Hinojosa: all of it
    */
    Vec3d Conic::velocityAt(double angle) const
    {
        return (towardPeriapsis * -std::sin(angle) + along * (eccentricity + std::cos(angle))) * std::sqrt(mu / semiLatus);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Time until reaching an angle
    // Luke Hinojosa: all of it
    */
    double Conic::timeUntil(double angle) const
    {
        const double e = eccentricity;
        if (std::abs(e - 1.0) < PARABOLIC)
        {
            return std::sqrt(semiLatus * semiLatus * semiLatus / mu) * 0.5 * (parabolaMean(angle) - parabolaMean(angleNow));
        }
        const double a = semiLatus / (1.0 - e * e);
        if (e < 1.0)
        {
            return (ellipseMean(angle, e) - ellipseMean(angleNow, e)) / std::sqrt(mu / (a * a * a));
        }
        const double span = -a;
        return (hyperbolaMean(angle, e) - hyperbolaMean(angleNow, e)) / std::sqrt(mu / (span * span * span));
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Angle reached after some time
    // Luke Hinojosa: all of it
    */
    // Solves Kepler's equation by Newton's method, or the parabola's cubic directly
    double Conic::angleAfter(double seconds) const
    {
        const double e = eccentricity;
        if (std::abs(e - 1.0) < PARABOLIC)
        {
            const double w = 1.5 * (parabolaMean(angleNow) + 2.0 * seconds * std::sqrt(mu / (semiLatus * semiLatus * semiLatus)));
            const double s = std::cbrt(w + std::sqrt(w * w + 1.0));
            return 2.0 * std::atan(s - 1.0 / s);
        }
        const double a = semiLatus / (1.0 - e * e);
        if (e < 1.0)
        {
            const double mean = ellipseMean(angleNow, e) + seconds * std::sqrt(mu / (a * a * a));
            const double laps = std::floor((mean + std::numbers::pi) / TWO_PI);
            const double within = mean - laps * TWO_PI;
            double E = e < 0.8 ? within : (within < 0.0 ? -std::numbers::pi : std::numbers::pi);
            for (int i = 0; i < SOLVE_STEPS; i++)
            {
                const double change = (E - e * std::sin(E) - within) / (1.0 - e * std::cos(E));
                E -= change;
                if (std::abs(change) < SOLVED)
                {
                    break;
                }
            }
            return 2.0 * std::atan2(std::sqrt(1.0 + e) * std::sin(E * 0.5), std::sqrt(1.0 - e) * std::cos(E * 0.5)) + laps * TWO_PI;
        }
        const double span = -a;
        const double mean = hyperbolaMean(angleNow, e) + seconds * std::sqrt(mu / (span * span * span));
        double F = std::asinh(mean / e);
        for (int i = 0; i < SOLVE_STEPS; i++)
        {
            const double change = (e * std::sinh(F) - F - mean) / (e * std::cosh(F) - 1.0);
            F -= change;
            if (std::abs(change) < SOLVED * std::max(1.0, std::abs(F)))
            {
                break;
            }
        }
        return 2.0 * std::atan(std::sqrt((e + 1.0) / (e - 1.0)) * std::tanh(F * 0.5));
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Makes a conic from position and velocity
    // Luke Hinojosa: all of it
    */
    bool conicFrom(const Vec3d& position, const Vec3d& velocity, double mu, Conic& conic)
    {
        const double r = position.length();
        const Vec3d momentum = position.cross(velocity);
        const double h = momentum.length();
        if (r <= 0.0 || mu <= 0.0 || h <= 1e-9 * r * std::max(velocity.length(), 1.0))
        {
            return false;
        }
        const Vec3d toPeriapsis = (position * (velocity.lengthSquared() - mu / r) - velocity * position.dot(velocity)) / mu;
        conic.mu = mu;
        conic.eccentricity = toPeriapsis.length();
        conic.semiLatus = h * h / mu;

        // A circle has no periapsis, so the angle is counted from where it is now
        conic.towardPeriapsis = conic.eccentricity > ROUND ? toPeriapsis / conic.eccentricity : position / r;
        conic.along = (momentum / h).cross(conic.towardPeriapsis);
        conic.angleNow = std::atan2(position.dot(conic.along), position.dot(conic.towardPeriapsis));
        return true;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Moves along a conic by some time
    // Luke Hinojosa: all of it
    */
    bool propagate(const Vec3d& position, const Vec3d& velocity, double mu, double dt, Vec3d& newPosition, Vec3d& newVelocity)
    {
        Conic conic;
        if (!conicFrom(position, velocity, mu, conic))
        {
            return false;
        }
        const double angle = conic.angleAfter(dt);
        newPosition = conic.positionAt(angle);
        newVelocity = conic.velocityAt(angle);
        return true;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Predicts the path ahead across bodies
    // Luke Hinojosa: all of it
    */
    PredictedPath predictPath(const Vec3d& position, const Vec3d& velocity, double mu, double surfaceRadius, double sphereOfInfluence,
                              int segments)
    {
        PredictedPath path;
        Conic& conic = path.conic;
        if (!conicFrom(position, velocity, mu, conic))
        {
            return path;
        }
        const double e = conic.eccentricity;
        const double p = conic.semiLatus;
        const double now = conic.angleNow;
        const bool closed = conic.closed();
        double end = closed ? now + TWO_PI : std::numeric_limits<double>::infinity();
        path.end = closed ? PathEnd::Lap : PathEnd::Escape;

        // The ground is crossed going down at minus the angle where the curve meets it; between the two crossings
        // the curve is underground
        if (p / (1.0 + e) < surfaceRadius)
        {
            const double meets = e > ROUND ? (p / surfaceRadius - 1.0) / e : -2.0;
            if (meets <= -1.0)
            {
                return path;
            }
            const double ground = std::acos(meets);
            double impact = std::numeric_limits<double>::infinity();
            if (now <= -ground)
            {
                impact = -ground;
            }
            else if (now >= ground)
            {
                impact = closed ? TWO_PI - ground : impact;
            }
            else
            {
                return path;
            }
            if (impact < end)
            {
                end = impact;
                path.end = PathEnd::Impact;
            }
        }

        // The edge of the sphere of influence is crossed going out at the angle where the curve meets it
        if (std::isfinite(sphereOfInfluence) && (!closed || p / (1.0 - e) > sphereOfInfluence))
        {
            const double edge = std::acos(std::clamp((p / sphereOfInfluence - 1.0) / e, -1.0, 1.0));
            const double escape = std::max(edge, now);
            if (escape < end)
            {
                end = escape;
                path.end = PathEnd::Escape;
            }
        }

        if (!std::isfinite(end))
        {
            end = std::acos(-1.0 / e) * OPEN_REACH;
        }
        path.endAngle = end;
        path.endTime = path.end == PathEnd::Lap ? conic.timeUntil(now + TWO_PI) : conic.timeUntil(end);
        segments = std::max(segments, 2);
        path.points.reserve((size_t)segments + 1);
        for (int i = 0; i <= segments; i++)
        {
            path.points.push_back(conic.positionAt(now + (end - now) * i / segments));
        }

        if (e > ROUND)
        {
            double periapsis = 0.0;
            while (periapsis <= now)
            {
                periapsis += TWO_PI;
            }
            path.periapsisAngle = periapsis;
            path.reachesPeriapsis = periapsis <= end;
            if (closed)
            {
                double apoapsis = std::numbers::pi;
                while (apoapsis <= now)
                {
                    apoapsis += TWO_PI;
                }
                path.apoapsisAngle = apoapsis;
                path.reachesApoapsis = apoapsis <= end;
            }
        }
        return path;
    }
}
