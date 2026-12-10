#include "shared/SolarSystem.h"

namespace tenth
{

    /*
    // Author(s): Luke Hinojosa, Calvin Williams
    // Purpose: Finds a body by name
    // Luke Hinojosa: the rest
    // Calvin Williams: renamed the body count call
    */
    BodyId SolarSystem::findBody(std::string_view name) const
    {
        for (BodyId id = 0; id < getBodyCount(); id++)
        {
            if (body(id).name == name)
            {
                return id;
            }
        }
        return NO_BODY;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Surface gravity of a body
    // Luke Hinojosa: all of it
    */
    double SolarSystem::surfaceGravity(BodyId id) const
    {
        const BodyInfo& info = body(id);
        return info.mu / (info.radius * info.radius);
    }
}
