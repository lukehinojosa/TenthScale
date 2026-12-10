#pragma once

#include <vector>

#include <raylib.h>

#include "flight/PartDefinition.h"
#include "flight/RocketDesign.h"
#include "shared/Vec3d.h"

namespace tenth
{
    inline Vector3 toRaylib(const Vec3d& v)
    {
        return { (float)v.x, (float)v.y, (float)v.z };
    }

    Color categoryColor(PartCategory category);

    // How a part's surface looks under the part shader; the numbers match rocket.frag
    enum class Finish
    {
        Plain = 0,
        Paint = 1,
        Brushed = 2,
        Capsule = 3,
        Engine = 4,
        Anodised = 5,
        Carbon = 6,
        Nose = 7,
    };

    struct PartLook
    {
        Color color;
        Finish finish = Finish::Plain;
    };

    // Painted white tanks and nose, a metal capsule, heat-tinted engines, and so on
    PartLook partLook(const PartDefinition& definition);

    // A cone or cylinder from bottom to top with its ends capped, carrying normals so it can be lit
    void drawSolidCone(Vector3 bottom, Vector3 top, float bottomRadius, float topRadius, int sides, Color color);

    // Draws a part centred on position in flat colours; angle turns box parts to face out from the side they're on
    void drawPart(const PartShape& shape, Vector3 position, float angle, Color color, Color outline);

    // Draws a part in its finish, for the part shader
    void drawFinishedPart(const PartShape& shape, Vector3 position, float angle, PartLook look);

    void drawPartOutline(const PartShape& shape, Vector3 position, float angle, Color outline);

    // The part's shape as drawn: a shrouded engine is a cylinder as wide as its top
    PartShape drawnShape(const RocketDesign& design, PartIndex index);

    // Draws a whole rocket in its parts' finishes for the part shader, its root at offset. Engines lean by their gimbal, if given.
    void drawDesign(const RocketDesign& design, Vector3 offset, const std::vector<Vec3d>* pGimbal = nullptr);

    // An axis-aligned box around the part, for picking it with the mouse
    BoundingBox partBounds(const PartShape& shape, Vector3 position, float angle);
}
