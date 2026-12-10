#include "flight/PartDrawing.h"

#include <algorithm>
#include <cmath>

#include <raymath.h>
#include <rlgl.h>

namespace tenth
{
    namespace
    {
        constexpr int ROUND_SIDES = 32;
        constexpr float AROUND_SPAN = 0.98f; // keeps the way round inside its finish's whole number in the texture coordinate

        // The cone's surface either keeps the colour's alpha or carries the finish and where on the part each corner is
        struct Marking
        {
            bool marked = false;
            float finish = 0.0f;
            float height = 1.0f;
        };

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Builds a cone's triangles
        // Luke Hinojosa: all of it
        */
        void coneVertices(Vector3 bottom, Vector3 top, float bottomRadius, float topRadius, int sides, Color color, Marking marking)
        {
            const Vector3 along = Vector3Subtract(top, bottom);
            const float length = Vector3Length(along);
            if (length <= 0.0f || sides < 3)
            {
                return;
            }
            const Vector3 axis = Vector3Scale(along, 1.0f / length);
            const Vector3 helper = std::fabs(axis.y) < 0.9f ? Vector3{ 0.0f, 1.0f, 0.0f } : Vector3{ 1.0f, 0.0f, 0.0f };
            const Vector3 u = Vector3Normalize(Vector3CrossProduct(helper, axis));
            const Vector3 v = Vector3CrossProduct(axis, u);
            const float lean = (bottomRadius - topRadius) / length; // how far the sides tip their normals toward the top
            const auto around = [&](int i)
            {
                const float angle = 2.0f * PI * (float)(i % sides) / (float)sides;
                return Vector3Add(Vector3Scale(u, std::cos(angle)), Vector3Scale(v, std::sin(angle)));
            };
            const auto vertex = [&](Vector3 normal, Vector3 at, int i, bool atTop)
            {
                if (marking.marked)
                {
                    rlColor4ub(color.r, color.g, color.b, atTop ? 255 : 0);
                    rlTexCoord2f(marking.finish + AROUND_SPAN * (float)i / (float)sides, atTop ? marking.height : 0.0f);
                }
                rlNormal3f(normal.x, normal.y, normal.z);
                rlVertex3f(at.x, at.y, at.z);
            };
            rlBegin(RL_TRIANGLES);
            rlColor4ub(color.r, color.g, color.b, color.a);
            for (int i = 0; i < sides; i++)
            {
                const Vector3 out0 = around(i);
                const Vector3 out1 = around(i + 1);
                const Vector3 b0 = Vector3Add(bottom, Vector3Scale(out0, bottomRadius));
                const Vector3 b1 = Vector3Add(bottom, Vector3Scale(out1, bottomRadius));
                const Vector3 t0 = Vector3Add(top, Vector3Scale(out0, topRadius));
                const Vector3 t1 = Vector3Add(top, Vector3Scale(out1, topRadius));
                const Vector3 n0 = Vector3Normalize(Vector3Add(out0, Vector3Scale(axis, lean)));
                const Vector3 n1 = Vector3Normalize(Vector3Add(out1, Vector3Scale(axis, lean)));
                vertex(n0, b0, i, false);
                vertex(n1, b1, i + 1, false);
                vertex(n1, t1, i + 1, true);
                vertex(n0, b0, i, false);
                vertex(n1, t1, i + 1, true);
                vertex(n0, t0, i, true);
                if (topRadius > 0.0f)
                {
                    vertex(axis, top, i, true);
                    vertex(axis, t0, i, true);
                    vertex(axis, t1, i + 1, true);
                }
                if (bottomRadius > 0.0f)
                {
                    const Vector3 down = Vector3Negate(axis);
                    vertex(down, bottom, i, false);
                    vertex(down, b1, i + 1, false);
                    vertex(down, b0, i, false);
                }
            }
            rlEnd();
        }

        /*
        // Author(s): Luke Hinojosa
        // Purpose: Builds a box's triangles
        // Luke Hinojosa: all of it
        */
        // A box centred on the origin, reaching out along +Z, marked with its finish, how far out, and how high
        void boxVertices(float thickness, float height, float span, Color color, float finish)
        {
            const Vector3 half = { thickness * 0.5f, height * 0.5f, span * 0.5f };
            const auto vertex = [&](float x, float y, float z)
            {
                const float up = y * 0.5f + 0.5f;
                rlColor4ub(color.r, color.g, color.b, (unsigned char)(up * 255.0f));
                rlTexCoord2f(finish + AROUND_SPAN * (z * 0.5f + 0.5f), up * height);
                rlVertex3f(x * half.x, y * half.y, z * half.z);
            };
            const auto face = [&](Vector3 n, Vector3 a, Vector3 b, Vector3 c, Vector3 d)
            {
                rlNormal3f(n.x, n.y, n.z);
                vertex(a.x, a.y, a.z);
                vertex(b.x, b.y, b.z);
                vertex(c.x, c.y, c.z);
                vertex(a.x, a.y, a.z);
                vertex(c.x, c.y, c.z);
                vertex(d.x, d.y, d.z);
            };
            rlBegin(RL_TRIANGLES);
            face({ 1, 0, 0 }, { 1, -1, -1 }, { 1, 1, -1 }, { 1, 1, 1 }, { 1, -1, 1 });
            face({ -1, 0, 0 }, { -1, -1, -1 }, { -1, -1, 1 }, { -1, 1, 1 }, { -1, 1, -1 });
            face({ 0, 1, 0 }, { -1, 1, -1 }, { -1, 1, 1 }, { 1, 1, 1 }, { 1, 1, -1 });
            face({ 0, -1, 0 }, { -1, -1, -1 }, { 1, -1, -1 }, { 1, -1, 1 }, { -1, -1, 1 });
            face({ 0, 0, 1 }, { -1, -1, 1 }, { 1, -1, 1 }, { 1, 1, 1 }, { -1, 1, 1 });
            face({ 0, 0, -1 }, { -1, -1, -1 }, { -1, 1, -1 }, { 1, 1, -1 }, { 1, -1, -1 });
            rlEnd();
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Finish and colour of a part
    // Luke Hinojosa: all of it
    */
    PartLook partLook(const PartDefinition& definition)
    {
        switch (definition.category)
        {
        case PartCategory::Pod:
            return { { 150, 154, 162, 255 }, Finish::Capsule };
        case PartCategory::Tank:
            return { { 226, 227, 222, 255 }, Finish::Paint };
        case PartCategory::Engine:
            return { { 128, 124, 120, 255 }, Finish::Engine };
        case PartCategory::Coupling:
            return { { 54, 56, 62, 255 }, Finish::Anodised };
        case PartCategory::Aero:
            if (definition.shape.kind == ShapeKind::Round)
            {
                return { { 226, 227, 222, 255 }, Finish::Nose };
            }
            return { { 182, 186, 192, 255 }, Finish::Brushed };
        case PartCategory::Utility:
            return { { 44, 45, 48, 255 }, Finish::Carbon };
        }
        return { GRAY, Finish::Plain };
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Colour of a part category
    // Luke Hinojosa: all of it
    */
    Color categoryColor(PartCategory category)
    {
        switch (category)
        {
        case PartCategory::Pod:
            return { 210, 214, 220, 255 };
        case PartCategory::Tank:
            return { 232, 140, 52, 255 };
        case PartCategory::Engine:
            return { 96, 100, 112, 255 };
        case PartCategory::Coupling:
            return { 226, 196, 64, 255 };
        case PartCategory::Aero:
            return { 70, 132, 214, 255 };
        case PartCategory::Utility:
            return { 96, 176, 112, 255 };
        }
        return GRAY;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws a capped cone with normals
    // Luke Hinojosa: all of it
    */
    void drawSolidCone(Vector3 bottom, Vector3 top, float bottomRadius, float topRadius, int sides, Color color)
    {
        coneVertices(bottom, top, bottomRadius, topRadius, sides, color, {});
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws a part in flat colours
    // Luke Hinojosa: all of it
    */
    void drawPart(const PartShape& shape, Vector3 position, float angle, Color color, Color outline)
    {
        const float halfHeight = (float)shape.height * 0.5f;
        if (shape.kind == ShapeKind::Round)
        {
            const Vector3 bottom = { position.x, position.y - halfHeight, position.z };
            const Vector3 top = { position.x, position.y + halfHeight, position.z };
            drawSolidCone(bottom, top, (float)shape.bottomDiameter * 0.5f, (float)shape.topDiameter * 0.5f, ROUND_SIDES, color);
        }
        else
        {
            // Box parts reach out along their local +Z, which the angle turns to face away from the parent
            rlPushMatrix();
            rlTranslatef(position.x, position.y, position.z);
            rlRotatef(angle * RAD2DEG, 0.0f, 1.0f, 0.0f);
            DrawCube({ 0.0f, 0.0f, 0.0f }, (float)shape.thickness, (float)shape.height, (float)shape.span, color);
            rlPopMatrix();
        }
        drawPartOutline(shape, position, angle, outline);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws a part in its finish
    // Luke Hinojosa: all of it
    */
    void drawFinishedPart(const PartShape& shape, Vector3 position, float angle, PartLook look)
    {
        const float halfHeight = (float)shape.height * 0.5f;
        const float finish = (float)look.finish;
        if (shape.kind == ShapeKind::Round)
        {
            const Vector3 bottom = { position.x, position.y - halfHeight, position.z };
            const Vector3 top = { position.x, position.y + halfHeight, position.z };
            coneVertices(bottom, top, (float)shape.bottomDiameter * 0.5f, (float)shape.topDiameter * 0.5f, ROUND_SIDES, look.color,
                         { true, finish, (float)shape.height });
        }
        else
        {
            rlPushMatrix();
            rlTranslatef(position.x, position.y, position.z);
            rlRotatef(angle * RAD2DEG, 0.0f, 1.0f, 0.0f);
            boxVertices((float)shape.thickness, (float)shape.height, (float)shape.span, look.color, finish);
            rlPopMatrix();
        }
        rlTexCoord2f(0.0f, 0.0f);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws a part's outline
    // Luke Hinojosa: all of it
    */
    void drawPartOutline(const PartShape& shape, Vector3 position, float angle, Color outline)
    {
        const float halfHeight = (float)shape.height * 0.5f;
        if (shape.kind == ShapeKind::Round)
        {
            const Vector3 bottom = { position.x, position.y - halfHeight, position.z };
            const Vector3 top = { position.x, position.y + halfHeight, position.z };
            DrawCylinderWiresEx(bottom, top, (float)shape.bottomDiameter * 0.5f, (float)shape.topDiameter * 0.5f, ROUND_SIDES, outline);
            return;
        }
        rlPushMatrix();
        rlTranslatef(position.x, position.y, position.z);
        rlRotatef(angle * RAD2DEG, 0.0f, 1.0f, 0.0f);
        DrawCubeWires({ 0.0f, 0.0f, 0.0f }, (float)shape.thickness, (float)shape.height, (float)shape.span, outline);
        rlPopMatrix();
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Shape of a part as drawn
    // Luke Hinojosa: all of it
    */
    PartShape drawnShape(const RocketDesign& design, PartIndex index)
    {
        PartShape shape = design.part(index).shape;
        if (design.isShrouded(index))
        {
            shape.bottomDiameter = shape.topDiameter;
        }
        return shape;
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Draws a whole rocket
    // Luke Hinojosa: all of it
    */
    void drawDesign(const RocketDesign& design, Vector3 offset, const std::vector<Vec3d>* pGimbal)
    {
        for (PartIndex i = 0; i < design.partCount(); i++)
        {
            const PlacedPart& placed = design.part(i);
            const PartLook look = partLook(*placed.pDefinition);
            const Vector3 position = { offset.x + (float)placed.position.x, offset.y + (float)placed.position.y,
                                       offset.z + (float)placed.position.z };
            const Vec3d lean = pGimbal != nullptr ? (*pGimbal)[i] : Vec3d{};
            const double angle = lean.length();

            // A shrouded engine stays straight inside its shroud; others turn about the middle of their top
            if (angle <= 0.0 || design.isShrouded(i))
            {
                drawFinishedPart(drawnShape(design, i), position, (float)placed.angle, look);
                continue;
            }
            const float top = position.y + (float)placed.shape.height * 0.5f;
            rlPushMatrix();
            rlTranslatef(position.x, top, position.z);
            rlRotatef((float)angle * RAD2DEG, (float)(lean.z / angle), 0.0f, (float)(-lean.x / angle));
            rlTranslatef(-position.x, -top, -position.z);
            drawFinishedPart(drawnShape(design, i), position, (float)placed.angle, look);
            rlPopMatrix();
        }
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Box round a part for picking
    // Luke Hinojosa: all of it
    */
    BoundingBox partBounds(const PartShape& shape, Vector3 position, float angle)
    {
        const float halfHeight = (float)shape.height * 0.5f;
        float halfX = 0.0f;
        float halfZ = 0.0f;
        if (shape.kind == ShapeKind::Round)
        {
            halfX = (float)std::max(shape.topDiameter, shape.bottomDiameter) * 0.5f;
            halfZ = halfX;
        }
        else
        {
            const float c = std::abs(std::cos(angle));
            const float s = std::abs(std::sin(angle));
            halfX = (c * (float)shape.thickness + s * (float)shape.span) * 0.5f;
            halfZ = (s * (float)shape.thickness + c * (float)shape.span) * 0.5f;
        }
        return { { position.x - halfX, position.y - halfHeight, position.z - halfZ },
                 { position.x + halfX, position.y + halfHeight, position.z + halfZ } };
    }
}
