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
    }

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

    void drawSolidCone(Vector3 bottom, Vector3 top, float bottomRadius, float topRadius, int sides, Color color)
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
        const auto vertex = [](Vector3 normal, Vector3 at)
        {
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
            vertex(n0, b0);
            vertex(n1, b1);
            vertex(n1, t1);
            vertex(n0, b0);
            vertex(n1, t1);
            vertex(n0, t0);
            if (topRadius > 0.0f)
            {
                vertex(axis, top);
                vertex(axis, t0);
                vertex(axis, t1);
            }
            if (bottomRadius > 0.0f)
            {
                const Vector3 down = Vector3Negate(axis);
                vertex(down, bottom);
                vertex(down, b1);
                vertex(down, b0);
            }
        }
        rlEnd();
    }

    void drawPart(const PartShape& shape, Vector3 position, float angle, Color color, Color outline)
    {
        const float halfHeight = (float)shape.height * 0.5f;
        if (shape.kind == ShapeKind::Round)
        {
            const Vector3 bottom = { position.x, position.y - halfHeight, position.z };
            const Vector3 top = { position.x, position.y + halfHeight, position.z };
            const float bottomRadius = (float)shape.bottomDiameter * 0.5f;
            const float topRadius = (float)shape.topDiameter * 0.5f;
            drawSolidCone(bottom, top, bottomRadius, topRadius, ROUND_SIDES, color);
            DrawCylinderWiresEx(bottom, top, bottomRadius, topRadius, ROUND_SIDES, outline);
            return;
        }

        // Box parts reach out along their local +Z, which the angle turns to face away from the parent
        rlPushMatrix();
        rlTranslatef(position.x, position.y, position.z);
        rlRotatef(angle * RAD2DEG, 0.0f, 1.0f, 0.0f);
        DrawCube({ 0.0f, 0.0f, 0.0f }, (float)shape.thickness, (float)shape.height, (float)shape.span, color);
        DrawCubeWires({ 0.0f, 0.0f, 0.0f }, (float)shape.thickness, (float)shape.height, (float)shape.span, outline);
        rlPopMatrix();
    }

    PartShape drawnShape(const RocketDesign& design, PartIndex index)
    {
        PartShape shape = design.part(index).shape;
        if (design.isShrouded(index))
        {
            shape.bottomDiameter = shape.topDiameter;
        }
        return shape;
    }

    void drawDesign(const RocketDesign& design, Vector3 offset, const std::vector<Vec3d>* pGimbal)
    {
        for (PartIndex i = 0; i < design.partCount(); i++)
        {
            const PlacedPart& placed = design.part(i);
            const Color color = categoryColor(placed.pDefinition->category);
            const Vector3 position = { offset.x + (float)placed.position.x, offset.y + (float)placed.position.y,
                                       offset.z + (float)placed.position.z };
            const Vec3d lean = pGimbal != nullptr ? (*pGimbal)[i] : Vec3d{};
            const double angle = lean.length();

            // A shrouded engine stays straight inside its shroud; others turn about the middle of their top
            if (angle <= 0.0 || design.isShrouded(i))
            {
                drawPart(drawnShape(design, i), position, (float)placed.angle, color, ColorBrightness(color, -0.5f));
                continue;
            }
            const float top = position.y + (float)placed.shape.height * 0.5f;
            rlPushMatrix();
            rlTranslatef(position.x, top, position.z);
            rlRotatef((float)angle * RAD2DEG, (float)(lean.z / angle), 0.0f, (float)(-lean.x / angle));
            rlTranslatef(-position.x, -top, -position.z);
            drawPart(drawnShape(design, i), position, (float)placed.angle, color, ColorBrightness(color, -0.5f));
            rlPopMatrix();
        }
    }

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
