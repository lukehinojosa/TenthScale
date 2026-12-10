#include "flight/InstancedShape.h"

#include <algorithm>

#include <raymath.h>
#include <rlgl.h>

namespace tenth
{
    namespace
    {
        template <typename T>
        T* copied(const std::vector<T>& from)
        {
            T* to = (T*)MemAlloc((unsigned int)(from.size() * sizeof(T)));
            std::copy(from.begin(), from.end(), to);
            return to;
        }
    }

    void InstancedShape::load(Mesh shape)
    {
        unload();
        mShape = shape;
    }

    void InstancedShape::unload()
    {
        if (mInstances != 0)
        {
            rlUnloadVertexBuffer(mInstances);
        }
        if (mShape.vaoId != 0)
        {
            UnloadMesh(mShape);
        }
        mShape = Mesh{};
        mInstances = 0;
        mCount = 0;
    }

    void InstancedShape::fill(int location, const std::vector<float>& placings)
    {
        if (mInstances != 0)
        {
            rlUnloadVertexBuffer(mInstances);
            mInstances = 0;
        }
        mCount = (int)placings.size() / 16;
        if (mCount == 0 || location < 0 || mShape.vaoId == 0)
        {
            mCount = 0;
            return;
        }

        // The shape's vertex array remembers this buffer, a column of each placing per attribute, stepping once a copy
        mInstances = rlLoadVertexBuffer(placings.data(), (int)(placings.size() * sizeof(float)), false);
        rlEnableVertexArray(mShape.vaoId);
        rlEnableVertexBuffer(mInstances);
        for (int column = 0; column < 4; column++)
        {
            const unsigned int attribute = (unsigned int)(location + column);
            rlEnableVertexAttribute(attribute);
            rlSetVertexAttribute(attribute, 4, RL_FLOAT, false, 16 * sizeof(float), column * 4 * (int)sizeof(float));
            rlSetVertexAttributeDivisor(attribute, 1);
        }
        rlDisableVertexBuffer();
        rlDisableVertexArray();
    }

    void InstancedShape::draw() const
    {
        if (mCount > 0 && rlEnableVertexArray(mShape.vaoId))
        {
            rlDrawVertexArrayElementsInstanced(0, mShape.triangleCount * 3, nullptr, mCount);
        }
    }

    void appendPlacing(std::vector<float>& to, const Vec3d& x, const Vec3d& y, const Vec3d& z, const Vec3d& base, float spare)
    {
        to.insert(to.end(), { (float)x.x, (float)x.y, (float)x.z, spare, (float)y.x, (float)y.y, (float)y.z, 0.0f, (float)z.x,
                              (float)z.y, (float)z.z, 0.0f, (float)base.x, (float)base.y, (float)base.z, 1.0f });
    }

    Mesh uploadShape(const std::vector<float>& positions, const std::vector<float>& normals, const std::vector<unsigned char>& colors,
                     const std::vector<unsigned short>& indices)
    {
        Mesh mesh{};
        mesh.vertexCount = (int)positions.size() / 3;
        mesh.triangleCount = (int)indices.size() / 3;
        mesh.vertices = copied(positions);
        mesh.normals = copied(normals);
        mesh.colors = copied(colors);
        mesh.indices = copied(indices);
        UploadMesh(&mesh, false);
        return mesh;
    }

    void beginInstanced(Shader shader, const Matrix& placed)
    {
        rlDrawRenderBatchActive();
        const Matrix model = MatrixMultiply(placed, rlGetMatrixTransform());
        const Matrix mvp = MatrixMultiply(MatrixMultiply(model, rlGetMatrixModelview()), rlGetMatrixProjection());
        SetShaderValueMatrix(shader, GetShaderLocation(shader, "mvp"), mvp);
        SetShaderValueMatrix(shader, GetShaderLocation(shader, "matModel"), model);
        rlEnableShader(shader.id);
    }

    void endInstanced()
    {
        rlDisableVertexArray();
        rlDisableShader();
    }
}
