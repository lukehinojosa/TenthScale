#include "flight/PartShader.h"

#include <engine/ShaderUtils.h>

#include <rlgl.h>

#include "shaders/rocket.frag.h"
#include "shaders/rocket.vert.h"

namespace tenth
{
    /*
    // Author(s): Luke Hinojosa
    // Purpose: Loads the part shader
    // Luke Hinojosa: all of it
    */
    bool PartShader::init()
    {
        mShader = engine::loadPortableShader(shaders::ROCKET_VERT, shaders::ROCKET_FRAG);
        return mShader.id != rlGetShaderIdDefault();
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Frees the part shader
    // Luke Hinojosa: all of it
    */
    void PartShader::unload()
    {
        if (mShader.id != 0 && mShader.id != rlGetShaderIdDefault())
        {
            UnloadShader(mShader);
        }
        mShader = {};
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Starts drawing parts with lights
    // Luke Hinojosa: all of it
    */
    void PartShader::begin(const engine::Lighting& lighting, const Camera3D& camera, const Surroundings& surroundings)
    {
        rlDrawRenderBatchActive();
        BeginShaderMode(mShader);
        lighting.uploadTo(mShader, camera);
        SetShaderValue(mShader, GetShaderLocation(mShader, "upDirection"), &surroundings.up, SHADER_UNIFORM_VEC3);
        SetShaderValue(mShader, GetShaderLocation(mShader, "skyColor"), &surroundings.sky, SHADER_UNIFORM_VEC3);
        SetShaderValue(mShader, GetShaderLocation(mShader, "groundColor"), &surroundings.ground, SHADER_UNIFORM_VEC3);
    }

    /*
    // Author(s): Luke Hinojosa
    // Purpose: Finishes drawing parts
    // Luke Hinojosa: all of it
    */
    void PartShader::end()
    {
        EndShaderMode();
        rlTexCoord2f(0.0f, 0.0f);
    }
}
