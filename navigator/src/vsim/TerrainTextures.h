// The GL side of the terrain material (see TerrainMaterial.h for the rule):
// the GLSL text and the photo textures.
#pragma once

#include "TerrainMacro.h"
#include "TerrainMaterial.h"
#include "TerrainSets.h"

#include <QByteArray>
#include <QOpenGLShaderProgram>
#include <QtGui/qopengl.h>

class QOpenGLExtraFunctions;

namespace vsim::terrain {

// The GLSL to append after the lit program's shared GLSL and before its main
// shader: the uniforms u_t0..u_t2, u_n0..u_n2, u_matq and terrainMaterial().
QByteArray terrainMaterialGLSL();

// The six photo textures (grass, rock, dirt; diffuse and normal) from the Qt
// resources, uploaded on first load(). One per GL context.
class TerrainTextures {
public:
  TerrainTextures() = default;
  ~TerrainTextures();
  TerrainTextures(const TerrainTextures &) = delete;
  TerrainTextures &operator=(const TerrainTextures &) = delete;

  // Test and comparison tools only: read the six images from this directory
  // (grass_diff.jpg, rock_diff.jpg, dirt_diff.jpg, grass_nor.jpg, rock_nor.jpg,
  // dirt_nor.jpg) instead of the built-in set. Empty = the built-in set. Must
  // be set before the first load().
  static void setOverrideDir(const QString &dir);

  bool load(QOpenGLExtraFunctions *gl, TextureSet set = TextureSet::Default);
  TextureSet set() const { return set_; } // of the loaded images
  // The world's macro look; applied at the next bind(). Needs no GL context.
  void setMacro(const MacroLook &m) { macro_ = m; }
  bool loaded() const { return tex_[0] != 0; }
  // contextCurrent: the owning context is current, so the objects can be
  // deleted; otherwise they are just forgotten (the context took them).
  void release(QOpenGLExtraFunctions *gl, bool contextCurrent);
  // Binds the six textures to units 2..7 and sets the sampler uniforms.
  void bind(QOpenGLExtraFunctions *gl, QOpenGLShaderProgram *prog) const;

private:
  GLuint tex_[6] = {};
  TextureSet set_ = TextureSet::Default;
  MacroLook macro_;
};

} // namespace vsim::terrain
