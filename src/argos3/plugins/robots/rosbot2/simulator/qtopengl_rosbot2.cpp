/**
 * @file <argos3/plugins/robots/rosbot2/simulator/qtopengl_rosbot2.cpp>
 *
 * The ROSbot 2 in the Qt-OpenGL visualization, drawn from Husarion's own meshes.
 */

#include "rosbot2_entity.h"

#include <argos3/core/simulator/entity/controllable_entity.h>
#include <argos3/core/simulator/entity/embodied_entity.h>
#include <argos3/plugins/simulator/visualizations/qt-opengl/qtopengl_widget.h>

#ifdef __APPLE__
#include <gl.h>
#else
#include <GL/gl.h>
#endif

#include <cstdint>

namespace argos {

   /* One coloured part of the mesh: positions in tenths of a millimetre in the robot frame, and
      three position indices per triangle, counter-clockwise seen from outside */
   struct SROSbot2MeshPart {
      const char* Name;
      GLfloat Color[3];
      const std::int16_t* Positions;
      const std::uint16_t* Triangles;
      UInt32 NumTriangles;
   };

}

#include "qtopengl_rosbot2_mesh.inc"

namespace argos {

   /****************************************/
   /****************************************/

   static void SetMaterial(GLfloat f_red, GLfloat f_green, GLfloat f_blue) {
      const GLfloat pfColor[]     = { f_red, f_green, f_blue, 1.0f };
      const GLfloat pfSpecular[]  = { 0.9f, 0.9f, 0.9f, 1.0f };
      const GLfloat pfShininess[] = { 100.0f };
      const GLfloat pfEmission[]  = { 0.0f, 0.0f, 0.0f, 1.0f };
      glMaterialfv(GL_FRONT_AND_BACK, GL_AMBIENT_AND_DIFFUSE, pfColor);
      glMaterialfv(GL_FRONT_AND_BACK, GL_SPECULAR,            pfSpecular);
      glMaterialfv(GL_FRONT_AND_BACK, GL_SHININESS,           pfShininess);
      glMaterialfv(GL_FRONT_AND_BACK, GL_EMISSION,            pfEmission);
   }

   /****************************************/
   /****************************************/

   /* Nothing on the robot moves or changes colour, so one display list draws it all */
   class CQTOpenGLROSbot2 {

   public:

      CQTOpenGLROSbot2() :
         m_unList(glGenLists(1)) {
         glNewList(m_unList, GL_COMPILE);
         for(const SROSbot2MeshPart& sPart : ROSBOT2_MESH_PARTS) {
            SetMaterial(sPart.Color[0], sPart.Color[1], sPart.Color[2]);
            glBegin(GL_TRIANGLES);
            for(UInt32 i = 0; i < 3 * sPart.NumTriangles; i += 3) {
               CVector3 cCorners[3];
               for(UInt32 k = 0; k < 3; ++k) {
                  const std::int16_t* pnPosition = sPart.Positions + 3 * sPart.Triangles[i + k];
                  cCorners[k].Set(pnPosition[0] * 1e-4, pnPosition[1] * 1e-4, pnPosition[2] * 1e-4);
               }
               /* Flat shading, with the normal of the counter-clockwise triangle */
               CVector3 cNormal = (cCorners[1] - cCorners[0]).CrossProduct(cCorners[2] - cCorners[0]).Normalize();
               glNormal3d(cNormal.GetX(), cNormal.GetY(), cNormal.GetZ());
               for(const CVector3& cCorner : cCorners) {
                  glVertex3d(cCorner.GetX(), cCorner.GetY(), cCorner.GetZ());
               }
            }
            glEnd();
         }
         glEndList();
      }

      ~CQTOpenGLROSbot2() {
         glDeleteLists(m_unList, 1);
      }

      void Draw() {
         glCallList(m_unList);
      }

   private:

      GLuint m_unList;
   };

   /****************************************/
   /****************************************/

   class CQTOpenGLOperationDrawROSbot2Normal : public CQTOpenGLOperationDrawNormal {
   public:
      void ApplyTo(CQTOpenGLWidget& c_visualization,
                   CROSbot2Entity& c_entity) {
         static CQTOpenGLROSbot2 m_cModel;
         c_visualization.DrawRays(c_entity.GetControllableEntity());
         c_visualization.DrawEntity(c_entity.GetEmbodiedEntity());
         m_cModel.Draw();
      }
   };

   class CQTOpenGLOperationDrawROSbot2Selected : public CQTOpenGLOperationDrawSelected {
   public:
      void ApplyTo(CQTOpenGLWidget& c_visualization,
                   CROSbot2Entity& c_entity) {
         c_visualization.DrawBoundingBox(c_entity.GetEmbodiedEntity());
      }
   };

   REGISTER_QTOPENGL_ENTITY_OPERATION(CQTOpenGLOperationDrawNormal, CQTOpenGLOperationDrawROSbot2Normal, CROSbot2Entity);

   REGISTER_QTOPENGL_ENTITY_OPERATION(CQTOpenGLOperationDrawSelected, CQTOpenGLOperationDrawROSbot2Selected, CROSbot2Entity);

   /****************************************/
   /****************************************/

}
