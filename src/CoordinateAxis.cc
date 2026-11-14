#include "CoordinateAxis.h"

#include <osg/AutoTransform>
#include <osg/Geode>
#include <osg/Node>
#include <osg/ref_ptr>
#include <osgText/Text>

namespace ikc {
osg::Node* createAxisLabel(const std::string& labelStr, const osg::Vec4& color, const osg::Vec3& pos) noexcept {
  osg::Geode* geode = new osg::Geode();

  osg::ref_ptr<osgText::Text> text = new osgText::Text();
  text->setText(labelStr);
  text->setCharacterSize(14.f);  // Adjust character size to match your scene scale
  text->setColor(color);
  text->setPosition(pos);

  // Optional: Keep text facing the screen regardless of camera rotation
  // text->setAxisAlignment(osgText::Text::SCREEN);

  geode->addDrawable(text);

  osg::AutoTransform* autoTransform = new osg::AutoTransform();

  // Keep orientation fixed relative to the joint, or use ROTATE_TO_SCREEN if it should always face the camera
  // autoTransform->setAutoRotateMode(osg::AutoTransform::ROTATE_TO_SCREEN);

  // Enable automatic scaling based on distance to the camera
  autoTransform->setAutoScaleToScreen(true);

  // Add your existing axis geometry as a child of the auto-transform
  autoTransform->addChild(geode);

  auto stateSet = geode->getOrCreateStateSet();
  stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

  // Disable depth testing so it renders over other objects
  stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
  // Ensure it renders after the main scene by placing it in a higher render bin
  stateSet->setRenderBinDetails(10, "RenderBin");

  return autoTransform;
}

// Helper to create an RGB coordinate axis node (X=Red, Y=Green, Z=Blue)
osg::Node* createAxisNode(float size) noexcept {
  osg::Geode* geode = new osg::Geode();
  osg::Geometry* geom = new osg::Geometry();

  osg::Vec3Array* vertices = new osg::Vec3Array();
  vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
  vertices->push_back(osg::Vec3(size, 0.0f, 0.0f));  // X
  vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
  vertices->push_back(osg::Vec3(0.0f, size, 0.0f));  // Y
  vertices->push_back(osg::Vec3(0.0f, 0.0f, 0.0f));
  vertices->push_back(osg::Vec3(0.0f, 0.0f, size));  // Z
  geom->setVertexArray(vertices);

  osg::Vec4Array* colors = new osg::Vec4Array();
  colors->push_back(osg::Vec4(1.0f, 0.0f, 0.0f, 1.0f));
  colors->push_back(osg::Vec4(1.0f, 0.0f, 0.0f, 1.0f));
  colors->push_back(osg::Vec4(0.0f, 1.0f, 0.0f, 1.0f));
  colors->push_back(osg::Vec4(0.0f, 1.0f, 0.0f, 1.0f));
  colors->push_back(osg::Vec4(0.0f, 0.0f, 1.0f, 1.0f));
  colors->push_back(osg::Vec4(0.0f, 0.0f, 1.0f, 1.0f));
  geom->setColorArray(colors, osg::Array::BIND_PER_VERTEX);

  geom->addPrimitiveSet(new osg::DrawArrays(osg::PrimitiveSet::LINES, 0, 6));
  geode->addDrawable(geom);

  // Disable lighting for clear axes colors
  auto stateSet = geode->getOrCreateStateSet();
  stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

  // Disable depth testing so it renders over other objects
  stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
  // Ensure it renders after the main scene by placing it in a higher render bin
  stateSet->setRenderBinDetails(10, "RenderBin");

  return geode;
}

osg::Node* createScreenScaleAxisNode(float baseSize) noexcept {
  osg::AutoTransform* autoTransform = new osg::AutoTransform();

  // Keep orientation fixed relative to the joint, or use ROTATE_TO_SCREEN if it should always face the camera
  autoTransform->setAutoRotateMode(osg::AutoTransform::NO_ROTATION);

  // Enable automatic scaling based on distance to the camera
  autoTransform->setAutoScaleToScreen(true);

  // Add your existing axis geometry as a child of the auto-transform
  autoTransform->addChild(createAxisNode(64.f));

  return autoTransform;
}
}  // namespace ikc