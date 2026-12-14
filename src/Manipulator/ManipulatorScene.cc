#include "Manipulator/ManipulatorScene.h"

#include <filesystem>
#include <format>
#include <osg/AutoTransform>
#include <osg/BlendFunc>
#include <osg/Depth>
#include <osg/Geode>
#include <osg/Group>
#include <osg/Light>
#include <osg/LightSource>
#include <osg/Material>
#include <osg/MatrixTransform>
#include <osg/Node>
#include <osg/ShapeDrawable>
#include <osg/Texture2D>
#include <osgDB/ReadFile>

#include "CoordinateAxis.h"
#include "Manipulator/DhcParameters.h"
#include "Manipulator/Solver/ElbowDownBehindSolver.h"
#include "Manipulator/Solver/ElbowDownFrontSolver.h"
#include "Manipulator/Solver/ElbowUpBehindSolver.h"
#include "Manipulator/Solver/ElbowUpFrontSolver.h"
#include "Manipulator/Utils.h"
#include "Manipulator/Validator/AngleValidator.h"
#include "Manipulator/Validator/ReachValidator.h"
#include "Utilities.h"

namespace ikc {
ManipulatorScene::ManipulatorScene(int dof) noexcept : root(new osg::Group()), transformGroup(new osg::Group()) {
  // base transform and motor
  transformGroup->addChild(ikc::createScreenScaleAxisNode(64.4f));
  transformGroup->addChild(ikc::createAxisLabel(std::format("X{0:}", 0), osg::Vec4(1.0f, 0.0f, 0.0f, 1.0f),
                                                osg::Vec3(64.f, 0.0f, 0.0f)));  // Red X
  transformGroup->addChild(ikc::createAxisLabel(std::format("Y{0:}", 0), osg::Vec4(0.0f, 1.0f, 0.0f, 1.0f),
                                                osg::Vec3(0.0f, 64.f, 0.0f)));  // Green Y
  transformGroup->addChild(ikc::createAxisLabel(std::format("Z{0:}", 0), osg::Vec4(0.0f, 0.0f, 1.0f, 1.0f),
                                                osg::Vec3(0.0f, 0.0f, 64.f)));  // Blue Z

  osg::ref_ptr<osg::Node> baseModel = osgDB::readNodeFile("assets/1.obj");
  transformGroup->addChild(baseModel);

  // coordinate axes
  std::vector<std::pair<int, std::filesystem::path>> modelFilepaths;

  switch (dof) {
    default:
    case 5: {
      modelFilepaths.emplace_back(0, "assets/2.obj");
      modelFilepaths.emplace_back(1, "assets/3.obj");
      modelFilepaths.emplace_back(2, "assets/4.obj");
      modelFilepaths.emplace_back(3, "assets/5.obj");
      modelFilepaths.emplace_back(4, "assets/6.obj");
      break;
    }
    case 3: {
      modelFilepaths.emplace_back(0, "assets/2.obj");
      modelFilepaths.emplace_back(1, "assets/3.obj");
      modelFilepaths.emplace_back(2, "assets/4e.obj");
      break;
    }
  }

  for (auto& [i, modelFilepath] : modelFilepaths) {
    osg::ref_ptr transform = jointTransforms.emplace_back(new osg::MatrixTransform());

    // osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(dhcParameters, i);
    // matrix.transpose(matrix);

    // transform->setMatrix(matrix);

    // Add axis at the joint origin
    transform->addChild(ikc::createScreenScaleAxisNode(64.4f));

    // Add an RGB axis label positioned slightly at the tip of each axis line
    const std::string xAxisLabel = std::format("X{0:}", i + 1);
    const std::string yAxisLabel = std::format("Y{0:}", i + 1);
    const std::string zAxisLabel = std::format("Z{0:}", i + 1);

    const osg::Vec4f xAxisColor(1.0f, 0.0f, 0.0f, 1.0f);
    const osg::Vec4f yAxisColor(0.0f, 1.0f, 0.0f, 1.0f);
    const osg::Vec4f zAxisColor(0.0f, 0.0f, 1.0f, 1.0f);

    const osg::Vec3f xLocalPosition(64.f, 0.f, 0.f);
    const osg::Vec3f yLocalPosition(0.f, 64.f, 0.f);
    const osg::Vec3f zLocalPosition(0.f, 0.f, 64.f);

    transform->addChild(ikc::createAxisLabel(xAxisLabel, xAxisColor, xLocalPosition));
    transform->addChild(ikc::createAxisLabel(yAxisLabel, yAxisColor, yLocalPosition));
    transform->addChild(ikc::createAxisLabel(zAxisLabel, zAxisColor, zLocalPosition));

    // load the link's model from file
    osg::ref_ptr<osg::Node> linkModel = osgDB::readNodeFile(modelFilepath.generic_string());
    transform->addChild(linkModel);

    osg::Geode* capsuleGeode = new osg::Geode;
    osg::Capsule* capsule =
        new osg::Capsule(osg::Vec3(0, 0, 0), DhcParameters::capsuleRadii.at(i), DhcParameters::capsuleHeights.at(i));

    capsule->setRotation(DhcParameters::capsuleRotations.at(i));
    capsule->setCenter(DhcParameters::capsuleCenters.at(i));
    osg::ShapeDrawable* capsuleDrawable = new osg::ShapeDrawable(capsule);
    capsuleDrawable->setColor(DhcParameters::capsuleColors.at(i));
    capsuleGeode->addDrawable(capsuleDrawable);

    // Disable lighting for clear axes colors
    auto stateSet = capsuleGeode->getOrCreateStateSet();

    stateSet->setMode(GL_BLEND, osg::StateAttribute::ON);
    stateSet->setRenderingHint(osg::StateSet::TRANSPARENT_BIN);

    auto blendFunc = new osg::BlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    stateSet->setAttributeAndModes(blendFunc, osg::StateAttribute::ON);

    auto material = new osg::Material();
    material->setColorMode(osg::Material::DIFFUSE);
    material->setDiffuse(osg::Material::FRONT_AND_BACK, DhcParameters::capsuleColors.at(i));
    stateSet->setAttributeAndModes(material, osg::StateAttribute::ON);

    auto depth = new osg::Depth();
    depth->setWriteMask(false);
    stateSet->setAttributeAndModes(depth, osg::StateAttribute::ON);

    transform->addChild(capsuleGeode);

    transformGroup->addChild(transform.get());
  }

  root->addChild(transformGroup);

  {
    // 2. Create a red box to indicate the goal position
    goalTransform = new osg::MatrixTransform;

    osg::Geode* boxGeode = new osg::Geode;
    osg::Box* box = new osg::Box(osg::Vec3(), 5.f);
    osg::ShapeDrawable* boxDrawable = new osg::ShapeDrawable(box);
    boxDrawable->setColor(osg::Vec4(1.f, 0.f, 0.f, 1.0f));
    boxGeode->addDrawable(boxDrawable);

    // Disable lighting for clear axes colors
    auto stateSet = boxGeode->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

    // Disable depth testing so it renders over other objects
    stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    // Ensure it renders after the main scene by placing it in a higher render bin
    stateSet->setRenderBinDetails(10, "RenderBin");

    goalTransform->addChild(boxGeode);

    root->addChild(goalTransform);
  }

  {
    // 3. Create a green box to indicate the start position
    startTransform = new osg::MatrixTransform;

    osg::Geode* boxGeode = new osg::Geode;
    osg::Box* box = new osg::Box(osg::Vec3(), 5.f);
    osg::ShapeDrawable* boxDrawable = new osg::ShapeDrawable(box);
    boxDrawable->setColor(osg::Vec4(0.f, 1.f, 0.f, 1.0f));
    boxGeode->addDrawable(boxDrawable);

    // Disable lighting for clear axes colors
    auto stateSet = boxGeode->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

    // Disable depth testing so it renders over other objects
    stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    // Ensure it renders after the main scene by placing it in a higher render bin
    stateSet->setRenderBinDetails(10, "RenderBin");

    startTransform->addChild(boxGeode);

    root->addChild(startTransform);
  }

  {
    // 4. create a magenta sphere to indicate the wrist's center
    wristCenterTransform = new osg::MatrixTransform;

    osg::Geode* sphereGeode = new osg::Geode;
    osg::Sphere* sphere = new osg::Sphere(osg::Vec3(), 5.f);
    osg::ShapeDrawable* sphereDrawable = new osg::ShapeDrawable(sphere);

    sphereDrawable->setColor(osg::Vec4(1.f, 0.f, 1.0f, 1.0f));
    sphereGeode->addDrawable(sphereDrawable);

    // Disable lighting for clear axes colors
    auto stateSet = sphereGeode->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

    // Disable depth testing so it renders over other objects
    stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    // Ensure it renders after the main scene by placing it in a higher render bin
    stateSet->setRenderBinDetails(10, "RenderBin");

    wristCenterTransform->addChild(sphereGeode);

    root->addChild(wristCenterTransform);
  }

  {
    // 5. create a box to indicate the base of the manipulator
    osg::Geode* floorGeode = new osg::Geode();
    osg::Box* floorBox = new osg::Box(osg::Vec3(0.0f, 0.0f, -37.f / 2.f - 104.40f), 140.f, 215.0f, 37.0f);

    osg::ShapeDrawable* floorSD = new osg::ShapeDrawable(floorBox);

    floorSD->setColor(osg::Vec4(0.3f, 0.3f, 0.35f, 1.0f));
    floorGeode->addDrawable(floorSD);

    root->addChild(floorGeode);
  }

  std::initializer_list<std::tuple<osg::Vec3, float, float>> items{
      {osg::Vec3(200, -200, 0), 100.f, 100.f},
      {osg::Vec3(200, 200, 0), 100.f, 100.f},
      {osg::Vec3(-200, 200, 0), 100.f, 100.f},
      {osg::Vec3(-200, -200, 0), 100.f, 100.f},
  };

  for (auto&& [pos, radius, height] : items) {
    // obstacles
    osg::Geode* capsuleGeode = new osg::Geode;
    osg::ref_ptr<osg::Capsule> capsule(new osg::Capsule(pos, radius, height));

    capsule->setRotation(osg::Quat(osg::DegreesToRadians(90.f), osg::Vec3(0.f, 0.f, 0.f)));
    osg::ShapeDrawable* capsuleDrawable = new osg::ShapeDrawable(capsule);
    capsuleDrawable->setColor(osg::Vec4(0.3f, 0.3f, 0.3f, 1));
    capsuleGeode->addDrawable(capsuleDrawable);

    root->addChild(capsuleGeode);
  }
}

void ManipulatorScene::applyConfiguration(const DhcParameters* dhcParameters) noexcept {
  // 1. update joint/link transform matrices
  for (int i = 0; i < jointTransforms.size(); ++i) {
    auto& transform = jointTransforms.at(i);

    osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(*dhcParameters, i);
    matrix.transpose(matrix);

    transform->setMatrix(matrix);
  }
}

void ManipulatorScene::applyGoalPosition(osg::Vec3 position) noexcept {
  // 2. update goal position (sphere)
  osg::Matrix mat = osg::Matrix::identity();
  mat.makeTranslate(position);

  goalTransform->setMatrix(mat);
}

void ManipulatorScene::applyStartPosition(osg::Vec3 position) noexcept {
  // 2. update goal position (sphere)
  osg::Matrix mat = osg::Matrix::identity();
  mat.makeTranslate(position);

  startTransform->setMatrix(mat);
}

void ManipulatorScene::applyWristCenter(osg::Vec3 position) noexcept {
  // 3. update wrist center (sphere)
  osg::Matrix mat = osg::Matrix::identity();
  mat.makeTranslate(position);

  wristCenterTransform->setMatrix(mat);
}
}  // namespace ikc