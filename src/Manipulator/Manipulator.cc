#include "Manipulator/Manipulator.h"

#include <format>
#include <osg/AutoTransform>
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
#include "Manipulator/Solver/ElbowDownBehindSolver.h"
#include "Manipulator/Solver/ElbowDownFrontSolver.h"
#include "Manipulator/Solver/ElbowUpBehindSolver.h"
#include "Manipulator/Solver/ElbowUpFrontSolver.h"
#include "Manipulator/Utils.h"
#include "Manipulator/Validator/AngleValidator.h"
#include "Manipulator/Validator/ReachValidator.h"
#include "Utilities.h"

namespace ikc {
Manipulator::Manipulator() noexcept : root(new osg::Group()), transformGroup(new osg::Group()) {
  // solvers: 4 total
  solvers.emplace_back(new ikc::ElbowUpFrontSolver);
  solvers.emplace_back(new ikc::ElbowDownFrontSolver);
  solvers.emplace_back(new ikc::ElbowUpBehindSolver);
  solvers.emplace_back(new ikc::ElbowDownBehindSolver);

  // validator: 2 total
  validators.emplace_back(new ikc::AngleValidator);
  validators.emplace_back(new ikc::ReachValidator);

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
  for (int i = 0; i < 5; ++i) {
    osg::ref_ptr transform(new osg::MatrixTransform());
    jointTransforms.at(i) = transform;

    osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(dhcParameters, i);
    matrix.transpose(matrix);

    transform->setMatrix(matrix);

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
    osg::ref_ptr<osg::Node> linkModel = osgDB::readNodeFile(std::format("assets/{0:}.obj", i + 2));
    transform->addChild(linkModel);

    transformGroup->addChild(transform.get());
  }

  root->addChild(transformGroup);

  {
    // 2. Create a yellow sphere to indicate the goal position
    goalTransform = new osg::MatrixTransform;

    osg::Geode* sphereGeode = new osg::Geode;
    osg::Sphere* sphere = new osg::Sphere(osg::Vec3(), 5.f);
    osg::ShapeDrawable* sphereDrawable = new osg::ShapeDrawable(sphere);
    sphereDrawable->setColor(osg::Vec4(1.f, 1.f, 0.f, 1.0f));
    sphereGeode->addDrawable(sphereDrawable);

    // Disable lighting for clear axes colors
    auto stateSet = sphereGeode->getOrCreateStateSet();
    stateSet->setMode(GL_LIGHTING, osg::StateAttribute::OFF);

    // Disable depth testing so it renders over other objects
    stateSet->setMode(GL_DEPTH_TEST, osg::StateAttribute::OFF | osg::StateAttribute::OVERRIDE);
    // Ensure it renders after the main scene by placing it in a higher render bin
    stateSet->setRenderBinDetails(10, "RenderBin");

    goalTransform->addChild(sphereGeode);

    root->addChild(goalTransform);
  }

  {
    // 3. create a magenta sphere to indicate the wrist's center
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
    // 4. create a box to indicate the base of the manipulator
    osg::Geode* floorGeode = new osg::Geode();
    osg::Box* floorBox = new osg::Box(osg::Vec3(0.0f, 0.0f, -37.f / 2.f - 104.40f), 140.f, 215.0f, 37.0f);

    osg::ShapeDrawable* floorSD = new osg::ShapeDrawable(floorBox);

    floorSD->setColor(osg::Vec4(0.3f, 0.3f, 0.35f, 1.0f));
    floorGeode->addDrawable(floorSD);

    root->addChild(floorGeode);
  }
}

void Manipulator::applySolution() noexcept {
  if (!solutions.empty()) {
    activeSolutionIndex = std::clamp<int>(activeSolutionIndex, 0, std::ssize(solutions) - 1);
    if (auto& solution = solutions.at(activeSolutionIndex); solution->valid || true) {
      const auto& angles = solution->jointAngles;
      std::copy(angles.cbegin(), angles.cend(), dhcParameters.jointAngles.begin());

      wristCenter = solution->wristCenter;
    }
  }
}

void Manipulator::reconfigure() noexcept {
  applySolution();

  {
    // 1. update joint/link transform matrices
    for (int i = 0; i < 5; ++i) {
      auto& transform = jointTransforms.at(i);

      osg::Matrix matrix = ikc::utils::computeCumulativeHomogenousMatrix(dhcParameters, i);
      matrix.transpose(matrix);

      transform->setMatrix(matrix);
    }
  }

  {
    // 2. update goal position (sphere)
    osg::Matrix mat = osg::Matrix::identity();

    const auto gx = goal.goalX;
    const auto gy = goal.goalY;
    const auto gz = goal.goalZ;

    mat.makeTranslate(osg::Vec3(gx, gy, gz));

    goalTransform->setMatrix(mat);
  }

  {
    // 3. update wrist center (sphere)
    osg::Matrix mat = osg::Matrix::identity();
    mat.makeTranslate(wristCenter);

    wristCenterTransform->setMatrix(mat);
  }
}

ikc::KeyFrame Manipulator::keyframe() const noexcept {
  ikc::KeyFrame output;

  std::copy(dhcParameters.jointAngles.begin(), dhcParameters.jointAngles.end(), output.jointAngles.begin());

  output.timepoint = std::chrono::steady_clock::now();

  return output;
}
}  // namespace ikc