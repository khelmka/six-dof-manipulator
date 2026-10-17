#pragma once

#include <osg/Node>

namespace ikc {
osg::Node* createAxisLabel(const std::string& labelStr, const osg::Vec4& color, const osg::Vec3& pos) noexcept;
// Helper to create an RGB coordinate axis node (X=Red, Y=Green, Z=Blue)
osg::Node* createAxisNode(float size = 0.5f) noexcept;
osg::Node* createScreenScaleAxisNode(float baseSize = 0.4f) noexcept;
}  // namespace ikc
