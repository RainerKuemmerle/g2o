// g2o - General Graph Optimization
// Copyright (C) 2011 R. Kuemmerle, G. Grisetti, W. Burgard
//
// This file is part of g2o.
//
// g2o is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// g2o is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with g2o.  If not, see <http://www.gnu.org/licenses/>.

#ifndef G2O_VIEWER_CAMERA_H
#define G2O_VIEWER_CAMERA_H

#include <QQuaternion>
#include <QVector3D>
#include <cmath>

namespace g2o::viewer {

using Vec = QVector3D;

/**
 * \brief Camera looking from a position at a target
 *
 * The up vector does not have to be orthogonal to the viewing direction.
 * right() and up() provide the orthonormal axes of the view.
 */
class Camera {
 public:
  Camera() = default;
  virtual ~Camera() = default;
  virtual void setPosition(const Vec& p) { pos_ = p; }
  [[nodiscard]] virtual Vec position() const { return pos_; }
  virtual void setZNear(float v) { zNear_ = v; }
  virtual void setZFar(float v) { zFar_ = v; }
  [[nodiscard]] virtual float zNear() const { return zNear_; }
  [[nodiscard]] virtual float zFar() const { return zFar_; }
  virtual void setUpVector(const Vec& v) { up_ = v; }
  [[nodiscard]] virtual Vec upVector() const { return up_; }
  virtual void setTarget(const Vec& t) { target_ = t; }
  [[nodiscard]] virtual Vec target() const { return target_; }
  [[nodiscard]] virtual float distance() const {
    float dist = (pos_ - target_).length();
    if (dist < 1e-6F) dist = 1.0F;
    return dist;
  }
  virtual void setDistance(float newDist) {
    const Vec tgt = target_;
    Vec v = pos_ - tgt;
    float dist = distance();
    if (dist > 1e-6F)
      v *= (newDist / dist);
    else
      v = Vec(0, 0, -newDist);
    pos_ = tgt + v;
  }
  virtual void lookAt(const Vec& /*v*/) {}

  //! unit vector pointing from the target to the camera
  [[nodiscard]] Vec backward() const {
    const Vec v = pos_ - target_;
    const float len = v.length();
    return len > 1e-6F ? v / len : Vec(0, 0, 1);
  }

  //! unit vector pointing to the right in the view
  [[nodiscard]] Vec right() const {
    const Vec back = backward();
    const Vec side = Vec::crossProduct(up_.normalized(), back);
    const float len = side.length();
    if (len > 1e-4F) return side / len;
    // The up vector is zero or parallel to the viewing direction: any axis
    // which is not parallel to the viewing direction is fine
    const Vec other = std::abs(back.y()) < 0.9F ? Vec(0, 1, 0) : Vec(0, 0, -1);
    return Vec::crossProduct(other, back).normalized();
  }

  //! unit vector pointing upwards in the view
  [[nodiscard]] Vec up() const {
    return Vec::crossProduct(backward(), right()).normalized();
  }

  /**
   * Rotate the camera around the target. The axes of the rotation are the ones
   * of the current view. Hence, there is no gimbal lock, as there would be for
   * an axis which is fixed in the world.
   * @param yawDeg angle around up(), positive moves the camera to the right
   * @param pitchDeg angle around right(), positive moves the camera downwards
   */
  void rotateAroundTarget(float yawDeg, float pitchDeg) {
    const Vec upAxis = up();
    const QQuaternion q = QQuaternion::fromAxisAndAngle(upAxis, yawDeg) *
                          QQuaternion::fromAxisAndAngle(right(), pitchDeg);
    const Vec newBackward = q.rotatedVector(backward()).normalized();
    pos_ = target_ + newBackward * distance();
    up_ = q.rotatedVector(upAxis);
    // avoid accumulating rounding errors
    up_ = up();
  }

 private:
  Vec pos_ = Vec(0, 0, 10);
  Vec up_ = Vec(0, 1, 0);
  Vec target_ = Vec(0, 0, 0);
  float zNear_ = 0.1F;
  float zFar_ = 1000.0F;
};

}  // namespace g2o::viewer

#endif  // G2O_VIEWER_CAMERA_H
