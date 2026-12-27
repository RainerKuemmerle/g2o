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

// Minimal compatibility shim to replace QGLViewer with QOpenGLWidget
#ifndef G2O_QGLVIEWER_SHIM_H
#define G2O_QGLVIEWER_SHIM_H

#include <QColor>
#include <QImage>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPoint>
#include <QString>
#include <QSurfaceFormat>
#include <Qt>

#include "g2o/apps/g2o_viewer/camera.h"

class QMouseEvent;
class QWheelEvent;
class QKeyEvent;

namespace g2o::viewer {

class QGLViewerShim : public QOpenGLWidget, protected QOpenGLFunctions {
  Q_OBJECT

 public:
  explicit QGLViewerShim(QWidget* parent = nullptr);
  ~QGLViewerShim() override;

  // QGLViewer-like API used by g2o viewers
  virtual void draw();
  virtual void init();

  [[nodiscard]] const Camera& camera() const { return camera_; }
  void setCamera(const Camera& cam);

  void saveSnapshot(const QString& filename);
  void saveSnapshot(const QString& filename, bool /*includeAlpha*/);
  void setSnapshotFormat(const QString& /*fmt*/) {}
  void setSnapshotQuality(int /*q*/) {}
  // legacy QGLViewer convenience methods (stubs)

 public Q_SLOTS:  // NOLINT
  void setAxisIsDrawn(bool draw);
  void setBackgroundColor(const QColor& c);
  void saveStateToFile(const QString& name);
  void restoreStateFromFile(const QString& name);

 protected:
  // QOpenGLWidget overrides
  void initializeGL() override;
  void paintGL() override;
  void resizeGL(int w, int h) override;

  // draw world axes at origin when enabled
  void drawAxis();

  // Input events to provide basic camera interaction (rotate/translate/zoom)
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;

 private:
  Camera camera_;
  // State file path is passed per-call to save/restore methods.
  // Simple orbit-style camera state
  QPoint lastMousePos_;
  bool leftPressed_ = false;
  bool middlePressed_ = false;
  bool rightPressed_ = false;
  int viewportW_ = 640;
  int viewportH_ = 480;
  QColor backgroundColor_ = Qt::black;
  bool axisIsDrawn_ = false;
};

}  // namespace g2o::viewer

#endif  // G2O_QGLVIEWER_SHIM_H
