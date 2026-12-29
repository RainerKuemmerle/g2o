#include "py_types_icp.h"

#include <string>

#include "detail/registry.h"
#include "g2opy.h"

#include "g2o/core/factory.h"
#include "g2o/types/icp/types_icp.h"

G2O_USE_TYPE_GROUP(icp)

namespace g2o {

void declareTypesICP(detail::Registry& registry) {
  py::class_<EdgeGICP>(registry.mod(), "EdgeGICP")
      .def(py::init<>())

      .def("make_rot0", &EdgeGICP::makeRot0, "set up rotation matrix for pos0")
      .def("make_rot1", &EdgeGICP::makeRot1, "set up rotation matrix for pos1")

      .def("prec0", &EdgeGICP::prec0, "e"_a,
           "returns a precision matrix for point-plane")
      .def("prec1", &EdgeGICP::prec1, "e"_a,
           "returns a precision matrix for point-plane")

      .def("cov0", &EdgeGICP::cov0, "e"_a,
           "return a covariance matrix for plane-plane")
      .def("cov1", &EdgeGICP::cov1, "e"_a,
           "return a covariance matrix for plane-plane")

      // point positions
      .def_rw("pos0", &EdgeGICP::pos0)
      .def_rw("pos1", &EdgeGICP::pos1)
      // unit normals
      .def_rw("normal0", &EdgeGICP::normal0)
      .def_rw("normal1", &EdgeGICP::normal1)
      // rotation matrix for normal
      .def_rw("R0", &EdgeGICP::R0)
      .def_rw("R1", &EdgeGICP::R1);

  registry.registerEdgeFixed<EdgeVVGicp>("EdgeVVGicp")
      .def_rw("pl_pl", &EdgeVVGicp::pl_pl)
      .def_rw("cov0", &EdgeVVGicp::cov0)
      .def_rw("cov1", &EdgeVVGicp::cov1);

  registry.registerVertex<VertexSCam>("VertexSCam")
      .def("oplus_impl",
           [](VertexSCam& v, const VectorX& update) {
             if (update.size() != v.dimension()) {
               const std::string msg =
                   "update has size " + std::to_string(update.size()) +
                   ", expected " + std::to_string(v.dimension());
               throw py::value_error(msg.c_str());
             }
             const VectorX::MapType updateMap(
                 const_cast<double*>(update.data()), update.size());
             v.oplus(updateMap);
           })

      .def_static("transform_w2f", &VertexSCam::transformW2F, "m"_a, "trans"_a,
                  "qrot"_a)  // (Eigen::Matrix<double,3,4>&, const
                             // Eigen::Vector3d&, const Eigen::Quaterniond&) ->
      .def_static("transform_f2w", &VertexSCam::transformF2W, "m"_a, "trans"_a,
                  "qrot"_a)  // (Eigen::Matrix<double,3,4>&, const
                             // Eigen::Vector3d&, const Eigen::Quaterniond&) ->

      .def_static("set_cam", &VertexSCam::setKcam, "fx"_a, "fy"_a, "cx"_a,
                  "cy"_a, "tx"_a, "set up camera matrix")

      .def("set_transform", &VertexSCam::setTransform,
           "set transform from world to cam coords")  // () -> void

      .def("set_projection", &VertexSCam::setProjection,
           "Set up world-to-image projection matrix (w2i), assumes camera "
           "parameters are "
           "filled.")  // () -> void

      .def("set_derivative", &VertexSCam::setDr,
           "sets angle derivatives")  // () -> void
      .def("set_dr", &VertexSCam::setDr, "sets angle derivatives")

      .def("set_all", &VertexSCam::setAll, "set all aux transforms")

      //.def("map_point", &VertexSCam::mapPoint,
      //        "res"_a, "pt3"_a,
      //        "calculate stereo projection")   // (Vector3&, const Vector3&)
      //        ->
      .def("map_point",
           [](VertexSCam& cam, const Vector3& point) {
             Vector3 res;
             cam.mapPoint(res, point);
             return res;
           })

      // camera matrix and stereo baseline
      .def_rw_static("Kcam", &VertexSCam::kcam_)
      .def_rw_static("baseline", &VertexSCam::baseline_)

      // transformations
      .def_rw("w2n",
              &VertexSCam::w2n)  // transform from world to node coordinates
      .def_rw("w2i",
              &VertexSCam::w2i)  // transform from world to image coordinates

      // Derivatives of the rotation matrix transpose wrt quaternion xyz, used
      // for calculating Jacobian wrt pose of a projection.
      .def_rw("dRdx", &VertexSCam::dRdx)
      .def_rw("dRdy", &VertexSCam::dRdy)
      .def_rw("dRdz", &VertexSCam::dRdz);

  registry.registerEdgeFixed<EdgeXyzVsc>("EdgeXyzVsc");

  registry.registerEdgeFixed<EdgeVVGicpSCam>("EdgeVVGicpSCam")
      .def_rw("pl_pl", &EdgeVVGicpSCam::pl_pl)
      .def_rw("cov0", &EdgeVVGicpSCam::cov0)
      .def_rw("cov1", &EdgeVVGicpSCam::cov1);
}

}  // namespace g2o
