#pragma once

#include "detail/registry.h"
#include "g2opy.h"

#include "g2o/types/slam3d/parameter_camera.h"
#include "g2o/types/slam3d/parameter_se3_offset.h"

namespace g2o {

inline void declareSalm3dParameter(detail::Registry& registry) {
  py::class_<ParameterSE3Offset, Parameter>(registry.mod(),
                                            "ParameterSE3Offset")
      .def(py::init<>())

      .def("set_param", &ParameterSE3Offset::setParam)
      .def("set_param_data", &ParameterSE3Offset::setParameterData)
      .def("param", &ParameterSE3Offset::param)
      .def("inverse_offset", &ParameterSE3Offset::inverseOffset);

  // class G2O_TYPES_SLAM3D_API CacheSE3Offset: public Cache
  // class G2O_TYPES_SLAM3D_API CacheSE3OffsetDrawAction: public DrawAction

  py::class_<CameraWithOffset>(registry.mod(), "CameraWithOffset")
      .def(py::init<>())
      .def(py::init<const Isometry3&, double, double, double, double>(),
           "offset"_a, "fx"_a, "fy"_a, "cx"_a, "cy"_a)
      .def("kcam", &CameraWithOffset::Kcam)
      .def("set_kcam", &CameraWithOffset::setKcam, "fx"_a, "fy"_a, "cx"_a,
           "cy"_a)
      .def("inv_kcam", &CameraWithOffset::invKcam)
      .def("offset",
           [](const CameraWithOffset& self) -> Isometry3 {
             return self.offset();
           })
      .def("set_offset", &CameraWithOffset::setOffset, "offset"_a);

  py::class_<ParameterCamera, Parameter>(registry.mod(), "ParameterCamera")
      .def(py::init<>())
      .def("set_param", &ParameterCamera::setParam)
      .def("param", &ParameterCamera::param);

  // class G2O_TYPES_SLAM3D_API CacheCamera: public CacheSE3Offset
  // class G2O_TYPES_SLAM3D_API CacheCameraDrawAction: public DrawAction
}

}  // namespace g2o
