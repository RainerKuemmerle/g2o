// g2o - General Graph Optimization
// Copyright (C) 2011 R. Kuemmerle, G. Grisetti, W. Burgard
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
// LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#ifndef G2O_CORE_MOVE_ONLY_MAP_H
#define G2O_CORE_MOVE_ONLY_MAP_H

namespace g2o {

/**
 * \brief A map which can be moved but not copied
 *
 * To be used if the mapped type cannot be copied, e.g., std::unique_ptr, and
 * the map itself is stored in a std::vector.
 *
 * The standard does not require that the move constructor of the maps is
 * noexcept, and it is not for MSVC. In this case std::vector copies the
 * elements while growing if std::is_copy_constructible is true. This holds for
 * any std::map independent of its mapped type, hence compiling fails when
 * instantiating the copy of the mapped type. Explicitly deleting the copy
 * constructor forces std::vector to move the elements.
 */
template <typename MapType>
class MoveOnlyMap : public MapType {
 public:
  MoveOnlyMap() = default;
  ~MoveOnlyMap() = default;
  MoveOnlyMap(MoveOnlyMap&&) = default;             // NOLINT
  MoveOnlyMap& operator=(MoveOnlyMap&&) = default;  // NOLINT
  MoveOnlyMap(const MoveOnlyMap&) = delete;
  MoveOnlyMap& operator=(const MoveOnlyMap&) = delete;
};

}  // namespace g2o

#endif
