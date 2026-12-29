#pragma once

#include "vectors/core/handle.hpp"

namespace vectors {

/// Tag type for body handles; kept as a distinct type from ShapeTag.
struct BodyTag {};

/// Tag type for shape handles; kept as a distinct type from BodyTag.
struct ShapeTag {};

/// Tag type for joint handles; kept as a distinct type from body and shape tags.
struct JointTag {};

using BodyId = Handle<BodyTag>;
using ShapeId = Handle<ShapeTag>;
using JointId = Handle<JointTag>;

} // namespace vectors
