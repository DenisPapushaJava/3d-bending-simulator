#pragma once

#include "bending/application/FlatCutProfile.h"
#include <stop_token>

namespace bending::cad {
// A nominal circle must agree with the entire verified developed contour,
// including the interiors of its chord and arc segments.
[[nodiscard]] bool verifiedBendRadiusCircles(const application::FlatCutProfile &, double tolerance,
                                             std::stop_token);
} // namespace bending::cad
