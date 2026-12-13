#pragma once

#include "bending/application/FlatPattern.h"

namespace bending::application {
struct DxfExportReference {
    std::filesystem::path path;
    bool includeBends = true;
    std::string bendLayer;
    int bendColor = 1;
    int bendMarkCount = 0; // Zero preserves the original continuous bend lines.
    std::optional<double> bendNotchDiameterMm = std::nullopt;
    bool nominalCircleHoles = false;
};

// Numerical cut geometry for the DXF workflow only. No CAD shape or simulation state.
struct ProjectDxf {
    FlatPatternPtr flat;
    std::optional<DxfExportReference> exported;
};
} // namespace bending::application
