#pragma once

#include <optional>
#include <span>
#include <stop_token>

class gp_Trsf;
class TopoDS_Shape;

namespace bending::application {
struct RecognizedBend;
}
namespace bending::cad {
struct SheetLayout;
struct SheetBendRegion;

struct AxialRange {
    double first;
    double last;
};

// The two ruled ends of a right-angle bend, with one smoothly joined cap.
struct CompoundTrimmedBendEnd {
    double switchAngle;
    AxialRange parent;
    AxialRange flange;
    bool splitHighEnd;
};

[[nodiscard]] std::optional<CompoundTrimmedBendEnd>
compoundTrimmedBendEnd(const SheetLayout &, const SheetBendRegion &, const gp_Trsf &toLocal,
                       const TopoDS_Shape &localSector,
                       std::span<const application::RecognizedBend> allBends, double radius,
                       double thickness, double tolerance, std::stop_token);
[[nodiscard]] TopoDS_Shape buildCompoundTrimmedSector(double radius, double center,
                                                      AxialRange parent, AxialRange flange,
                                                      const CompoundTrimmedBendEnd &,
                                                      double thickness, double tolerance,
                                                      std::stop_token);
} // namespace bending::cad
