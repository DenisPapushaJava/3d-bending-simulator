#pragma once
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <functional>
#include <gp_Pnt.hxx>
#include <memory>
#include <stdexcept>
#include <stop_token>

namespace bending::cad {
class TrimmedBendError : public std::runtime_error {
  public:
    using std::runtime_error::runtime_error;
};
// Preparation for repeated simulation frames on the same verified source sector.
class TrimmedBendMotion {
  public:
    TrimmedBendMotion(const TopoDS_Shape &, double tolerance, std::stop_token);
    [[nodiscard]] TopoDS_Shape map(const std::function<gp_Pnt(gp_Pnt)> &, double scale,
                                   TopoDS_Face *inner = nullptr, std::stop_token stop = {},
                                   bool *nonRadialEnd = nullptr) const;
    [[nodiscard]] TopoDS_Shape rebuildForUnfoldCheck(std::stop_token, bool &nonRadialEnd) const;

  private:
    struct Data;
    std::shared_ptr<const Data> data_;
};
// Rebuild ruled/planar compound ends from their actual cylindrical boundaries.
// The caller verifies the original reconstruction before publishing any motion.
// Optional nonRadialEnd identifies the new geometry class; it is not a proof.
TopoDS_Shape mapTrimmedBend(const TopoDS_Shape &, const std::function<gp_Pnt(gp_Pnt)> &,
                            double angleScale, double tolerance, TopoDS_Face *inner = nullptr,
                            std::stop_token stop = {}, bool *nonRadialEnd = nullptr);
// Identity reconstruction used only to check an unfolded stock. The caller
// must compare the returned solid with the actual source sector in both directions.
TopoDS_Shape rebuildTrimmedBendForUnfoldCheck(const TopoDS_Shape &, double tolerance,
                                              std::stop_token stop, bool &nonRadialEnd);
// Presentation only: map the complete inner skin without rebuilding the caps.
TopoDS_Face flattenTrimmedBendSkin(const TopoDS_Shape &, const std::function<gp_Pnt(gp_Pnt)> &,
                                   double tolerance, std::stop_token stop);
TopoDS_Face flattenBendCylinderFace(const TopoDS_Face &, const std::function<gp_Pnt(gp_Pnt)> &,
                                    double tolerance, std::stop_token stop);
} // namespace bending::cad
