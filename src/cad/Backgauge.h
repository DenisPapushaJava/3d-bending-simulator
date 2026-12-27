#pragma once
#include "CadPreview.h"
#include <gp_Dir.hxx>
#include <span>

namespace bending::cad {
class CadDocument;
struct SheetLayout;
struct BackgaugeRankingFace {
    std::size_t wall;
    std::array<gp_Pnt, 4> corners;
    gp_Dir outward;
};
// Optional source geometry for prioritizing a pose before checking its real skin.
std::vector<BackgaugeRankingFace> backgaugeRankingFaces(const CadDocument &, const SheetLayout &,
                                                        std::stop_token);
std::optional<core::GaugeReferenceKind> backgaugeContactRank(std::span<const BackgaugeRankingFace>,
                                                             std::span<const gp_Trsf> walls,
                                                             const gp_Trsf &machine,
                                                             const core::PressTools &,
                                                             double thicknessMm, std::stop_token);
// Proven invariant only for parallel bend axes. Unknown geometries return null.
std::optional<double> backgaugeInvariantSpan(const CadDocument &, std::stop_token);
std::optional<std::string>
backgaugeContactIssue(const PreviewFrame &, const core::BackgaugeSetup &, double thicknessMm,
                      double toolCentreZmm, double withdrawalMm, bool filledCutouts,
                      double toleranceMm, std::stop_token,
                      application::BackgaugeSearchStatistics * = nullptr);
// Shared post-processing of worker-owned frames. A sampled X withdrawal holds
// the contact frame fixed. No continuous movement/physical holding claim.
void prepareBackgauge(CadPreview &, double toleranceMm, std::stop_token,
                      application::BackgaugeSearchStatistics * = nullptr);
// Numerical working bounds only; also used after deferred search-frame meshing.
void expandBackgaugeEnvelope(CadPreview &);
// Error diagnostics contain a safe prefix and its first failed position only.
void truncateCollisionPreview(CadPreview &, std::size_t failedFrame);
} // namespace bending::cad
