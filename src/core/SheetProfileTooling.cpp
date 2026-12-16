#include "bending/core/SheetProfileTooling.h"

#include "bending/core/ToolSelection.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <tuple>

namespace bending::core {
namespace {

constexpr double lengthToleranceMm = 1e-5;
constexpr auto maximumGapMm = ToolSelectionRequest{}.maximumSegmentGapMm;

bool coversProfileLength(const ToolPreset &die, double lengthMm, std::size_t stateBudget) {
    if (!die.segments)
        return die.lengthMm + lengthToleranceMm >= lengthMm;

    double materialMm = 0;
    std::size_t pieces = 0;
    for (const auto &segment : *die.segments) {
        if (segment.shape != SegmentShape::Straight || !segment.quantity)
            continue;
        if (segment.lengthMm >= lengthMm)
            return true;
        materialMm += segment.lengthMm * segment.quantity;
        pieces += segment.quantity;
    }
    if (!pieces || materialMm + (pieces - 1) * maximumGapMm + lengthToleranceMm < lengthMm)
        return false;
    return planToolSegments(*die.segments, lengthMm, stateBudget, maximumGapMm).status ==
           SegmentPlanStatus::Complete;
}

} // namespace

std::vector<SheetProfileToolSuggestion>
sheetProfileToolOptions(const ToolCatalog &catalog, double thicknessMm, double lengthMm,
                        std::optional<double> minInternalAngleDeg, SheetMaterial material) {
    if (!std::isfinite(thicknessMm) || thicknessMm < .1 - 1e-9 || thicknessMm > 1000 ||
        !std::isfinite(lengthMm) || lengthMm < 1 || lengthMm > 100000 ||
        (minInternalAngleDeg && (!std::isfinite(*minInternalAngleDeg) ||
                                 *minInternalAngleDeg <= 0 || *minInternalAngleDeg >= 180)))
        return {};

    struct Candidate {
        std::size_t die;
        std::size_t groove;
        double score;
    };
    std::vector<Candidate> candidates;
    std::size_t stocked = 0;
    const double requestedAngle = minInternalAngleDeg.value_or(180.) * std::numbers::pi / 180.;
    const double referenceOpeningMm = referenceDieOpeningMm(thicknessMm);
    for (std::size_t dieIndex = 0; dieIndex < catalog.size(); ++dieIndex) {
        const auto &die = catalog[dieIndex];
        if (die.kind != ToolKind::Die || die.teaching || !die.parametersConfirmed)
            continue;
        const auto before = candidates.size();
        for (std::size_t i = 0; i < die.openingsMm.size(); ++i) {
            const auto openingMm = die.openingsMm[i];
            const auto groove = dieGroove(die, i);
            if (!groove || !(groove->angleRadians <= requestedAngle + 1e-12) ||
                !standardAirBendOpening(thicknessMm, openingMm))
                continue;
            candidates.push_back({dieIndex, i, std::abs(std::log(openingMm / referenceOpeningMm))});
        }
        if (die.segments && candidates.size() != before)
            ++stocked;
    }

    // Axial coverage is shared by every groove on the die. Limit work across stocked dies.
    const auto budget = 20'000 / std::max<std::size_t>(1, stocked);
    std::vector<std::optional<bool>> eligible(catalog.size());
    std::erase_if(candidates, [&](const auto &c) {
        auto &cached = eligible[c.die];
        if (!cached.has_value()) {
            const auto &die = catalog[c.die];
            cached = validToolPreset(die) && coversProfileLength(die, lengthMm, budget);
        }
        return !*cached;
    });
    std::sort(candidates.begin(), candidates.end(), [&](const auto &a, const auto &b) {
        return std::tie(a.score, catalog[a.die].id, a.groove) <
               std::tie(b.score, catalog[b.die].id, b.groove);
    });

    std::vector<SheetProfileToolSuggestion> options;
    options.reserve(candidates.size());
    for (const auto &c : candidates) {
        const auto &die = catalog[c.die];
        const auto openingMm = die.openingsMm[c.groove];
        // Bystronic's approximate relation for air bending mild steel.
        const auto radiusMm =
            material == SheetMaterial::MildSteel ? std::optional{.16 * openingMm} : std::nullopt;
        options.push_back(
            {die.id, die.manufacturer + " · " + die.code, c.groove, openingMm, radiusMm});
    }
    return options;
}

} // namespace bending::core
