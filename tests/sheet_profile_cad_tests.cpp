#include "bending/cad/BendingDrawingBuilder.h"
#include "bending/cad/FlatPatternBuilder.h"
#include "bending/cad/SheetProfileBuilder.h"
#include "bending/cad/SingleBendPreviewBuilder.h"
#include "bending/cad/StepImporter.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace {
using namespace bending;

void require(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}

bool close(double a, double b) {
    return std::abs(a - b) < 1.e-5;
}

application::DocumentPtr build(const core::SheetProfile &profile) {
    const auto imported = cad::SheetProfileBuilder{}.build(profile, "drawn-profile.step", {}, {});
    if (const auto *error = std::get_if<application::ImportError>(&imported))
        throw std::runtime_error(error->detail);
    const auto document = application::resultDocument(imported);
    require(document && document->metadata().sheetProfile == profile,
            "The document must retain the editable geometry recipe");
    require(!document->sourceStep().empty(), "The file must be self-contained native geometry");
    require(document->metadata().bendAnalysis.bends.size() == profile.bends.size(),
            "The ordinary recognition pipeline must identify every generated bend");
    const auto thickness = application::suggestThickness(document->metadata().thickness);
    require(thickness && close(*thickness, profile.thicknessMm),
            "The ordinary recognition pipeline must identify the drawn thickness");
    return document;
}

const core::UnfoldSettings unfold{core::SheetMaterial::MildSteel, .5, 1};

void checkPreview(const application::DocumentPtr &document, std::size_t activeBend) {
    const auto &bends = document->metadata().bendAnalysis.bends;
    const auto &bend = bends.at(activeBend);
    const auto preview = cad::SingleBendPreviewBuilder{}.build(
        document, activeBend, {bend.angleRadians, bend.innerRadiusMm}, false, {});
    if (const auto *error = std::get_if<application::BendPreviewError>(&preview))
        throw std::runtime_error(error->detail);
    const auto &frames = std::get<application::BendPreviewPtr>(preview);
    require(frames && frames->frameCount() > 1 && frames->otherFormedBends() == bends.size() - 1,
            "The normal geometric simulation must move the requested bend of the drawn profile");
}

void checkAngle() {
    const core::SheetProfile profile{2., 300., {40., 30.}, {{90., true, 2.}}};
    const auto document = build(profile);
    const auto flat = cad::FlatPatternBuilder{}.build(document, {unfold, {}}, {});
    if (const auto *error = std::get_if<application::FlatPatternError>(&flat))
        throw std::runtime_error(error->detail);
    const auto &info = std::get<application::FlatPatternPtr>(flat)->info();
    const auto &extent = info.bounds.maximum;
    require(close(std::min(extent.x, extent.y), 62. + 3. * std::numbers::pi / 2.) &&
                close(std::max(extent.x, extent.y), 300.) && info.cutProfile &&
                info.cutProfile->loops.size() == 1 && info.bends.size() == 1,
            "The generated angle must have its expected ordinary DXF contour and allowance");

    checkPreview(document, 0);

    auto changed = profile;
    changed.flangeMm.back() += 1.;
    const auto mismatched = cad::StepImporter{}.readBytes(std::string(document->sourceStep()),
                                                          "mismatch.step", {}, {}, changed);
    require(std::holds_alternative<cad::StepImportError>(mismatched),
            "A mismatching free-end dimension must not be attached as an editable recipe");
}

void checkDrawings() {
    const core::SheetProfile u{2., 240., {32., 75., 46.}, {{90., true, 2.}, {90., true, 3.}}};
    core::SheetProfile z{2., 240., {32., 75., 46.}, {{90., true, 2.}, {135., false, 3.}}};
    for (int shape = 0; shape < 3; ++shape) {
        if (shape == 2) {
            z.bends[0].turnLeft = false;
            z.bends[1].turnLeft = true;
        }
        const auto &profile = shape == 0 ? u : z;
        const auto document = build(profile);
        application::DrawingRequest request;
        request.unfoldSettings = unfold;
        const auto outcome = cad::BendingDrawingBuilder{}.build(document, request, {});
        if (const auto *error = std::get_if<application::DrawingError>(&outcome))
            throw std::runtime_error(error->detail);
        const auto drawing = std::get<application::BendingDrawingPtr>(outcome);
        require(
            drawing && drawing->flatPattern && drawing->bends.size() == 2 &&
                drawing->profiles.size() == 1,
            "The generated channel and both Z orientations must have ordinary dimensioned views");
        std::vector<double> dimensions;
        for (const auto &segment : drawing->profiles.front().segments)
            dimensions.push_back(segment.dimension.valueMm);
        std::sort(dimensions.begin(), dimensions.end());
        require(dimensions.size() == 3 && close(dimensions[0], 32.) && close(dimensions[1], 46.) &&
                    close(dimensions[2], 75.),
                "The ordinary drawing must recover the submitted outside flange dimensions");
        for (std::size_t i = 0; i < profile.bends.size(); ++i) {
            require(drawing->bends[i].interiorAngleRadians &&
                        close(*drawing->bends[i].interiorAngleRadians,
                              profile.bends[i].angleDeg * std::numbers::pi / 180.),
                    "The drawing angles must belong to the same bends as in the sketch");
        }
        if (shape == 2)
            checkPreview(document, 1);
    }
}
} // namespace

int main() {
    try {
        const auto plate = build({2., 200., {40.}, {}});
        require(plate->metadata().bendAnalysis.bends.empty(), "A plate has no bends");
        checkAngle();
        checkDrawings();
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
