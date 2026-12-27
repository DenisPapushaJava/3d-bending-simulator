#include "bending/core/SheetProfile.h"
#include "bending/core/SheetProfileTooling.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace {
using namespace bending::core;

void require(bool condition, const char *message) {
    if (!condition)
        throw std::runtime_error(message);
}

bool close(double a, double b) {
    return std::abs(a - b) < 1.e-7;
}

double distance(ProfilePoint a, ProfilePoint b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}

void screenGeometry() {
    const SheetProfile angle{2., 300., {40., 30.}, {{90., true, 2.}}};
    const auto result = buildSheetProfile(angle);
    const auto *shape = std::get_if<SheetProfileGeometry>(&result);
    require(shape && shape->boundary.size() == 8 && shape->bendCentres.size() == 1,
            "The angle must contain two straight walls, concentric arcs and square tips");
    require(close(shape->bendCentres[0].x, 36.) && close(shape->bendCentres[0].y, 3.),
            "The axis must use the outside setback and the actual mid-thickness radius");
    require(close(distance(shape->boundary[0].start, shape->boundary[0].end), 36.) &&
                close(distance(shape->boundary[2].start, shape->boundary[2].end), 26.) &&
                close(distance(shape->boundary[1].arcMiddle.value(), shape->bendCentres[0]), 4.) &&
                close(distance(shape->boundary[5].arcMiddle.value(), shape->bendCentres[0]), 2.),
            "The profile must retain the straight lengths and true outside and inside radii");
    require(close(shape->areaMm2, 2. * (36. + 26. + 3. * std::numbers::pi / 2.)),
            "Cross-section area must include the actual bend material");
    for (std::size_t i = 0; i < shape->boundary.size(); ++i)
        require(close(distance(shape->boundary[i].end,
                               shape->boundary[(i + 1) % shape->boundary.size()].start),
                      0.),
                "The numeric contour must close in traversal order");

    SheetProfile stepped{2., 300., {30., 50., 40.}, {{90., true, 2.}, {90., false, 4.}}};
    for (bool mirror : {false, true}) {
        stepped.bends[0].turnLeft = !mirror;
        stepped.bends[1].turnLeft = mirror;
        const auto z = std::get<SheetProfileGeometry>(buildSheetProfile(stepped));
        const auto &middle = z.outsideDimensions[1];
        require(close(std::abs(middle[0].y - middle[1].y), 50.) &&
                    close(std::abs(middle[0].x - middle[1].x), 2.),
                "Reversing the bends must keep the middle outside length projected along its wall");
    }

    const auto plate = std::get<SheetProfileGeometry>(buildSheetProfile({2., 300., {30.}, {}}));
    require(plate.boundary.size() == 4 && close(plate.areaMm2, 60.),
            "A single straight profile must be an ordinary plate");
}

void invalidGeometry() {
    const SheetProfile tight{2., 300., {3., 30.}, {{90., true, 2.}}};
    const auto tooShort = std::get<SheetProfileError>(buildSheetProfile(tight));
    require(tooShort.code == SheetProfileErrorCode::ShortFlange && tooShort.index == 0,
            "A radius that consumes a flange must report the affected flange");

    auto invalid = tight;
    invalid.bends[0].angleDeg = std::numeric_limits<double>::quiet_NaN();
    const auto badAngle = std::get<SheetProfileError>(buildSheetProfile(invalid));
    require(badAngle.code == SheetProfileErrorCode::InvalidBend && badAngle.index == 0,
            "A non-finite bend must fail before geometry generation");

    SheetProfile overlap{
        2., 300., {40., 40., 40., 40., 30.}, std::vector<SheetProfileBend>(4, {90., true, 2.})};
    const auto crossing = std::get<SheetProfileError>(buildSheetProfile(overlap));
    require(crossing.code == SheetProfileErrorCode::Intersection && crossing.intersectingElements,
            "An intersecting boundary must report the elements that cross");
    const auto [flange, bend] = *crossing.intersectingElements;
    require(flange.kind == SheetProfileElementKind::Flange && flange.index == 0 &&
                bend.kind == SheetProfileElementKind::Bend && bend.index == 3,
            "Analytic lines and arcs must keep their owning flange or bend");

    SheetProfile channel{
        2., 300., {60., 40., 45., 40.}, std::vector<SheetProfileBend>(3, {90., true, 2.})};
    const auto blocked = std::get<SheetProfileError>(buildSheetProfile(channel));
    require(blocked.code == SheetProfileErrorCode::Intersection && blocked.intersectingElements,
            "An extension too long for a channel must report the two blocking flanges");
    const auto [first, last] = *blocked.intersectingElements;
    require(first.kind == SheetProfileElementKind::Flange && first.index == 0 &&
                last.kind == SheetProfileElementKind::Flange && last.index == 3,
            "The extension conflict must identify both end flanges");
    channel.flangeMm.back() = 25.;
    require(std::holds_alternative<SheetProfileGeometry>(buildSheetProfile(channel)),
            "An extension that clears the opposite flange must still work");
}

ToolPreset fixtureDie(std::string id, double angleDeg, double openingMm) {
    ToolPreset die;
    die.id = std::move(id);
    die.manufacturer = "Workshop";
    die.code = die.id;
    die.kind = ToolKind::Die;
    die.angleRadians = angleDeg * std::numbers::pi / 180.;
    die.lengthMm = 250;
    die.openingsMm = {openingMm};
    die.source = "Fixture";
    return die;
}

void suggestTooling() {
    auto ideal = fixtureDie("V16", 90., 16.);
    ideal.segments = std::vector<ToolSegment>{{100., 1}};
    auto stocked = fixtureDie("V20", 55., 20.);
    stocked.segments = std::vector<ToolSegment>{{100., 2}};
    const auto narrow = fixtureDie("V8", 55., 8.);
    ToolCatalog catalog{ideal, stocked, narrow};

    const auto stockChoices = sheetProfileToolOptions(catalog, 2., 200.);
    require(stockChoices.size() == 1 && stockChoices.front().dieId == "V20" &&
                close(stockChoices.front().openingMm, 20.) &&
                !stockChoices.front().estimatedRadiusMm,
            "Available sections must cover the length before a die can be suggested");
    catalog.front().segments = std::vector<ToolSegment>{{100., 2}};

    std::reverse(catalog.begin(), catalog.end());
    const auto openingChoices =
        sheetProfileToolOptions(catalog, 2., 200., {}, SheetMaterial::MildSteel);
    require(openingChoices.size() == 2 && openingChoices.front().dieId == "V16" &&
                openingChoices.front().estimatedRadiusMm &&
                close(*openingChoices.front().estimatedRadiusMm, 2.56) &&
                openingChoices.back().dieId == "V20" && openingChoices.back().estimatedRadiusMm &&
                close(*openingChoices.back().estimatedRadiusMm, 3.2),
            "Rank the opening near 8t first and provide a radius for each wider alternative");

    const auto angleChoices =
        sheetProfileToolOptions(catalog, 2., 200., 60., SheetMaterial::StainlessSteel);
    require(angleChoices.size() == 1 && angleChoices.front().dieId == "V20" &&
                !angleChoices.front().estimatedRadiusMm,
            "The sharpest internal bend angle must fit the groove without a stainless estimate");

    require(sheetProfileToolOptions(catalog, 2., 200., 50.).empty() &&
                sheetProfileToolOptions(catalog, 6., 200.).empty() &&
                sheetProfileToolOptions(catalog, 2., 300.).empty() &&
                sheetProfileToolOptions(catalog, 0., 200.).empty(),
            "Unsupported angles, openings, lengths and dimensions need no suggestion");

    auto multigroove = fixtureDie("multi", 90., 16.);
    multigroove.openingsMm.push_back(20.);
    multigroove.drawing = ToolDrawing{"fixture.dxf",
                                      std::string(64, '0'),
                                      true,
                                      {{{0., 0.}, {10., 0.}, {}, 0.},
                                       {{10., 0.}, {10., 10.}, {}, 0.},
                                       {{10., 10.}, {0., 0.}, {}, 0.}}};
    multigroove.grooveSettings = {{std::numbers::pi / 2., 0.}, {std::numbers::pi / 3., 0.}};
    const auto grooves = sheetProfileToolOptions({multigroove}, 2., 200., 60.);
    require(grooves.size() == 1 && grooves.front().grooveIndex == 1 &&
                close(grooves.front().openingMm, 20.),
            "Individual groove angles must take priority over the catalog die angle");
    const auto alternatives = sheetProfileToolOptions({multigroove}, 2., 200., 90.);
    require(alternatives.size() == 2 && alternatives.front().grooveIndex == 0 &&
                alternatives.back().grooveIndex == 1,
            "Each suitable groove of the same die must be available as a separate option");
}
} // namespace

int main() {
    try {
        screenGeometry();
        invalidGeometry();
        suggestTooling();
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
