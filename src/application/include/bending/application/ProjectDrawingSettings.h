#pragma once

#include "bending/application/BendingDrawing.h"

namespace bending::application {
// These values are stored in project files.
enum class DrawingViewKind {
    Projection = 0,
    Section = 1,
    Profile = 2,
    Detail = 3,
    Auxiliary = 4,
    Flat = 5,
    Isometric = 6
};
[[nodiscard]] constexpr bool supportsPaperViewRotation(DrawingViewKind kind) {
    return kind == DrawingViewKind::Isometric || kind == DrawingViewKind::Flat;
}
enum class DrawingFlatSide { Automatic = 0, First = 1, Opposite = 2 };
enum class DrawingPaperFormat { A4 = 0, A3 = 1 };

struct DrawingViewIdentity {
    DrawingViewKind kind;
    std::size_t index = 0;
    // Canonical source bend groups in the embedded model. The variant separates
    // a repeated unit from its full section and an auxiliary reverse view.
    std::vector<std::vector<std::size_t>> groups = {};
    bool variant = false;
    bool operator==(const DrawingViewIdentity &) const = default;
};

struct ProjectDrawingView {
    DrawingViewIdentity identity;
    bool visible;
    std::optional<double> scale;
    int paperQuarterTurns = 0; // Clockwise on the sheet.
    bool operator==(const ProjectDrawingView &) const = default;
};

inline constexpr std::size_t maximumPartMaterialBytes = 240;
inline constexpr int maximumPartQuantity = 1'000'000;
[[nodiscard]] inline constexpr bool validPartQuantity(int value) noexcept {
    return value >= 0 && value <= maximumPartQuantity;
}

struct ProjectDrawingSettings {
    std::optional<std::string> name;
    std::string designation, material, execution;
    int quantity = 0;
    std::optional<std::size_t> baseFace;
    int quarterTurns = -1;
    bool reverseView = false, allowBreaks = true;
    DrawingFlatSide flatSide = DrawingFlatSide::Automatic;
    std::vector<DrawingSectionEdit> sectionEdits;
    std::vector<ProjectDrawingView> views;
    DrawingPaperFormat paperFormat = DrawingPaperFormat::A4;
    bool shadeIsometric = true;
    bool showBendTools = false;
    bool operator==(const ProjectDrawingSettings &) const = default;
};

[[nodiscard]] bool validProjectDrawingSettings(const ProjectDrawingSettings &);
} // namespace bending::application
