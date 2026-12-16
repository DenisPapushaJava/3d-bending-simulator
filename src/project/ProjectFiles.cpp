#include "bending/project/ProjectFiles.h"
#include "ProjectDrawingJson.h"
#include "ProjectDxfCbor.h"
#include "ToolJson.h"

#include <QCborArray>
#include <QCborMap>
#include <QCborValue>

#include <QCryptographicHash>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <algorithm>
#include <cmath>
#include <limits>

#include <utility>

namespace bending::project {
namespace {
using namespace application;
constexpr qint64 maximumProjectBytes = 92 * 1024 * 1024;
constexpr int compactProjectVersion = 20;
constexpr int sheetProfileProjectVersion = 21;
constexpr int axialReliefProjectVersion = 22;
const QByteArray projectSignature("BENDSIM\0", 8);
QCborMap dxfInputs(const QCborMap &manifest) {
    const auto source = manifest.value(QStringLiteral("source")).toMap();
    const auto profileHash = source.value(QStringLiteral("profileSha256"));
    return {{QStringLiteral("source"),
             profileHash.isUndefined() ? source.value(QStringLiteral("sha256")) : profileHash},
            {QStringLiteral("parameters"), manifest.value(QStringLiteral("parameters"))}};
}
QJsonObject sheetProfileJson(const core::SheetProfile &profile) {
    QJsonArray flanges;
    for (const double length : profile.flangeMm)
        flanges.append(length);
    QJsonArray bends;
    for (const auto &bend : profile.bends) {
        bends.append(QJsonObject{{QStringLiteral("angleDeg"), bend.angleDeg},
                                 {QStringLiteral("turnLeft"), bend.turnLeft},
                                 {QStringLiteral("insideRadiusMm"), bend.insideRadiusMm}});
    }
    return {{QStringLiteral("thicknessMm"), profile.thicknessMm},
            {QStringLiteral("lengthMm"), profile.lengthMm},
            {QStringLiteral("flangeMm"), flanges},
            {QStringLiteral("bends"), bends}};
}
QByteArray sheetProfileHash(const core::SheetProfile &profile, const QByteArray &stepHash) {
    constexpr QCborValue::EncodingOptions encoding{QCborValue::SortKeysInMaps,
                                                   QCborValue::UseIntegers};
    QCryptographicHash hash(QCryptographicHash::Sha256);
    hash.addData(stepHash);
    hash.addData(QCborValue::fromJsonValue(sheetProfileJson(profile)).toCbor(encoding));
    return hash.result().toHex();
}
QJsonObject sheetProfileRadiusPolicyJson(const core::SheetProfileRadiusPolicy &policy) {
    QJsonArray followsCommon;
    for (const bool follows : policy.followsCommon)
        followsCommon.append(follows);
    return {{QStringLiteral("commonRadiusMm"), policy.commonRadiusMm},
            {QStringLiteral("followsDie"), policy.followsDie},
            {QStringLiteral("followsCommon"), followsCommon}};
}
std::optional<core::SheetProfileRadiusPolicy>
readSheetProfileRadiusPolicy(const QJsonValue &value,
                             const std::vector<core::SheetProfileBend> &bends) {
    const auto object = value.toObject();
    const auto common = object.value(QStringLiteral("commonRadiusMm"));
    const auto automatic = object.value(QStringLiteral("followsDie"));
    const auto links = object.value(QStringLiteral("followsCommon"));
    if (!common.isDouble() || !automatic.isBool() || !links.isArray())
        return {};
    const auto flags = links.toArray();
    if (flags.size() != static_cast<qsizetype>(bends.size()))
        return {};
    core::SheetProfileRadiusPolicy policy{common.toDouble(), automatic.toBool(), {}};
    policy.followsCommon.reserve(bends.size());
    for (const auto &flag : flags) {
        if (!flag.isBool())
            return {};
        policy.followsCommon.push_back(flag.toBool());
    }
    if (!core::validSheetProfileRadiusPolicy(policy, bends))
        return {};
    return policy;
}
std::optional<core::SheetProfile> readSheetProfile(const QJsonValue &value) {
    if (!value.isObject())
        return {};
    const auto object = value.toObject();
    const auto thickness = object.value(QStringLiteral("thicknessMm"));
    const auto length = object.value(QStringLiteral("lengthMm"));
    const auto flanges = object.value(QStringLiteral("flangeMm"));
    const auto bends = object.value(QStringLiteral("bends"));
    if (object.size() != 4 || !thickness.isDouble() || !length.isDouble() || !flanges.isArray() ||
        !bends.isArray())
        return {};
    const auto bendValues = bends.toArray();
    const auto flangeValues = flanges.toArray();
    if (bendValues.size() > static_cast<qsizetype>(core::maximumSheetProfileBends) ||
        flangeValues.size() != bendValues.size() + 1)
        return {};
    core::SheetProfile profile{thickness.toDouble(), length.toDouble(), {}, {}};
    for (const auto &flange : flangeValues) {
        if (!flange.isDouble())
            return {};
        profile.flangeMm.push_back(flange.toDouble());
    }
    for (const auto &bendValue : bendValues) {
        const auto bend = bendValue.toObject();
        const auto angle = bend.value(QStringLiteral("angleDeg"));
        const auto left = bend.value(QStringLiteral("turnLeft"));
        const auto radius = bend.value(QStringLiteral("insideRadiusMm"));
        if (bend.size() != 3 || !angle.isDouble() || !left.isBool() || !radius.isDouble())
            return {};
        profile.bends.push_back({angle.toDouble(), left.toBool(), radius.toDouble()});
    }
    if (!std::holds_alternative<core::SheetProfileGeometry>(core::buildSheetProfile(profile)))
        return {};
    return profile;
}
QString qtPath(const std::filesystem::path &path) {
#ifdef _WIN32
    return QString::fromStdWString(path.native());
#else
    return QString::fromUtf8(path.native().data(), static_cast<qsizetype>(path.native().size()));
#endif
}
std::filesystem::path nativePath(const QString &path) {
#ifdef _WIN32
    return std::filesystem::path(path.toStdWString());
#else
    return std::filesystem::path(path.toUtf8().toStdString());
#endif
}
bool validStepName(const QString &name) {
    const auto suffix = qtPath(nativePath(name).extension()).toLower();
    return !name.isEmpty() && !name.contains(QLatin1Char('/')) &&
           !name.contains(QLatin1Char('\\')) && !name.contains(QChar(0)) &&
           (suffix == QStringLiteral(".step") || suffix == QStringLiteral(".stp"));
}
QString cutoutModeName(BendRadiusCutoutMode mode) {
    switch (mode) {
    case BendRadiusCutoutMode::PreserveContour:
        return QStringLiteral("preserve-contour");
    case BendRadiusCutoutMode::NominalCircles:
        return QStringLiteral("nominal-circles");
    }
    return {};
}
bool validRadiusTargets(const std::vector<std::optional<double>> &radii) {
    return !radii.empty() && radii.size() <= maximumSheetBends &&
           std::any_of(radii.begin(), radii.end(),
                       [](const auto &radius) { return radius.has_value(); }) &&
           std::all_of(radii.begin(), radii.end(), [](const auto &radius) {
               return !radius || (std::isfinite(*radius) && *radius > 0. && *radius <= 1.e6);
           });
}
template <class LengthAt>
bool validRadiusRelief(const BendRadiusAxialRelief &relief, std::size_t bendCount,
                       LengthAt bendLength) {
    if (!std::isfinite(relief.clearanceMm) || relief.clearanceMm <= 0. ||
        !std::isfinite(relief.supportMm) || relief.supportMm <= 0. ||
        relief.axialInsetsMm.size() != bendCount)
        return false;
    bool hasInset = false;
    for (std::size_t i = 0; i < bendCount; ++i) {
        const auto &[start, end] = relief.axialInsetsMm[i];
        if (!std::isfinite(start) || !std::isfinite(end) || start < 0. || end < 0. ||
            !(start + end < bendLength(i)))
            return false;
        hasInset |= start > 0. || end > 0.;
    }
    return hasInset;
}
QCborMap radiusReliefRecord(const BendRadiusAxialRelief &relief) {
    QCborArray insets;
    for (const auto &[start, end] : relief.axialInsetsMm)
        insets.append(QCborArray{start, end});
    return {{QStringLiteral("clearanceMm"), relief.clearanceMm},
            {QStringLiteral("supportMm"), relief.supportMm},
            {QStringLiteral("axialInsetsMm"), insets}};
}
std::optional<BendRadiusAxialRelief> readRadiusRelief(const QCborValue &value,
                                                      const std::vector<BendPreparation> &anchors) {
    constexpr double invalidNumber = std::numeric_limits<double>::quiet_NaN();
    const auto map = value.toMap();
    const auto storedInsets = map.value(QStringLiteral("axialInsetsMm"));
    const auto insets = storedInsets.toArray();
    if (map.size() != 3 || !storedInsets.isArray() ||
        insets.size() != static_cast<qsizetype>(anchors.size()))
        return {};
    BendRadiusAxialRelief relief{map.value(QStringLiteral("clearanceMm")).toDouble(invalidNumber),
                                 map.value(QStringLiteral("supportMm")).toDouble(invalidNumber),
                                 {}};
    relief.axialInsetsMm.reserve(anchors.size());
    for (const auto entry : insets) {
        const auto pair = entry.toArray();
        if (pair.size() != 2)
            return {};
        relief.axialInsetsMm.push_back(
            {pair.at(0).toDouble(invalidNumber), pair.at(1).toDouble(invalidNumber)});
    }
    if (!validRadiusRelief(relief, anchors.size(),
                           [&](std::size_t i) { return anchors[i].anchor.lengthMm; }))
        return {};
    return relief;
}
bool completeRadiusReliefBindings(const DocumentMetadata &metadata) {
    const auto &recipe = metadata.appliedBendRadius;
    if (!recipe || !recipe->axialRelief)
        return true;
    const auto count = recipe->radii.size();
    const auto &bindings = metadata.radiusSourceBends;
    if (bindings.size() != count)
        return false;
    std::vector<bool> matched(count);
    for (const auto index : bindings) {
        if (!index || *index >= count || matched[*index])
            return false;
        matched[*index] = true;
    }
    return true;
}
QByteArray radiusRecipeHash(const QCborMap &fields, const QByteArray &activeStepHash,
                            const QCborMap &parameters) {
    constexpr QCborValue::EncodingOptions encoding{QCborValue::SortKeysInMaps,
                                                   QCborValue::UseIntegers};
    QCryptographicHash hash(QCryptographicHash::Sha256);
    hash.addData(activeStepHash);
    hash.addData(QCborValue(fields).toCbor(encoding));
    if (fields.value(QStringLiteral("cutoutMode")).toString() ==
        cutoutModeName(BendRadiusCutoutMode::NominalCircles))
        hash.addData(QCborValue(parameters).toCbor(encoding));
    return hash.result().toHex();
}
QCborMap bendRadiusRecipeRecord(const AppliedBendRadius &recipe, const QByteArray &activeStepHash,
                                const QCborMap &parameters) {
    const auto original = recipe.source->sourceStep();
    const auto bytes =
        QByteArray::fromRawData(original.data(), static_cast<qsizetype>(original.size()));
    QCborArray radii;
    for (const auto radius : recipe.radii)
        radii.append(radius ? QCborValue(*radius) : QCborValue(QCborValue::Null));
    QCborArray originalBends;
    for (const auto &bend : recipe.source->metadata().bendAnalysis.bends) {
        originalBends.append(QCborArray{
            bend.axisStart.x, bend.axisStart.y, bend.axisStart.z, bend.axisEnd.x, bend.axisEnd.y,
            bend.axisEnd.z, bend.angleRadians, bend.innerRadiusMm, bend.thicknessMm, bend.lengthMm,
            bend.trimmedEnds, bend.minimumStraightLengthMm});
    }
    QCborMap record{
        {QStringLiteral("name"), qtPath(recipe.source->metadata().sourcePath.filename())},
        {QStringLiteral("sha256"),
         QString::fromLatin1(QCryptographicHash::hash(bytes, QCryptographicHash::Sha256).toHex())},
        {QStringLiteral("radiiMm"), radii},
        {QStringLiteral("originalBends"), originalBends},
        {QStringLiteral("cutoutMode"), cutoutModeName(recipe.mode)}};
    if (recipe.axialRelief)
        record.insert(QStringLiteral("axialRelief"), radiusReliefRecord(*recipe.axialRelief));
    record.insert(QStringLiteral("recipeSha256"),
                  QString::fromLatin1(radiusRecipeHash(record, activeStepHash, parameters)));
    record.insert(QStringLiteral("data"), bytes);
    return record;
}
struct SavedBendRadiusRecipe {
    QString sourceName;
    QByteArray sourceBytes;
    std::vector<std::optional<double>> radii;
    std::vector<BendPreparation> anchors;
    BendRadiusCutoutMode mode;
    std::optional<BendRadiusAxialRelief> axialRelief;
};
std::optional<SavedBendRadiusRecipe> readBendRadiusRecipe(const QCborValue &value,
                                                          const QByteArray &activeStepHash,
                                                          const QCborMap &parameters) {
    if (!value.isMap())
        return {};
    auto fields = value.toMap();
    const auto data = fields.take(QStringLiteral("data"));
    const auto recipeSha = fields.take(QStringLiteral("recipeSha256")).toString();
    const auto name = fields.value(QStringLiteral("name")).toString();
    const auto sourceSha = fields.value(QStringLiteral("sha256")).toString();
    const auto storedRadii = fields.value(QStringLiteral("radiiMm"));
    const auto radiusValues = storedRadii.toArray();
    const auto storedBends = fields.value(QStringLiteral("originalBends"));
    const auto originalBends = storedBends.toArray();
    const auto modeName = fields.value(QStringLiteral("cutoutMode")).toString();
    const auto storedRelief = fields.value(QStringLiteral("axialRelief"));
    constexpr qsizetype sha256HexLength = 64;
    if (fields.size() != (storedRelief.isUndefined() ? 5 : 6) || !data.isByteArray() ||
        recipeSha.size() != sha256HexLength || sourceSha.size() != sha256HexLength ||
        !validStepName(name) || !storedRadii.isArray() ||
        radiusValues.size() > static_cast<qsizetype>(maximumSheetBends) || !storedBends.isArray() ||
        originalBends.size() != radiusValues.size() ||
        (modeName != cutoutModeName(BendRadiusCutoutMode::PreserveContour) &&
         modeName != cutoutModeName(BendRadiusCutoutMode::NominalCircles)))
        return {};
    const auto bytes = data.toByteArray();
    if (bytes.isEmpty() ||
        static_cast<std::size_t>(bytes.size()) > cad::StepImporter::maximumSourceBytes ||
        QCryptographicHash::hash(bytes, QCryptographicHash::Sha256).toHex() != sourceSha.toLatin1())
        return {};
    std::vector<std::optional<double>> radii;
    radii.reserve(static_cast<std::size_t>(radiusValues.size()));
    for (const auto radius : radiusValues) {
        if (radius.isNull())
            radii.push_back(std::nullopt);
        else if (radius.isInteger() || radius.isDouble())
            radii.push_back(radius.toDouble());
        else
            return {};
    }
    std::vector<BendPreparation> anchors;
    anchors.reserve(radii.size());
    constexpr double invalidNumber = std::numeric_limits<double>::quiet_NaN();
    for (const auto bendValue : originalBends) {
        const auto row = bendValue.toArray();
        if (row.size() != 12 || !row.at(10).isBool())
            return {};
        const auto number = [&](qsizetype index) { return row.at(index).toDouble(invalidNumber); };
        BendAnchor anchor{{number(0), number(1), number(2)},
                          {number(3), number(4), number(5)},
                          number(6),
                          number(7),
                          number(8),
                          number(9),
                          row.at(10).toBool(),
                          number(11)};
        anchors.push_back({"radius-" + std::to_string(anchors.size()), anchor, BendReview::Pending,
                           std::nullopt});
    }
    if (!validRadiusTargets(radii) || !validBendPreparations(anchors) ||
        recipeSha.toLatin1() != radiusRecipeHash(fields, activeStepHash, parameters))
        return {};
    std::optional<BendRadiusAxialRelief> axialRelief;
    if (!storedRelief.isUndefined()) {
        axialRelief = readRadiusRelief(storedRelief, anchors);
        if (!axialRelief)
            return {};
    }
    const auto mode = modeName == cutoutModeName(BendRadiusCutoutMode::NominalCircles)
                          ? BendRadiusCutoutMode::NominalCircles
                          : BendRadiusCutoutMode::PreserveContour;
    return SavedBendRadiusRecipe{
        name, bytes, std::move(radii), std::move(anchors), mode, std::move(axialRelief)};
}
ImportError invalid(const char *message) {
    return {ImportErrorCode::InvalidProject, message, {}};
}
bool rejected(double value, const ThicknessAnalysis &analysis) {
    const auto result = validateThickness(value, analysis);
    return result == ThicknessValidation::Invalid ||
           result == ThicknessValidation::ConflictsWithGeometry;
}
QJsonArray pointJson(PointMm point) {
    return {point.x, point.y, point.z};
}
bool readPoint(const QJsonValue &value, PointMm &point) {
    if (!value.isArray()) {
        return false;
    }
    const auto values = value.toArray();
    if (values.size() != 3 || !values[0].isDouble() || !values[1].isDouble() ||
        !values[2].isDouble()) {
        return false;
    }
    point = {values[0].toDouble(), values[1].toDouble(), values[2].toDouble()};
    return true;
}
QString reviewName(BendReview review) {
    switch (review) {
    case BendReview::Automatic:
        return QStringLiteral("automatic");
    case BendReview::Pending:
        return QStringLiteral("pending");
    case BendReview::Confirmed:
        return QStringLiteral("confirmed");
    case BendReview::Excluded:
        return QStringLiteral("excluded");
    }
    return {};
}
QJsonValue toolsJson(const std::optional<core::PressTools> &tools) {
    if (!tools) {
        return QJsonValue(QJsonValue::Null);
    }
    return QJsonObject{{QStringLiteral("machineModel"), machineModelJson(tools->machineModel)},
                       {QStringLiteral("punchReversed"), tools->punchReversed},
                       {QStringLiteral("backgauge"), backgaugeJson(tools->backgauge)},
                       {QStringLiteral("openingMm"), tools->openingMm},
                       {QStringLiteral("dieAngleRadians"), tools->dieAngleRadians},
                       {QStringLiteral("punchAngleRadians"), tools->punchAngleRadians},
                       {QStringLiteral("noseRadiusMm"), tools->noseRadiusMm},
                       {QStringLiteral("lengthMm"), tools->lengthMm},
                       {QStringLiteral("clearanceMm"), tools->clearanceMm},
                       {QStringLiteral("punchLengthMm"), tools->punchLengthMm
                                                             ? QJsonValue(*tools->punchLengthMm)
                                                             : QJsonValue(QJsonValue::Null)}};
}
bool readTools(const QJsonValue &value, std::optional<core::PressTools> &tools,
               bool separateLengths) {
    if (value.isNull()) {
        return true;
    }
    if (!value.isObject()) {
        return false;
    }
    const auto parameters = value.toObject();
    core::PressTools candidate{};
    if (!readBackgauge(parameters.value("backgauge"), candidate.backgauge))
        return false;
    if (!readMachineModel(parameters.value(QStringLiteral("machineModel")), candidate.machineModel))
        return false;
    if (parameters.contains("punchReversed") && !parameters.value("punchReversed").isBool())
        return false;
    candidate.punchReversed = parameters.value("punchReversed").toBool(false);
    for (const auto &[name, destination] : {std::pair{"openingMm", &candidate.openingMm},
                                            {"dieAngleRadians", &candidate.dieAngleRadians},
                                            {"punchAngleRadians", &candidate.punchAngleRadians},
                                            {"noseRadiusMm", &candidate.noseRadiusMm},
                                            {"lengthMm", &candidate.lengthMm},
                                            {"clearanceMm", &candidate.clearanceMm}}) {
        const auto number = parameters.value(QLatin1String(name));
        if (!number.isDouble()) {
            return false;
        }
        *destination = number.toDouble();
    }
    const auto upperLength = parameters.value(QStringLiteral("punchLengthMm"));
    if (separateLengths) {
        if (upperLength.isDouble()) {
            candidate.punchLengthMm = upperLength.toDouble();
        } else if (!upperLength.isNull()) {
            return false;
        }
    } else if (parameters.contains(QStringLiteral("punchLengthMm"))) {
        return false;
    }
    if (!core::validPressTools(candidate)) {
        return false;
    }
    tools = candidate;
    return true;
}
QJsonArray bendsJson(const std::vector<BendPreparation> &bends, QJsonArray &assignments) {
    QJsonArray values;
    std::vector<const core::ToolAssignment *> snapshots;
    for (const auto &bend : bends) {
        const auto &a = bend.anchor;
        const QJsonObject geometry{
            {QStringLiteral("axisStartMm"), pointJson(a.axisStart)},
            {QStringLiteral("axisEndMm"), pointJson(a.axisEnd)},
            {QStringLiteral("angleRadians"), a.angleRadians},
            {QStringLiteral("innerRadiusMm"), a.innerRadiusMm},
            {QStringLiteral("thicknessMm"), a.thicknessMm},
            {QStringLiteral("lengthMm"), a.lengthMm},
            {QStringLiteral("trimmedEnds"), a.trimmedEnds},
            {QStringLiteral("minimumStraightLengthMm"), a.minimumStraightLengthMm}};
        const auto target =
            bend.target ? QJsonValue(QJsonObject{
                              {QStringLiteral("angleRadians"), bend.target->angleRadians},
                              {QStringLiteral("innerRadiusMm"), bend.target->innerRadiusMm}})
                        : QJsonValue(QJsonValue::Null);
        QJsonValue assignment = QJsonValue::Null;
        if (bend.catalogTools) {
            const auto existing =
                std::find_if(snapshots.begin(), snapshots.end(),
                             [&](const auto *saved) { return *saved == *bend.catalogTools; });
            assignment = static_cast<int>(existing - snapshots.begin());
            if (existing == snapshots.end()) {
                snapshots.push_back(&*bend.catalogTools);
                assignments.append(assignmentJson(bend.catalogTools));
            }
        }
        QJsonObject record{{QStringLiteral("id"), QString::fromStdString(bend.id)},
                           {QStringLiteral("review"), reviewName(bend.review)},
                           {QStringLiteral("workpieceReversed"), bend.workpieceReversed},
                           {QStringLiteral("workpieceOffsetMm"), bend.workpieceOffsetMm},
                           {QStringLiteral("geometry"), geometry},
                           {QStringLiteral("target"), target},
                           {QStringLiteral("tools"), toolsJson(bend.tools)},
                           {QStringLiteral("catalogTools"), assignment}};
        if (bend.strokePartition)
            record.insert(QStringLiteral("strokePartition"),
                          static_cast<int>(bend.strokePartition));
        values.append(record);
    }
    return values;
}
bool readBends(const QJsonValue &value, std::vector<BendPreparation> &bends, int version,
               const std::vector<core::ToolAssignment> &assignments) {
    if (!value.isArray() || value.toArray().size() > 512) {
        return false;
    }
    for (const auto &item : value.toArray()) {
        if (!item.isObject()) {
            return false;
        }
        const auto object = item.toObject();
        if (!object.value(QStringLiteral("id")).isString() ||
            !object.value(QStringLiteral("geometry")).isObject()) {
            return false;
        }
        BendPreparation bend{};
        const auto orientation = object.value(QStringLiteral("workpieceReversed"));
        if ((version >= 14 && !orientation.isBool()) ||
            (version < 14 && !orientation.isUndefined()))
            return false;
        bend.workpieceReversed = orientation.toBool(false);
        const auto offset = object.value(QStringLiteral("workpieceOffsetMm"));
        if ((version >= 17 && (!offset.isDouble() || !validWorkpieceOffset(offset.toDouble()))) ||
            (version < 17 && !offset.isUndefined()))
            return false;
        bend.workpieceOffsetMm = offset.toDouble(0);
        const auto partition = object.value(QStringLiteral("strokePartition"));
        if (!partition.isUndefined()) {
            const int number = partition.toInt(-1);
            if (version < compactProjectVersion || number < 1 || number > 512)
                return false;
            bend.strokePartition = static_cast<unsigned>(number);
        }
        bend.id = object.value(QStringLiteral("id")).toString().toStdString();
        const auto review = object.value(QStringLiteral("review")).toString();
        if (review == QStringLiteral("automatic") && version >= 4) {
            bend.review = BendReview::Automatic;
        } else if (review == QStringLiteral("pending")) {
            bend.review = BendReview::Pending;
        } else if (review == QStringLiteral("confirmed")) {
            bend.review = BendReview::Confirmed;
        } else if (review == QStringLiteral("excluded")) {
            bend.review = BendReview::Excluded;
        } else {
            return false;
        }
        const auto geometry = object.value(QStringLiteral("geometry")).toObject();
        auto &a = bend.anchor;
        if (!readPoint(geometry.value(QStringLiteral("axisStartMm")), a.axisStart) ||
            !readPoint(geometry.value(QStringLiteral("axisEndMm")), a.axisEnd) ||
            !geometry.value(QStringLiteral("trimmedEnds")).isBool()) {
            return false;
        }
        a.trimmedEnds = geometry.value(QStringLiteral("trimmedEnds")).toBool();
        for (const auto &[name, destination] :
             {std::pair{"angleRadians", &a.angleRadians},
              {"innerRadiusMm", &a.innerRadiusMm},
              {"thicknessMm", &a.thicknessMm},
              {"lengthMm", &a.lengthMm},
              {"minimumStraightLengthMm", &a.minimumStraightLengthMm}}) {
            const auto number = geometry.value(QLatin1String(name));
            if (!number.isDouble()) {
                return false;
            }
            *destination = number.toDouble();
        }
        const auto target = object.value(QStringLiteral("target"));
        if (target.isObject()) {
            const auto parameters = target.toObject();
            const auto angle = parameters.value(QStringLiteral("angleRadians"));
            const auto radius = parameters.value(QStringLiteral("innerRadiusMm"));
            if (!angle.isDouble() || !radius.isDouble()) {
                return false;
            }
            bend.target = core::BendTarget{angle.toDouble(), radius.toDouble()};
        } else if (!target.isNull()) {
            return false;
        }
        if (version >= 3
                ? !readTools(object.value(QStringLiteral("tools")), bend.tools, version >= 4)
                : object.contains(QStringLiteral("tools"))) {
            return false;
        }
        const auto assignment = object.value(QStringLiteral("catalogTools"));
        if (version >= compactProjectVersion) {
            if (!assignment.isNull()) {
                const int index = assignment.toInt(-1);
                if (index < 0 || static_cast<std::size_t>(index) >= assignments.size())
                    return false;
                bend.catalogTools = assignments[static_cast<std::size_t>(index)];
            }
        } else if (version >= 4 ? !readAssignment(assignment, bend.catalogTools)
                                : !assignment.isUndefined()) {
            return false;
        }
        if (version < 18) {
            const auto catalog = object.value(QStringLiteral("catalogTools")).toObject();
            for (const auto key : {"punchAssembly", "dieAssembly"})
                if (catalog.value(QLatin1String(key)).toObject().contains("jointGapsMm"))
                    return false;
        }
        if (version < 19 && bend.catalogTools && core::hasHornGeometry(*bend.catalogTools))
            return false;
        if (version < 15 && ((bend.tools && bend.tools->backgauge) ||
                             (bend.catalogTools && bend.catalogTools->backgauge)))
            return false;
        const auto newGaugePolicy = [](const auto &g) {
            return g && (g->allowOffsetContacts || g->minimumSpacingMm < g->fingerWidthMm);
        };
        if (version < 16 && ((bend.tools && newGaugePolicy(bend.tools->backgauge)) ||
                             (bend.catalogTools && newGaugePolicy(bend.catalogTools->backgauge))))
            return false;
        if (version < 13 &&
            ((bend.tools && bend.tools->machineModel == core::MachineModel::DemoPressV3) ||
             (bend.catalogTools &&
              bend.catalogTools->machineModel == core::MachineModel::DemoPressV3)))
            return false;
        if (version < 12 &&
            ((bend.tools && (bend.tools->punchReversed ||
                             bend.tools->machineModel == core::MachineModel::DemoPressV2)) ||
             (bend.catalogTools &&
              (bend.catalogTools->punchReversed ||
               bend.catalogTools->machineModel == core::MachineModel::DemoPressV2))))
            return false;
        if (version < 11 &&
            ((bend.tools && bend.tools->machineModel != core::MachineModel::None) ||
             (bend.catalogTools && bend.catalogTools->machineModel != core::MachineModel::None)))
            return false;
        if (version < 7 && bend.catalogTools && bend.catalogTools->useDrawingGeometry)
            return false;
        if (version < 9 && bend.catalogTools &&
            (!bend.catalogTools->punch.grooveSettings.empty() ||
             !bend.catalogTools->die.grooveSettings.empty()))
            return false;
        if (version < 10 && bend.catalogTools &&
            (bend.catalogTools->punch.segments || bend.catalogTools->die.segments ||
             bend.catalogTools->punchAssembly || bend.catalogTools->dieAssembly))
            return false;
        if (version == 7 && bend.catalogTools && bend.catalogTools->useDrawingGeometry &&
            (!bend.catalogTools->punch.drawing || !bend.catalogTools->die.drawing))
            return false;
        bends.push_back(std::move(bend));
    }
    return validBendPreparations(bends);
}
} // namespace
ImportResult ProjectFiles::load(const std::filesystem::path &path, std::stop_token stop,
                                const ImportProgress &progress) const {
    if (qtPath(path.extension()).compare(QStringLiteral(".bend"), Qt::CaseInsensitive) != 0) {
        return importer_.load(path, stop, progress);
    }
    if (stop.stop_requested()) {
        return ImportError{ImportErrorCode::Cancelled, "Open cancelled", {}};
    }
    if (progress) {
        progress(ImportPhase::Reading);
    }
    QFile file(qtPath(path));
    if (!file.open(QIODevice::ReadOnly)) {
        return ImportError{file.exists() ? ImportErrorCode::ReadFailed
                                         : ImportErrorCode::FileNotFound,
                           file.errorString().toStdString(),
                           {}};
    }
    if (file.size() <= 0 || file.size() > maximumProjectBytes) {
        return invalid("Empty or oversized project");
    }
    const auto bytes = file.read(maximumProjectBytes + 1);
    if (bytes.size() > maximumProjectBytes || file.error() != QFileDevice::NoError) {
        return invalid("Cannot read project");
    }
    const bool compact = bytes.startsWith(projectSignature);
    QJsonObject root;
    QByteArray sourceBytes;
    QCborValue savedRadiusRecipe(QCborValue::Undefined);
    QCborMap savedRadiusParameters;
    QCborMap cachedDxfInputs;
    QCborValue cachedDxf;
    if (compact) {
        QCborParserError error;
        const auto payload = QByteArray::fromRawData(bytes.constData() + projectSignature.size(),
                                                     bytes.size() - projectSignature.size());
        const auto decoded = QCborValue::fromCbor(payload, &error);
        if (error.error != QCborError::NoError || error.offset != payload.size() ||
            !decoded.isMap())
            return invalid("Invalid compact project");
        auto manifest = decoded.toMap();
        auto source = manifest.value(QStringLiteral("source")).toMap();
        const auto data = source.take(QStringLiteral("data"));
        if (!data.isByteArray())
            return invalid("Missing binary STEP snapshot");
        sourceBytes = data.toByteArray();
        savedRadiusRecipe = source.take(QStringLiteral("bendRadiusRecipe"));
        if (!savedRadiusRecipe.isUndefined())
            savedRadiusParameters = manifest.value(QStringLiteral("parameters")).toMap();
        manifest.insert(QStringLiteral("source"), source);
        cachedDxf = manifest.take(QStringLiteral("dxf"));
        if (cachedDxf.isMap())
            cachedDxfInputs = dxfInputs(manifest);
        root = manifest.toJsonObject();
    } else {
        QJsonParseError error;
        const auto json = QJsonDocument::fromJson(bytes, &error);
        if (error.error != QJsonParseError::NoError || !json.isObject())
            return invalid("Invalid project JSON");
        root = json.object();
    }
    if (root.value(QStringLiteral("format")).toString() != QStringLiteral("3d-bending-simulator"))
        return invalid("Unknown project format");
    const int version = root.value(QStringLiteral("version")).toInt();
    if (version < 1 || version > axialReliefProjectVersion ||
        compact != (version >= compactProjectVersion))
        return ImportError{ImportErrorCode::UnsupportedProjectVersion,
                           "Supported project versions are 1 through 22",
                           {}};
    if (root.value(QStringLiteral("units")).toString() != QStringLiteral("mm") ||
        !root.value(QStringLiteral("source")).isObject() ||
        !root.value(QStringLiteral("parameters")).isObject()) {
        return invalid("Missing source, parameters or millimetre units");
    }
    const auto source = root.value(QStringLiteral("source")).toObject();
    const auto name = source.value(QStringLiteral("name")).toString();
    if (!validStepName(name) || (!compact && !source.value(QStringLiteral("data")).isString()) ||
        !source.value(QStringLiteral("sha256")).isString()) {
        return invalid("Invalid embedded STEP description");
    }
    if (!compact) {
        const auto decoded = QByteArray::fromBase64Encoding(
            source.value(QStringLiteral("data")).toString().toLatin1(),
            QByteArray::AbortOnBase64DecodingErrors);
        if (!decoded)
            return invalid("Invalid embedded STEP encoding");
        sourceBytes = decoded.decoded;
    }
    const auto stepHash = source.value(QStringLiteral("sha256")).toString().toLatin1();
    if (sourceBytes.isEmpty() ||
        static_cast<std::size_t>(sourceBytes.size()) > cad::StepImporter::maximumSourceBytes ||
        QCryptographicHash::hash(sourceBytes, QCryptographicHash::Sha256).toHex() != stepHash)
        return invalid("Embedded STEP data is invalid or its SHA-256 does not match");
    const auto recipe = source.value(QStringLiteral("profile"));
    const auto profileHash = source.value(QStringLiteral("profileSha256"));
    const auto radiusPolicy = source.value(QStringLiteral("profileRadiusPolicy"));
    const auto radiusVariant = source.value(QStringLiteral("bendRadiusVariant"));
    const bool requiresAxialRelief = version == axialReliefProjectVersion;
    if (!radiusVariant.isUndefined() &&
        ((!requiresAxialRelief && version != compactProjectVersion) || !radiusVariant.isBool()))
        return invalid("Invalid bend radius variant marker");
    if (source.contains(QStringLiteral("bendRadiusRecipe")) ||
        (!savedRadiusRecipe.isUndefined() && !radiusVariant.toBool()))
        return invalid("Unexpected bend radius recipe");
    std::optional<SavedBendRadiusRecipe> radiusRecipe;
    if (!savedRadiusRecipe.isUndefined()) {
        radiusRecipe = readBendRadiusRecipe(savedRadiusRecipe, stepHash, savedRadiusParameters);
        if (!radiusRecipe)
            return invalid("Invalid bend radius recipe or its binding to the active STEP");
    }
    if (requiresAxialRelief && (!radiusRecipe || !radiusRecipe->axialRelief))
        return invalid("This project version requires a checked axial relief recipe");
    std::optional<core::SheetProfile> profile;
    double sheetProfileOrientationRadians = 0.;
    std::optional<core::PreferredDieGroove> preferredDieGroove;
    if (version == sheetProfileProjectVersion) {
        profile = readSheetProfile(recipe);
        if (!profile || !profileHash.isString() ||
            sheetProfileHash(*profile, stepHash) != profileHash.toString().toLatin1())
            return invalid("Invalid sheet profile or its binding to the embedded STEP");
        profile->radiusPolicy = readSheetProfileRadiusPolicy(radiusPolicy, profile->bends);
        const auto angle = source.value(QStringLiteral("profileOrientationRadians")).toDouble();
        if (validSheetProfileOrientation(angle))
            sheetProfileOrientationRadians = angle;
        const auto preference = root.value(QStringLiteral("preferredDieGroove")).toObject();
        core::PreferredDieGroove groove{
            preference.value(QStringLiteral("dieId")).toString().toStdString(),
            preference.value(QStringLiteral("openingMm")).toDouble()};
        if (core::validPreferredDieGroove(groove))
            preferredDieGroove = std::move(groove);
    } else if (!recipe.isUndefined() || !profileHash.isUndefined() || !radiusPolicy.isUndefined()) {
        return invalid("This project version cannot contain an editable sheet profile");
    }
    const auto thicknessValue = root.value(QStringLiteral("parameters"))
                                    .toObject()
                                    .value(QStringLiteral("manualThicknessMm"));
    if (!thicknessValue.isNull() && !thicknessValue.isDouble()) {
        return invalid("Missing or invalid manual thickness");
    }
    std::optional<double> manual;
    if (thicknessValue.isDouble()) {
        manual = thicknessValue.toDouble();
    }
    if (manual && profile)
        return invalid("A drawn profile defines its own thickness");
    if (manual && rejected(*manual, {})) {
        return invalid("Thickness is outside the supported range");
    }
    std::vector<BendPreparation> bends;
    core::UnfoldSettings unfold;
    if (version >= 6) {
        const auto parameters = root.value(QStringLiteral("parameters")).toObject();
        const auto value = parameters.value(QStringLiteral("unfold"));
        if (!value.isObject())
            return invalid("Missing unfold settings");
        const auto obj = value.toObject();
        const auto material = obj.value(QStringLiteral("material")).toString();
        if (material == QStringLiteral("unknown"))
            unfold.material = core::SheetMaterial::Unknown;
        else if (material == QStringLiteral("mild-steel"))
            unfold.material = core::SheetMaterial::MildSteel;
        else if (material == QStringLiteral("stainless"))
            unfold.material = core::SheetMaterial::StainlessSteel;
        else if (material == QStringLiteral("aluminium"))
            unfold.material = core::SheetMaterial::Aluminium;
        else
            return invalid("Unknown sheet material");
        const auto k = obj.value(QStringLiteral("manualK"));
        if (k.isDouble())
            unfold.manualK = k.toDouble();
        else if (!k.isNull())
            return invalid("Invalid K factor");
        const auto custom = obj.value(QStringLiteral("customMaterialName"));
        if (!custom.isUndefined() && !custom.isString())
            return invalid("Invalid custom material name");
        unfold.customMaterialName = custom.toString().toStdString();
        const auto rule = obj.value(QStringLiteral("referenceVersion"));
        if (!rule.isDouble() || rule.toDouble() != 1)
            return invalid("Unknown unfold reference version");
        if (!core::validUnfoldSettings(unfold))
            return invalid("Invalid unfold settings");
    }
    std::optional<ProjectDrawingSettings> drawing;
    std::vector<core::ToolAssignment> assignments;
    if (compact) {
        const auto table = root.value(QStringLiteral("toolAssignments"));
        if (!table.isArray() || table.toArray().size() > 512 ||
            !readDrawingSettings(root.value(QStringLiteral("drawing")), drawing))
            return invalid("Invalid tool table or drawing settings");
        for (const auto &value : table.toArray()) {
            std::optional<core::ToolAssignment> assignment;
            if (!readAssignment(value, assignment) || !assignment)
                return invalid("Invalid saved tool assignment");
            assignments.push_back(std::move(*assignment));
        }
    }
    if (version >= 2) {
        if (!readBends(root.value(QStringLiteral("bends")), bends, version, assignments)) {
            return invalid("Invalid saved bend preparations");
        }
    } else if (root.contains(QStringLiteral("bends"))) {
        return invalid("Version 1 cannot contain bend preparations");
    }
    const auto absolute = std::filesystem::absolute(path).lexically_normal();
    const auto logicalPath = absolute.parent_path() / nativePath(name);
    std::shared_ptr<const AppliedBendRadius> appliedRadius;
    if (radiusRecipe) {
        const auto originalPath = absolute.parent_path() / nativePath(radiusRecipe->sourceName);
        auto original =
            importer_.readBytes(radiusRecipe->sourceBytes.toStdString(), originalPath, stop);
        if (auto *error = std::get_if<cad::StepImportError>(&original))
            return std::move(*error);
        DocumentPtr baseline(
            std::move(std::get<std::unique_ptr<const cad::CadDocument>>(original)));
        const auto &baselineMetadata = baseline->metadata();
        if (baselineMetadata.confirmedTubeProfile ||
            baselineMetadata.bendAnalysis.status != BendRecognitionStatus::Completed ||
            baselineMetadata.bendAnalysis.bends.size() != radiusRecipe->radii.size())
            return invalid("Bend radius targets do not match the original STEP");
        const auto bindings =
            restoreBendPreparations(baselineMetadata.bendAnalysis, radiusRecipe->anchors);
        std::vector<std::optional<double>> radii;
        if (!bindings.unresolved.empty())
            return invalid("Bend radius targets do not match the original STEP");
        radii.reserve(bindings.byRecognizedBend.size());
        std::optional<BendRadiusAxialRelief> axialRelief;
        if (const auto &saved = radiusRecipe->axialRelief) {
            axialRelief.emplace(BendRadiusAxialRelief{saved->clearanceMm, saved->supportMm, {}});
            axialRelief->axialInsetsMm.reserve(bindings.byRecognizedBend.size());
        }
        for (std::size_t i = 0; i < bindings.byRecognizedBend.size(); ++i) {
            const auto index = bindings.byRecognizedBend[i];
            if (!index || *index >= radiusRecipe->radii.size())
                return invalid("Bend radius targets do not match the original STEP");
            radii.push_back(radiusRecipe->radii[*index]);
            if (axialRelief) {
                auto insets = radiusRecipe->axialRelief->axialInsetsMm[*index];
                const auto &anchor = radiusRecipe->anchors[*index].anchor;
                const auto &start = baselineMetadata.bendAnalysis.bends[i].axisStart;
                const auto distance = [&](const PointMm &endpoint) {
                    return std::hypot(start.x - endpoint.x, start.y - endpoint.y,
                                      start.z - endpoint.z);
                };
                if (distance(anchor.axisEnd) < distance(anchor.axisStart))
                    std::swap(insets[0], insets[1]);
                axialRelief->axialInsetsMm.push_back(insets);
            }
        }
        appliedRadius = std::make_shared<const AppliedBendRadius>(AppliedBendRadius{
            std::move(baseline), std::move(radii), radiusRecipe->mode, std::move(axialRelief)});
    }
    auto loaded = radiusVariant.toBool()
                      ? importer_.readBendRadiusVariant(sourceBytes.toStdString(), logicalPath,
                                                        stop, progress, std::move(appliedRadius))
                      : importer_.readBytes(sourceBytes.toStdString(), logicalPath, stop, progress,
                                            std::move(profile));
    if (auto *error = std::get_if<cad::StepImportError>(&loaded)) {
        return std::move(*error);
    }
    DocumentPtr document(std::move(std::get<std::unique_ptr<const cad::CadDocument>>(loaded)));
    if (!completeRadiusReliefBindings(document->metadata()))
        return invalid("Axial relief does not match the bends in the active STEP");
    if (manual && rejected(*manual, document->metadata().thickness)) {
        return invalid("Saved thickness conflicts with embedded geometry");
    }
    auto dxf =
        stop.stop_requested() ? ProjectDxf{} : readProjectDxf(cachedDxf, cachedDxfInputs, absolute);
    return OpenedProject{std::move(document),
                         manual,
                         absolute,
                         std::move(bends),
                         unfold,
                         std::move(drawing),
                         std::move(dxf),
                         sheetProfileOrientationRadians,
                         std::move(preferredDieGroove)};
}

std::optional<std::string> ProjectFiles::save(
    const std::filesystem::path &path, const Document &document,
    std::optional<double> manualThicknessMm, const std::vector<BendPreparation> &bends,
    std::stop_token stop, core::UnfoldSettings unfold,
    const std::optional<ProjectDrawingSettings> &drawing, const ProjectDxf &dxf,
    double sheetProfileOrientationRadians,
    const std::optional<core::PreferredDieGroove> &preferredDieGroove,
    const std::optional<core::SheetProfileRadiusPolicy> &sheetProfileRadiusPolicy) const {
    if (qtPath(path.extension()).compare(QStringLiteral(".bend"), Qt::CaseInsensitive) != 0) {
        return "Project filename must end with .bend";
    }
    const auto &profile = document.metadata().sheetProfile;
    const bool bendRadiusVariant = document.metadata().bendRadiusVariant;
    const auto &appliedRadius = document.metadata().appliedBendRadius;
    const auto &radiusPolicy =
        profile && !sheetProfileRadiusPolicy ? profile->radiusPolicy : sheetProfileRadiusPolicy;
    if (profile && (manualThicknessMm || !std::holds_alternative<core::SheetProfileGeometry>(
                                             core::buildSheetProfile(*profile))))
        return "Invalid drawn profile or its thickness";
    if (profile && bendRadiusVariant)
        return "Drawn profile cannot be saved as an imported bend radius variant";
    if (manualThicknessMm && rejected(*manualThicknessMm, document.metadata().thickness)) {
        return "Thickness conflicts with geometry";
    }
    if (!validBendPreparations(bends) || !core::validUnfoldSettings(unfold) ||
        (drawing && !validProjectDrawingSettings(*drawing)) ||
        (profile && !validSheetProfileOrientation(sheetProfileOrientationRadians)) ||
        (radiusPolicy &&
         (!profile || !core::validSheetProfileRadiusPolicy(*radiusPolicy, profile->bends))) ||
        (preferredDieGroove && (!profile || !core::validPreferredDieGroove(*preferredDieGroove)))) {
        return "Invalid project settings";
    }
    const auto source = document.sourceStep();
    if (source.empty() || source.size() > cad::StepImporter::maximumSourceBytes) {
        return "Document has no supported STEP snapshot";
    }
    if (appliedRadius) {
        if (!bendRadiusVariant || !appliedRadius->source ||
            appliedRadius->source.get() == &document || !validRadiusTargets(appliedRadius->radii) ||
            cutoutModeName(appliedRadius->mode).isEmpty())
            return "Invalid bend radius recipe";
        const auto &baseline = *appliedRadius->source;
        const auto &baselineMetadata = baseline.metadata();
        const auto originalSize = baseline.sourceStep().size();
        if (baselineMetadata.sheetProfile || baselineMetadata.appliedBendRadius ||
            baselineMetadata.confirmedTubeProfile ||
            baselineMetadata.bendAnalysis.status != BendRecognitionStatus::Completed ||
            appliedRadius->radii.size() != baselineMetadata.bendAnalysis.bends.size() ||
            !validStepName(qtPath(baselineMetadata.sourcePath.filename())) || originalSize == 0 ||
            originalSize > cad::StepImporter::maximumSourceBytes)
            return "Invalid original STEP for bend radius recipe";
        const auto &originalBends = baselineMetadata.bendAnalysis.bends;
        if (appliedRadius->axialRelief &&
            !validRadiusRelief(*appliedRadius->axialRelief, originalBends.size(),
                               [&](std::size_t i) { return originalBends[i].lengthMm; }))
            return "Invalid axial relief for bend radius recipe";
        if (!completeRadiusReliefBindings(document.metadata()))
            return "Axial relief does not match the bends in the active STEP";
        if (source.size() + originalSize >
            static_cast<std::size_t>(maximumProjectBytes - projectSignature.size()))
            return "Project exceeds size limit";
    }
    if (stop.stop_requested()) {
        return "Save cancelled";
    }
    const auto bytes =
        QByteArray::fromRawData(source.data(), static_cast<qsizetype>(source.size()));
    const auto material = unfold.material == core::SheetMaterial::MildSteel        ? "mild-steel"
                          : unfold.material == core::SheetMaterial::StainlessSteel ? "stainless"
                          : unfold.material == core::SheetMaterial::Aluminium      ? "aluminium"
                                                                                   : "unknown";
    QJsonObject unfoldJson{{QStringLiteral("material"), QLatin1String(material)},
                           {QStringLiteral("manualK"), unfold.manualK
                                                           ? QJsonValue(*unfold.manualK)
                                                           : QJsonValue(QJsonValue::Null)},
                           {QStringLiteral("referenceVersion"), unfold.referenceVersion}};
    if (!unfold.customMaterialName.empty())
        unfoldJson.insert(QStringLiteral("customMaterialName"),
                          QString::fromStdString(unfold.customMaterialName));
    QJsonArray assignments;
    const auto prepared = bendsJson(bends, assignments);
    const auto stepHash = QCryptographicHash::hash(bytes, QCryptographicHash::Sha256).toHex();
    QJsonObject modelDescription{
        {QStringLiteral("name"), qtPath(document.metadata().sourcePath.filename())},
        {QStringLiteral("sha256"), QString::fromLatin1(stepHash)}};
    if (bendRadiusVariant)
        modelDescription.insert(QStringLiteral("bendRadiusVariant"), true);
    if (profile) {
        modelDescription.insert(QStringLiteral("profile"), sheetProfileJson(*profile));
        modelDescription.insert(QStringLiteral("profileSha256"),
                                QString::fromLatin1(sheetProfileHash(*profile, stepHash)));
        if (radiusPolicy)
            modelDescription.insert(QStringLiteral("profileRadiusPolicy"),
                                    sheetProfileRadiusPolicyJson(*radiusPolicy));
        if (sheetProfileOrientationRadians != 0.)
            modelDescription.insert(QStringLiteral("profileOrientationRadians"),
                                    sheetProfileOrientationRadians);
    }
    const int version = appliedRadius && appliedRadius->axialRelief ? axialReliefProjectVersion
                        : profile                                   ? sheetProfileProjectVersion
                                                                    : compactProjectVersion;
    const QJsonObject root{{QStringLiteral("format"), QStringLiteral("3d-bending-simulator")},
                           {QStringLiteral("version"), version},
                           {QStringLiteral("units"), QStringLiteral("mm")},
                           {QStringLiteral("source"), modelDescription},
                           {QStringLiteral("parameters"),
                            QJsonObject{{QStringLiteral("unfold"), unfoldJson},
                                        {QStringLiteral("manualThicknessMm"),
                                         manualThicknessMm ? QJsonValue(*manualThicknessMm)
                                                           : QJsonValue(QJsonValue::Null)}}},
                           {QStringLiteral("bends"), prepared},
                           {QStringLiteral("toolAssignments"), assignments},
                           {QStringLiteral("drawing"), drawingSettingsJson(drawing)}};
    auto manifest = QCborMap::fromJsonObject(root);
    if (preferredDieGroove) {
        manifest.insert(
            QStringLiteral("preferredDieGroove"),
            QCborMap{{QStringLiteral("dieId"), QString::fromStdString(preferredDieGroove->dieId)},
                     {QStringLiteral("openingMm"), preferredDieGroove->openingMm}});
    }
    const auto cache = writeProjectDxf(dxf, dxfInputs(manifest), path);
    if (!cache.isEmpty())
        manifest.insert(QStringLiteral("dxf"), cache);
    auto model = manifest.value(QStringLiteral("source")).toMap();
    model.insert(QStringLiteral("data"), bytes);
    if (appliedRadius) {
        model.insert(QStringLiteral("bendRadiusRecipe"),
                     bendRadiusRecipeRecord(*appliedRadius, stepHash,
                                            manifest.value(QStringLiteral("parameters")).toMap()));
    }
    manifest.insert(QStringLiteral("source"), model);
    auto encoded = QCborValue(manifest).toCbor();
    if (!cache.isEmpty() && encoded.size() > maximumProjectBytes - projectSignature.size()) {
        manifest.remove(QStringLiteral("dxf"));
        encoded = QCborValue(manifest).toCbor();
    }
    if (encoded.size() > maximumProjectBytes - projectSignature.size())
        return "Project exceeds size limit";
    if (stop.stop_requested()) {
        return "Save cancelled";
    }
    QSaveFile file(qtPath(path));
    file.setDirectWriteFallback(false);
    if (!file.open(QIODevice::WriteOnly) ||
        file.write(projectSignature) != projectSignature.size() ||
        file.write(encoded) != encoded.size()) {
        return file.errorString().toStdString();
    }
    if (stop.stop_requested()) {
        file.cancelWriting();
        return "Save cancelled";
    }
    if (!file.commit()) {
        return file.errorString().toStdString();
    }
    return {};
}
} // namespace bending::project
