#include "bending/project/ProjectFiles.h"
#include "ProjectDrawingJson.h"
#include "ProjectDxfCbor.h"
#include "ToolJson.h"

#include <QCborMap>
#include <QCborValue>

#include <QCryptographicHash>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <algorithm>

#include <utility>

namespace bending::project {
namespace {
using namespace application;
constexpr qint64 maximumProjectBytes = 92 * 1024 * 1024;
constexpr int compactProjectVersion = 20;
constexpr int sheetProfileProjectVersion = 21;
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
    for (const auto &value : bendValues) {
        const auto bend = value.toObject();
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
    if (version < 1 || version > sheetProfileProjectVersion ||
        compact != (version >= compactProjectVersion))
        return ImportError{ImportErrorCode::UnsupportedProjectVersion,
                           "Supported project versions are 1 through 21",
                           {}};
    if (root.value(QStringLiteral("units")).toString() != QStringLiteral("mm") ||
        !root.value(QStringLiteral("source")).isObject() ||
        !root.value(QStringLiteral("parameters")).isObject()) {
        return invalid("Missing source, parameters or millimetre units");
    }
    const auto source = root.value(QStringLiteral("source")).toObject();
    const auto name = source.value(QStringLiteral("name")).toString();
    const auto suffix = qtPath(nativePath(name).extension()).toLower();
    if (name.isEmpty() || name.contains(QLatin1Char('/')) || name.contains(QLatin1Char('\\')) ||
        name.contains(QChar(0)) ||
        (suffix != QStringLiteral(".step") && suffix != QStringLiteral(".stp")) ||
        (!compact && !source.value(QStringLiteral("data")).isString()) ||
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
    auto loaded =
        importer_.readBytes(sourceBytes.toStdString(), absolute.parent_path() / nativePath(name),
                            stop, progress, std::move(profile));
    if (auto *error = std::get_if<cad::StepImportError>(&loaded)) {
        return std::move(*error);
    }
    DocumentPtr document(std::move(std::get<std::unique_ptr<const cad::CadDocument>>(loaded)));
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
    const auto &radiusPolicy =
        profile && !sheetProfileRadiusPolicy ? profile->radiusPolicy : sheetProfileRadiusPolicy;
    if (profile && (manualThicknessMm || !std::holds_alternative<core::SheetProfileGeometry>(
                                             core::buildSheetProfile(*profile))))
        return "Invalid drawn profile or its thickness";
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
    const QJsonObject root{
        {QStringLiteral("format"), QStringLiteral("3d-bending-simulator")},
        {QStringLiteral("version"), profile ? sheetProfileProjectVersion : compactProjectVersion},
        {QStringLiteral("units"), QStringLiteral("mm")},
        {QStringLiteral("source"), modelDescription},
        {QStringLiteral("parameters"),
         QJsonObject{{QStringLiteral("unfold"), unfoldJson},
                     {QStringLiteral("manualThicknessMm"), manualThicknessMm
                                                               ? QJsonValue(*manualThicknessMm)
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
