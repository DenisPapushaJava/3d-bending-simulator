#include "ProjectDxfCbor.h"

#include <QCborArray>
#include <QCryptographicHash>
#include <QDir>
#include <QFileInfo>
#include <algorithm>
#include <cmath>
#include <limits>

namespace bending::project {
namespace {
using namespace application;
constexpr int cacheVersion = 1;
constexpr int marksCacheVersion = 2;
constexpr int notchesCacheVersion = 3;
constexpr int nominalCirclesCacheVersion = 4;
constexpr qsizetype maximumCutItems = 32768;
constexpr qsizetype maximumBytes = 2 * 1024 * 1024;
constexpr double invalidNumber = std::numeric_limits<double>::quiet_NaN();

class DxfSnapshot final : public FlatPattern {
  public:
    FlatPatternInfo data;
    const FlatPatternInfo &info() const noexcept override {
        return data;
    }
};

QByteArray fingerprint(const QCborMap &inputs, const QByteArray &payload) {
    QCryptographicHash hash(QCryptographicHash::Sha256);
    hash.addData(QCborValue(inputs).toCbor(QCborValue::SortKeysInMaps));
    hash.addData(payload);
    return hash.result();
}

bool coordinate(double value) {
    return std::isfinite(value) && std::abs(value) <= 1.e8;
}

bool xy(const QCborArray &array, qsizetype index, PointMm &point) {
    point = {array.at(index).toDouble(invalidNumber), array.at(index + 1).toDouble(invalidNumber),
             0};
    return coordinate(point.x) && coordinate(point.y);
}

bool validNominalCircle(const FlatCutProfile &profile, const NominalCutCircle &circle) {
    const auto index = circle.loopIndex;
    return index > 0 && index < profile.loops.size() && profile.loops[index].radiusMm == 0 &&
           coordinate(circle.radiusMm) && circle.radiusMm > 0 && circle.centre.z == 0 &&
           coordinate(std::abs(circle.centre.x) + circle.radiusMm) &&
           coordinate(std::abs(circle.centre.y) + circle.radiusMm);
}

QCborArray writeNominalCircles(const FlatCutProfile &profile) {
    if (profile.nominalCircles.empty() || !profile.midThickness ||
        profile.nominalCircles.size() >= profile.loops.size())
        return {};
    std::vector<bool> used(profile.loops.size());
    QCborArray circles;
    for (const auto &circle : profile.nominalCircles) {
        if (!validNominalCircle(profile, circle) || used[circle.loopIndex])
            return {};
        used[circle.loopIndex] = true;
        circles.append(QCborArray{static_cast<qint64>(circle.loopIndex), circle.centre.x,
                                  circle.centre.y, circle.radiusMm});
    }
    return circles;
}

bool readNominalCircles(const QCborValue &value, FlatCutProfile &profile) {
    const auto circles = value.toArray();
    if (circles.isEmpty() || !profile.midThickness ||
        circles.size() >= static_cast<qsizetype>(profile.loops.size()))
        return false;
    std::vector<bool> used(profile.loops.size());
    for (const auto entry : circles) {
        const auto row = entry.toArray();
        if (row.size() != 4 || !row.at(0).isInteger())
            return false;
        const auto index = row.at(0).toInteger();
        if (index <= 0 || index >= static_cast<qint64>(profile.loops.size()))
            return false;
        NominalCutCircle circle{};
        circle.loopIndex = static_cast<std::size_t>(index);
        circle.radiusMm = row.at(3).toDouble(invalidNumber);
        if (!xy(row, 1, circle.centre) || !validNominalCircle(profile, circle) ||
            used[circle.loopIndex])
            return false;
        used[circle.loopIndex] = true;
        profile.nominalCircles.push_back(circle);
    }
    return true;
}

QCborMap cutData(const FlatPatternInfo &info) {
    QCborArray loops;
    qsizetype items = 0;
    for (const auto &loop : info.cutProfile->loops) {
        items += std::max<qsizetype>(1, static_cast<qsizetype>(loop.vertices.size()));
        if (items > maximumCutItems)
            return {};
        if (loop.radiusMm > 0) {
            loops.append(QCborArray{loop.centre.x, loop.centre.y, loop.radiusMm});
        } else {
            QCborArray vertices;
            for (const auto &vertex : loop.vertices) {
                vertices.append(vertex.point.x);
                vertices.append(vertex.point.y);
                vertices.append(vertex.bulge);
            }
            loops.append(vertices);
        }
    }
    QCborArray bends, indices;
    for (const auto &bend : info.bends) {
        const auto ends = bend.centreLine();
        bends.append(QCborArray{ends[0].x, ends[0].y, ends[1].x, ends[1].y});
        if (bend.bendIndex < maximumFlatBendSegments)
            indices.append(static_cast<qint64>(bend.bendIndex));
    }
    QCborMap data{{QStringLiteral("loops"), loops},
                  {QStringLiteral("bends"), bends},
                  {QStringLiteral("blind"), qint64(info.cutProfile->blindOpenings)},
                  {QStringLiteral("mid"), info.cutProfile->midThickness}};
    if (!indices.isEmpty() && indices.size() == bends.size())
        data.insert(QStringLiteral("bendIndices"), indices);
    const auto circles = writeNominalCircles(*info.cutProfile);
    if (!circles.isEmpty())
        data.insert(QStringLiteral("nominalCircles"), circles);
    return data;
}

FlatPatternPtr readCutData(const QCborMap &data, qint64 version) {
    const auto loops = data.value(QStringLiteral("loops")).toArray();
    const auto bendLines = data.value(QStringLiteral("bends")).toArray();
    const auto indexData = data.value(QStringLiteral("bendIndices"));
    const auto indices = indexData.toArray();
    const auto blind = data.value(QStringLiteral("blind")).toInteger(-1);
    const auto mid = data.value(QStringLiteral("mid"));
    if (loops.isEmpty() || loops.size() > maximumCutItems || !mid.isBool() || blind < 0 ||
        blind > maximumCutItems ||
        bendLines.size() > static_cast<qsizetype>(maximumFlatBendSegments) ||
        !data.value(QStringLiteral("bends")).isArray() ||
        (!indexData.isUndefined() && (!indexData.isArray() || indices.size() != bendLines.size())))
        return {};
    auto profile = std::make_shared<FlatCutProfile>();
    profile->blindOpenings = static_cast<std::size_t>(blind);
    profile->midThickness = mid.toBool();
    qsizetype items = 0;
    for (const auto value : loops) {
        const auto points = value.toArray();
        if (points.size() < 3 || points.size() % 3 != 0 ||
            (items += points.size() / 3) > maximumCutItems)
            return {};
        FlatCutLoop loop;
        if (points.size() == 3) {
            loop.radiusMm = points.at(2).toDouble(invalidNumber);
            if (!xy(points, 0, loop.centre) || !coordinate(loop.radiusMm) || loop.radiusMm <= 0)
                return {};
        } else {
            for (qsizetype i = 0; i < points.size(); i += 3) {
                FlatCutVertex vertex;
                vertex.bulge = points.at(i + 2).toDouble(invalidNumber);
                if (!xy(points, i, vertex.point) || !coordinate(vertex.bulge))
                    return {};
                loop.vertices.push_back(vertex);
            }
            for (std::size_t i = 0; i < loop.vertices.size(); ++i) {
                const auto &a = loop.vertices[i].point;
                const auto &b = loop.vertices[(i + 1) % loop.vertices.size()].point;
                if (a.x == b.x && a.y == b.y)
                    return {};
            }
        }
        profile->loops.push_back(std::move(loop));
    }
    if (version == nominalCirclesCacheVersion &&
        !readNominalCircles(data.value(QStringLiteral("nominalCircles")), *profile))
        return {};
    auto flat = std::make_shared<DxfSnapshot>();
    flat->data.cutProfile = std::move(profile);
    for (qsizetype i = 0; i < bendLines.size(); ++i) {
        const auto line = bendLines.at(i).toArray();
        FlatBend bend{};
        if (line.size() != 4 || !xy(line, 0, bend.start) || !xy(line, 2, bend.end) ||
            bend.lengthMm() <= 1.e-8)
            return {};
        // Old snapshots store axes in layout order, which is not the bend numbering.
        bend.bendIndex = maximumFlatBendSegments;
        if (!indexData.isUndefined()) {
            const auto index = indices.at(i).toInteger(-1);
            if (!indices.at(i).isInteger() || index < 0 ||
                index >= static_cast<qint64>(maximumFlatBendSegments))
                return {};
            bend.bendIndex = static_cast<std::size_t>(index);
        }
        flat->data.bends.push_back(bend);
    }
    return flat;
}

QString exportReferenceKey(bool rotated, bool mirrored) {
    return rotated    ? QStringLiteral("orientedExport")
           : mirrored ? QStringLiteral("mirroredExport")
                      : QStringLiteral("export");
}

bool validFileSha256(const std::string &sha256) {
    return sha256.size() == 64 && std::all_of(sha256.begin(), sha256.end(), [](char c) {
               return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
           });
}

QCborMap writeReference(const DxfExportReference &ref, const std::filesystem::path &project) {
    const QFileInfo file(ref.path);
    const QDir folder = QFileInfo(project).absoluteDir();
    const auto absolute = file.absoluteFilePath();
    const auto relative = folder.relativeFilePath(absolute);
    const bool local =
        !QDir::isAbsolutePath(relative) && !relative.startsWith(QStringLiteral("../"));
    QCborMap data{{QStringLiteral("path"), local ? relative : absolute},
                  {QStringLiteral("relative"), local},
                  {QStringLiteral("includeBends"), ref.includeBends},
                  {QStringLiteral("layer"), QString::fromStdString(ref.bendLayer)},
                  {QStringLiteral("color"), ref.bendColor}};
    if (ref.includeBends && ref.bendMarkCount >= 2)
        data.insert(QStringLiteral("bendMarkCount"), ref.bendMarkCount);
    if (!ref.includeBends && ref.bendNotchDiameterMm)
        data.insert(QStringLiteral("bendNotchDiameterMm"), *ref.bendNotchDiameterMm);
    if (ref.nominalCircleHoles)
        data.insert(QStringLiteral("nominalCircleHoles"), true);
    if (ref.mirrorX)
        data.insert(QStringLiteral("mirrorX"), true);
    if (ref.mirrorY)
        data.insert(QStringLiteral("mirrorY"), true);
    if (ref.clockwiseQuarterTurns != 0)
        data.insert(QStringLiteral("clockwiseQuarterTurns"), ref.clockwiseQuarterTurns);
    if (validFileSha256(ref.sha256))
        data.insert(QStringLiteral("fileSha256"), QString::fromStdString(ref.sha256));
    return data;
}

std::optional<DxfExportReference> readReference(const QCborMap &ref,
                                                const std::filesystem::path &project) {
    const auto path = ref.value(QStringLiteral("path")).toString();
    const auto clean = QDir::cleanPath(path);
    const auto layer = ref.value(QStringLiteral("layer")).toString();
    const auto color = ref.value(QStringLiteral("color")).toInteger();
    const auto bends = ref.value(QStringLiteral("includeBends"));
    const auto relative = ref.value(QStringLiteral("relative"));
    const auto marks = ref.value(QStringLiteral("bendMarkCount"));
    const auto markCount = marks.toInteger(-1);
    const auto notches = ref.value(QStringLiteral("bendNotchDiameterMm"));
    const auto diameter = notches.toDouble(invalidNumber);
    const auto nominal = ref.value(QStringLiteral("nominalCircleHoles"));
    const auto mirrorX = ref.value(QStringLiteral("mirrorX"));
    const auto mirrorY = ref.value(QStringLiteral("mirrorY"));
    const auto rotation = ref.value(QStringLiteral("clockwiseQuarterTurns"));
    const auto quarterTurns = rotation.toInteger(0);
    if (path.size() > 32768 || path.contains(QChar::Null) ||
        !clean.endsWith(QStringLiteral(".dxf"), Qt::CaseInsensitive) || !relative.isBool() ||
        (relative.toBool() &&
         (QDir::isAbsolutePath(clean) || clean.startsWith(QStringLiteral("../")))) ||
        !bends.isBool() || layer.size() > 63 || color < 1 || color > 255 ||
        (!marks.isUndefined() && (!marks.isInteger() || !bends.toBool() || markCount < 2 ||
                                  markCount > std::numeric_limits<int>::max())) ||
        (!notches.isUndefined() &&
         (bends.toBool() || !marks.isUndefined() || !coordinate(diameter) || diameter <= 0)) ||
        (!nominal.isUndefined() && !nominal.isBool()) ||
        (!mirrorX.isUndefined() && !mirrorX.isBool()) ||
        (!mirrorY.isUndefined() && !mirrorY.isBool()) ||
        (!rotation.isUndefined() &&
         (!rotation.isInteger() || quarterTurns < 0 || quarterTurns > 3)))
        return {};
    const auto resolved =
        relative.toBool() ? QFileInfo(project).absoluteDir().absoluteFilePath(clean) : clean;
    auto sha256 = ref.value(QStringLiteral("fileSha256")).toString().toStdString();
    if (!validFileSha256(sha256))
        sha256.clear();
    return DxfExportReference{QFileInfo(resolved).filesystemFilePath(),
                              bends.toBool(),
                              layer.toStdString(),
                              static_cast<int>(color),
                              marks.isUndefined() ? 0 : static_cast<int>(markCount),
                              notches.isUndefined() ? std::nullopt : std::optional{diameter},
                              nominal.toBool(),
                              mirrorX.toBool(),
                              mirrorY.toBool(),
                              static_cast<int>(quarterTurns),
                              std::move(sha256)};
}
} // namespace

QCborMap writeProjectDxf(const ProjectDxf &dxf, const QCborMap &inputs,
                         const std::filesystem::path &project) {
    if (!dxf.flat || !dxf.flat->info().cutProfile || dxf.flat->info().cutProfile->loops.empty())
        return {};
    auto data = cutData(dxf.flat->info());
    if (data.isEmpty())
        return {};
    const bool hasNominal = data.contains(QStringLiteral("nominalCircles"));
    auto version = hasNominal ? nominalCirclesCacheVersion : cacheVersion;
    if (dxf.exported && QFileInfo(dxf.exported->path).isAbsolute() &&
        (!dxf.exported->nominalCircleHoles || hasNominal) &&
        dxf.exported->clockwiseQuarterTurns >= 0 && dxf.exported->clockwiseQuarterTurns <= 3) {
        const auto reference = writeReference(*dxf.exported, project);
        if (!hasNominal && reference.contains(QStringLiteral("bendNotchDiameterMm")))
            version = notchesCacheVersion;
        else if (!hasNominal && reference.contains(QStringLiteral("bendMarkCount")))
            version = marksCacheVersion;
        // Older readers disregard references for orientations they do not recognize.
        data.insert(exportReferenceKey(dxf.exported->clockwiseQuarterTurns != 0,
                                       dxf.exported->mirrorX || dxf.exported->mirrorY),
                    reference);
    }
    const auto payload = QCborValue(data).toCbor();
    if (payload.size() > maximumBytes)
        return {};
    return {{QStringLiteral("version"), version},
            {QStringLiteral("payload"), payload},
            {QStringLiteral("sha256"), fingerprint(inputs, payload)}};
}

ProjectDxf readProjectDxf(const QCborValue &value, const QCborMap &inputs,
                          const std::filesystem::path &project) {
    const auto record = value.toMap();
    const auto version = record.value(QStringLiteral("version")).toInteger();
    if (version != cacheVersion && version != marksCacheVersion && version != notchesCacheVersion &&
        version != nominalCirclesCacheVersion)
        return {};
    const auto payload = record.value(QStringLiteral("payload")).toByteArray();
    if (payload.isEmpty() || payload.size() > maximumBytes ||
        fingerprint(inputs, payload) != record.value(QStringLiteral("sha256")).toByteArray())
        return {};
    QCborParserError error;
    const auto data = QCborValue::fromCbor(payload, &error).toMap();
    if (error.error != QCborError::NoError || error.offset != payload.size())
        return {};
    auto flat = readCutData(data, version);
    if (!flat)
        return {};
    const bool rotated = data.contains(QStringLiteral("orientedExport"));
    const bool mirrored = data.contains(QStringLiteral("mirroredExport"));
    if ((rotated && mirrored) || ((rotated || mirrored) && data.contains(QStringLiteral("export"))))
        return {std::move(flat), {}};
    const auto key = exportReferenceKey(rotated, mirrored);
    auto reference = readReference(data.value(key).toMap(), project);
    if (reference &&
        (exportReferenceKey(reference->clockwiseQuarterTurns != 0,
                            reference->mirrorX || reference->mirrorY) != key ||
         (reference->nominalCircleHoles && flat->info().cutProfile->nominalCircles.empty())))
        reference.reset();
    return {std::move(flat), std::move(reference)};
}
} // namespace bending::project
