#include "ProjectFormatFixtures.h"
#include "ToolFixtures.h"
#include "bending/application/DocumentSession.h"
#include "bending/cad/SheetProfileBuilder.h"
#include "bending/cad/StepImporter.h"
#include "bending/project/ProjectFiles.h"
#include "bending/project/ToolCatalog.h"

#include <QCoreApplication>
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QTemporaryDir>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string_view>

namespace {
using namespace bending::application;
void require(bool value, const char *message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}
std::filesystem::path nativePath(const QString &path) {
#ifdef _WIN32
    return std::filesystem::path(path.toStdWString());
#else
    return std::filesystem::path(path.toUtf8().toStdString());
#endif
}
QByteArray read(const QString &path) {
    QFile file(path);
    require(file.open(QIODevice::ReadOnly), "Cannot open fixture");
    return file.readAll();
}
void write(const QString &path, const QByteArray &data) {
    QFile file(path);
    require(file.open(QIODevice::WriteOnly) && file.write(data) == data.size(),
            "Cannot write fixture");
}
QJsonObject withoutWorkpieceOrientation(QJsonObject root) {
    auto bends = root.value("bends").toArray();
    for (qsizetype i = 0; i < bends.size(); ++i) {
        auto entry = bends[i].toObject();
        entry.remove("workpieceReversed");
        entry.remove("workpieceOffsetMm");
        bends[i] = entry;
    }
    root.insert("bends", bends);
    return root;
}
void testNominalDxfCache(const bending::project::ProjectFiles &files, const Document &document,
                         const QString &folder) {
    class Snapshot final : public FlatPattern {
      public:
        FlatPatternInfo data;
        const FlatPatternInfo &info() const noexcept override {
            return data;
        }
    };
    auto profile = std::make_shared<FlatCutProfile>();
    profile->midThickness = true;
    profile->loops = {
        {{{{0, 0, 0}}, {{40, 0, 0}}, {{40, 40, 0}}, {{0, 40, 0}}}},
        {{{{20, 10, 0}, .415}, {{30, 20, 0}, .415}, {{20, 30, 0}, .415}, {{10, 20, 0}, .41}}},
        {{{{31, 31, 0}}, {{34, 31, 0}}, {{34, 34, 0}}, {{31, 34, 0}}}},
    };
    profile->nominalCircles = {{1, {20, 20, 0}, 10}};
    auto flat = std::make_shared<Snapshot>();
    flat->data.cutProfile = profile;
    const auto path = folder + QStringLiteral("/nominal.bend");
    const auto exported = nativePath(folder + QStringLiteral("/circle.dxf"));
    ProjectDxf dxf{flat, DxfExportReference{exported, true, "BEND", 1, 0, {}, true, true, false}};
    dxf.exported->sha256 =
        QCryptographicHash::hash("DXF identity", QCryptographicHash::Sha256).toHex().toStdString();
    require(!files.save(nativePath(path), document, {}, {}, {}, {}, {}, dxf),
            "Cannot save optional nominal DXF geometry");
    const auto rebound = files.load(nativePath(path), {}, {});
    const auto &cache = std::get<OpenedProject>(rebound).dxf;
    require(cache.flat && cache.exported && cache.exported->path == exported &&
                cache.exported->nominalCircleHoles && cache.exported->mirrorX &&
                !cache.exported->mirrorY && cache.exported->clockwiseQuarterTurns == 0 &&
                cache.exported->sha256 == dxf.exported->sha256,
            "DXF export history lost its geometry mode, mirror orientation or identity");
    const auto &roundTrip = *cache.flat->info().cutProfile;
    require(roundTrip.loops.size() == 3 && roundTrip.loops[1].radiusMm == 0 &&
                roundTrip.nominalCircles.size() == 1 &&
                roundTrip.nominalCircles[0].loopIndex == 1 &&
                roundTrip.nominalCircles[0].centre.x == 20 &&
                roundTrip.nominalCircles[0].centre.y == 20 &&
                roundTrip.nominalCircles[0].radiusMm == 10,
            "The cached alternative did not preserve the checked source geometry");

    auto root = project_fixture::compactRoot(read(path));
    auto record = root.value("dxf").toMap();
    require(record.value("version").toInteger() == 4, "Expected the nominal DXF cache version");
    const auto data = QCborValue::fromCbor(record.value("payload").toByteArray()).toMap();
    const auto mirrored = data.value("mirroredExport").toMap();
    require(mirrored.value("mirrorX").toBool() && data.value("export").isUndefined(),
            "Older projects could mistake a reflected DXF for an ordinary export");
    const QCborMap inputs{
        {QStringLiteral("source"), root.value("source").toMap().value(QStringLiteral("sha256"))},
        {QStringLiteral("parameters"), root.value(QStringLiteral("parameters"))}};
    const auto rewriteCache = [&](const QCborMap &contents) {
        const auto payload = QCborValue(contents).toCbor();
        QCryptographicHash hash(QCryptographicHash::Sha256);
        hash.addData(QCborValue(inputs).toCbor(QCborValue::SortKeysInMaps));
        hash.addData(payload);
        record.insert(QStringLiteral("payload"), payload);
        record.insert(QStringLiteral("sha256"), hash.result());
        root.insert(QStringLiteral("dxf"), record);
        write(path, project_fixture::compactBytes(root));
    };
    for (const QCborArray &invalid :
         {QCborArray{QCborArray{0, 20, 20, 10}},
          QCborArray{QCborArray{1, 20, 20, 10}, QCborArray{1, 20, 20, 10}},
          QCborArray{QCborArray{1, 20, 20, 0}}}) {
        auto changed = data;
        changed.insert(QStringLiteral("nominalCircles"), invalid);
        rewriteCache(changed);
        const auto rejected = files.load(nativePath(path), {}, {});
        require(!std::get<OpenedProject>(rejected).dxf.flat,
                "Malformed circle alternative passed the project cache checks");
    }
    const auto requireNoExportReference = [&](const QCborMap &changed) {
        rewriteCache(changed);
        const auto rejected = files.load(nativePath(path), {}, {});
        const auto &cached = std::get<OpenedProject>(rejected).dxf;
        require(cached.flat && !cached.exported,
                "A malformed export reference was retained or invalidated valid cut geometry");
    };
    for (const QCborValue &invalid :
         {QCborValue(QCborValue::Undefined), QCborValue(1), QCborValue(QString(64, u'z')),
          QCborValue(QStringLiteral("short"))}) {
        auto changed = data;
        auto history = mirrored;
        history.insert(QStringLiteral("fileSha256"), invalid);
        changed.insert(QStringLiteral("mirroredExport"), history);
        rewriteCache(changed);
        const auto reopened = files.load(nativePath(path), {}, {});
        const auto &cached = std::get<OpenedProject>(reopened).dxf;
        require(cached.flat && cached.exported && cached.exported->path == exported &&
                    cached.exported->sha256.empty(),
                "An absent or invalid digest must keep only the export history");
    }
    auto changed = data;
    auto wrongFlags = mirrored;
    wrongFlags.insert(QStringLiteral("mirrorY"), 1);
    changed.insert(QStringLiteral("mirroredExport"), wrongFlags);
    requireNoExportReference(changed);
    changed = data;
    changed.insert(QStringLiteral("export"), mirrored);
    requireNoExportReference(changed);

    const auto saveRotated = [&](int quarterTurns) {
        dxf.exported->clockwiseQuarterTurns = quarterTurns;
        require(!files.save(nativePath(path), document, {}, {}, {}, {}, {}, dxf),
                "Cannot save the rotated DXF reference");
        const auto reopened = files.load(nativePath(path), {}, {});
        const auto &cached = std::get<OpenedProject>(reopened).dxf;
        require(cached.flat && cached.exported && cached.exported->path == exported &&
                    cached.exported->mirrorX && !cached.exported->mirrorY &&
                    cached.exported->clockwiseQuarterTurns == quarterTurns &&
                    cached.exported->sha256 == dxf.exported->sha256,
                "The saved DXF reference lost its rotation or identity");
        const auto contents = project_fixture::compactRoot(read(path)).value("dxf").toMap();
        return QCborValue::fromCbor(contents.value("payload").toByteArray()).toMap();
    };
    for (int quarterTurns : {1, 2, 3}) {
        auto rotated = saveRotated(quarterTurns);
        const auto oriented = rotated.take(QStringLiteral("orientedExport")).toMap();
        auto originalGeometry = data;
        originalGeometry.remove(QStringLiteral("mirroredExport"));
        require(oriented.value("clockwiseQuarterTurns").toInteger() == quarterTurns &&
                    rotated == originalGeometry,
                "Rotation changed the source cut cache or exposed the link to older readers");
    }
    const auto rotated = saveRotated(1);
    auto oriented = rotated.value("orientedExport").toMap();
    for (const QCborValue &invalid :
         {QCborValue(-1), QCborValue(0), QCborValue(4), QCborValue(true)}) {
        auto malformed = rotated;
        oriented.insert(QStringLiteral("clockwiseQuarterTurns"), invalid);
        malformed.insert(QStringLiteral("orientedExport"), oriented);
        requireNoExportReference(malformed);
    }
    dxf.exported->clockwiseQuarterTurns = 0;

    profile->nominalCircles.clear();
    require(!files.save(nativePath(path), document, {}, {}, {}, {}, {}, dxf),
            "Cannot save an ordinary DXF cache with a stale nominal reference");
    require(project_fixture::compactRoot(read(path)).value("dxf").toMap().value("version") == 1,
            "An ordinary profile must keep the original cache version");
    const auto ordinary = files.load(nativePath(path), {}, {});
    const auto &ordinaryCache = std::get<OpenedProject>(ordinary).dxf;
    require(ordinaryCache.flat && ordinaryCache.flat->info().cutProfile->nominalCircles.empty() &&
                !ordinaryCache.exported,
            "Ordinary cache kept an unavailable nominal export reference");

    profile->loops[1] = {{}, {20, 20, 0}, 10};
    profile->nominalCircles = {{1, {20, 20, 0}, 10}};
    dxf.exported->nominalCircleHoles = false;
    dxf.exported->mirrorX = false;
    require(!files.save(nativePath(path), document, {}, {}, {}, {}, {}, dxf),
            "Cannot save already-round cut geometry");
    const auto alreadyRound = files.load(nativePath(path), {}, {});
    const auto &roundCache = std::get<OpenedProject>(alreadyRound).dxf;
    require(roundCache.flat && roundCache.flat->info().cutProfile->loops[1].radiusMm == 10 &&
                roundCache.flat->info().cutProfile->nominalCircles.empty() && roundCache.exported &&
                roundCache.exported->path == exported && !roundCache.exported->mirrorX &&
                !roundCache.exported->mirrorY && roundCache.exported->clockwiseQuarterTurns == 0,
            "A canonical circle or its ordinary export reference was lost from the DXF cache");
}

void testSheetProfileProject() {
    using namespace bending;
    project::ProjectFiles files;
    QTemporaryDir directory;
    require(directory.isValid(), "Cannot create a drawn profile test folder");
    const auto path = directory.filePath(QStringLiteral("Профиль.bend"));
    const auto name = nativePath(QStringLiteral("Мой уголок.step"));
    const core::SheetProfile recipe{2, 300.5, {40, 30.25}, {{90, false, 2}}};
    const core::UnfoldSettings unfold{core::SheetMaterial::MildSteel, 0.43};
    auto generated = cad::SheetProfileBuilder{}.build(recipe, name, {}, {});
    DocumentSession session;
    session.complete(session.beginImport(name), std::move(generated));
    require(session.document() && session.document()->metadata().sheetProfile == recipe &&
                session.bends().size() == 1,
            "Generated profile did not reach the document");
    const auto assignment = tool_fixture::pair();
    require(session.setBendToolAssignment(0, assignment), "Cannot assign drawn profile tool");
    auto bends = session.bends();
    bends.front().strokePartition = 1;
    require(!files.save(nativePath(path), *session.document(), {}, bends, {}, unfold),
            "Cannot save the drawn profile");
    const auto bytes = read(path);
    const auto manifest = project_fixture::compactRoot(bytes, 21);
    const auto model = manifest.value("source").toMap();
    require(manifest.value("version").toInteger() == 21 && model.value("profile").isMap() &&
                model.value("data").isByteArray() &&
                model.value("profileOrientationRadians").isUndefined() &&
                manifest.value("preferredDieGroove").isUndefined(),
            "The editable profile or its portable geometry snapshot was lost");
    auto restored = files.load(nativePath(path), {}, {});
    const auto &project = std::get<OpenedProject>(restored);
    require(project.document->metadata().sheetProfile == recipe &&
                project.document->metadata().sourcePath.filename() == name &&
                project.document->sourceStep() == session.document()->sourceStep() &&
                !project.manualThicknessMm && project.unfold == unfold &&
                project.sheetProfileOrientationRadians == 0. && !project.preferredDieGroove &&
                project.bends.size() == 1 && project.bends.front().strokePartition == 1 &&
                project.bends.front().catalogTools == assignment,
            "Profile sizes, material, or bend preparation changed on reopening");
    require(files.save(nativePath(path), *project.document, 2.0, {}, {}, unfold).has_value() &&
                read(path) == bytes,
            "A drawn profile accepted a second thickness source");

    const auto orientedPath = directory.filePath(QStringLiteral("Поворачиваемый профиль.bend"));
    constexpr double angle = -std::numbers::pi / 4.;
    const core::PreferredDieGroove preferred{"unavailable-catalog-die", 22.};
    require(!files.save(nativePath(orientedPath), *project.document, {}, bends, {}, unfold, {}, {},
                        angle, preferred),
            "Cannot save the drawn profile settings");
    auto orientedManifest = project_fixture::compactRoot(read(orientedPath), 21);
    auto orientedModel = orientedManifest.value("source").toMap();
    require(orientedModel.take(QStringLiteral("profileOrientationRadians")).toDouble() == angle &&
                orientedModel == model,
            "Changing the canvas orientation changed the embedded STEP or the recipe binding");
    const auto orientedResult = files.load(nativePath(orientedPath), {}, {});
    const auto &oriented = std::get<OpenedProject>(orientedResult);
    require(oriented.sheetProfileOrientationRadians == angle &&
                oriented.preferredDieGroove == preferred &&
                oriented.document->metadata().sheetProfile == recipe &&
                oriented.bends.front().catalogTools == assignment,
            "Opening the drawn profile lost its settings or changed assigned tooling");

    orientedModel.insert(QStringLiteral("profileOrientationRadians"), 4.);
    orientedManifest.insert(QStringLiteral("source"), orientedModel);
    orientedManifest.insert(QStringLiteral("preferredDieGroove"),
                            QCborMap{{QStringLiteral("dieId"), QStringLiteral("unavailable")},
                                     {QStringLiteral("openingMm"), -22.}});
    write(orientedPath, project_fixture::compactBytes(orientedManifest));
    const auto malformedResult = files.load(nativePath(orientedPath), {}, {});
    const auto &malformed = std::get<OpenedProject>(malformedResult);
    require(malformed.sheetProfileOrientationRadians == 0. && !malformed.preferredDieGroove &&
                malformed.document->metadata().sheetProfile == recipe,
            "Invalid optional sketch settings must fall back while keeping the profile");

    const auto reject = [&](const QCborMap &invalid) {
        write(path, project_fixture::compactBytes(invalid));
        const auto result = files.load(nativePath(path), {}, {});
        require(std::holds_alternative<ImportError>(result) &&
                    std::get<ImportError>(result).code == ImportErrorCode::InvalidProject,
                "Malformed or unbound sheet profile was accepted");
    };
    auto invalid = manifest;
    auto source = manifest.value("source").toMap();
    auto shape = source.value("profile").toMap();
    shape.insert(QStringLiteral("flangeMm"), QCborArray{41, 30.25});
    source.insert(QStringLiteral("profile"), shape);
    invalid.insert(QStringLiteral("source"), source);
    reject(invalid);
    shape.insert(QStringLiteral("bends"), QCborArray{true});
    source.insert(QStringLiteral("profile"), shape);
    invalid.insert(QStringLiteral("source"), source);
    reject(invalid);
    source.remove(QStringLiteral("profile"));
    invalid.insert(QStringLiteral("source"), source);
    reject(invalid);

    invalid = manifest;
    invalid.insert(QStringLiteral("version"), 20);
    reject(invalid);
    invalid = manifest;
    auto parameters = manifest.value("parameters").toMap();
    parameters.insert(QStringLiteral("manualThicknessMm"), 2);
    invalid.insert(QStringLiteral("parameters"), parameters);
    reject(invalid);

    auto changed = *project.document->metadata().sheetProfile;
    changed.flangeMm.back() = 50;
    generated = cad::SheetProfileBuilder{}.build(changed, name, {}, {});
    const auto edited = resultDocument(generated);
    require(edited && edited->sourceStep() != project.document->sourceStep() &&
                !files.save(nativePath(path), *edited, {}, {}, {}, unfold),
            "Editing the profile did not replace its saved geometry");
    const auto editedProject = files.load(nativePath(path), {}, {});
    require(std::get<OpenedProject>(editedProject).document->metadata().sheetProfile == changed,
            "The updated profile could not be edited after reopening");
}

void testSheetProfileRadiusPolicy() {
    using namespace bending;
    project::ProjectFiles files;
    QTemporaryDir directory;
    require(directory.isValid(), "Cannot create a profile radius test folder");
    const auto path = directory.filePath(QStringLiteral("Profile.bend"));
    const core::SheetProfile recipe{2.,
                                    300.,
                                    {40., 65., 40.},
                                    {{90., true, 2.}, {90., true, 2.}},
                                    core::SheetProfileRadiusPolicy{2., true, {true, false}}};
    const auto generated = cad::SheetProfileBuilder{}.build(recipe, "Profile.step", {}, {});
    const auto document = resultDocument(generated);
    require(document && !files.save(nativePath(path), *document, {}, {}, {}),
            "Cannot save the profile with a radius policy");
    const auto manifest = project_fixture::compactRoot(read(path), 21);
    auto source = manifest.value("source").toMap();
    const auto policy = source.take(QStringLiteral("profileRadiusPolicy")).toMap();
    require(policy.value("followsCommon").toArray() == QCborArray{true, false},
            "Equal radii lost their separate editing modes in the file");
    const auto restored = files.load(nativePath(path), {}, {});
    require(std::get<OpenedProject>(restored).document->metadata().sheetProfile == recipe,
            "The radius policy did not survive reopening");

    auto settingsOnly = recipe;
    settingsOnly.radiusPolicy->followsDie = false;
    settingsOnly.radiusPolicy->followsCommon[1] = true;
    require(!files.save(nativePath(path), *document, {}, {}, {}, {}, {}, {}, 0., {},
                        settingsOnly.radiusPolicy),
            "Cannot save only the editing mode");
    const auto updated = project_fixture::compactRoot(read(path), 21);
    auto updatedSource = updated.value("source").toMap();
    updatedSource.remove(QStringLiteral("profileRadiusPolicy"));
    require(updatedSource == source, "Changing the editing mode changed the geometry snapshot");
    const auto updatedProject = files.load(nativePath(path), {}, {});
    require(std::get<OpenedProject>(updatedProject).document->metadata().sheetProfile ==
                settingsOnly,
            "Reopening ignored the updated editing mode");

    auto legacyRecipe = recipe;
    legacyRecipe.radiusPolicy.reset();
    auto changed = manifest;
    const auto checkFallback = [&] {
        changed.insert(QStringLiteral("source"), source);
        write(path, project_fixture::compactBytes(changed));
        const auto opened = files.load(nativePath(path), {}, {});
        require(std::get<OpenedProject>(opened).document->metadata().sheetProfile == legacyRecipe,
                "Missing or malformed editing settings changed the saved profile");
    };
    checkFallback();
    auto mismatch = policy;
    mismatch.insert(QStringLiteral("commonRadiusMm"), 3.);
    source.insert(QStringLiteral("profileRadiusPolicy"), mismatch);
    checkFallback();
    mismatch = policy;
    mismatch.insert(QStringLiteral("followsCommon"), QCborArray{true});
    source.insert(QStringLiteral("profileRadiusPolicy"), mismatch);
    checkFallback();
}

void testBendRadiusVariantProject() {
    using namespace bending;
    project::ProjectFiles files;
    QTemporaryDir directory;
    require(directory.isValid(), "Cannot create a radius variant test folder");
    const auto source = read(QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/bend-90-6mm.step");
    const auto logicalPath = nativePath(QStringLiteral("Уголок — вариант R.step"));
    cad::StepImporter importer;
    auto imported = importer.readBytes(source.toStdString(), logicalPath);
    auto marked = importer.readBendRadiusVariant(source.toStdString(), logicalPath);
    if (const auto *error = std::get_if<cad::StepImportError>(&marked))
        throw std::runtime_error(error->detail);
    const auto &ordinary = std::get<std::unique_ptr<const cad::CadDocument>>(imported);
    const auto &variant = std::get<std::unique_ptr<const cad::CadDocument>>(marked);
    require(!ordinary->metadata().bendRadiusVariant && variant->metadata().bendRadiusVariant &&
                variant->sourceStep() == ordinary->sourceStep(),
            "The radius variant marker changed the embedded STEP or the plain import");
    const auto path = directory.filePath(QStringLiteral("Вариант.bend"));
    require(!files.save(nativePath(path), *variant, {}, {}, {}), "Cannot save radius variant");
    const auto reopened = resultDocument(files.load(nativePath(path), {}, {}));
    require(reopened && reopened->metadata().bendRadiusVariant &&
                reopened->metadata().sourcePath.filename() == logicalPath &&
                reopened->sourceStep() == variant->sourceStep(),
            "Radius variant identity or geometry was lost when reopening");
    auto manifest = project_fixture::compactRoot(read(path));
    auto embedded = manifest.value("source").toMap();
    require(manifest.value("version").toInteger() == 20 &&
                embedded.value("bendRadiusVariant").toBool(),
            "Radius variant did not use the portable STEP format");
    embedded.insert(QStringLiteral("bendRadiusVariant"), QStringLiteral("true"));
    manifest.insert(QStringLiteral("source"), embedded);
    write(path, project_fixture::compactBytes(manifest));
    const auto rejected = files.load(nativePath(path), {}, {});
    const auto *error = std::get_if<ImportError>(&rejected);
    require(error && error->code == ImportErrorCode::InvalidProject,
            "An untyped radius variant marker was accepted");
    const auto plate = read(QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/plate-inch.stp");
    require(std::holds_alternative<cad::StepImportError>(
                importer.readBendRadiusVariant(plate.toStdString(), "plate.stp")),
            "A flat STEP cannot be registered as a bend radius variant");
}

void testBendRadiusRecipeProject() {
    using namespace bending;
    project::ProjectFiles files;
    QTemporaryDir directory;
    require(directory.isValid(), "Cannot create a radius recipe test folder");
    const auto sourceBytes = read(QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/channel-2mm.step");
    const auto originalName = nativePath(QStringLiteral("Исходный швеллер.stp"));
    const auto activeName = nativePath(QStringLiteral("Швеллер — R8,43.step"));
    const cad::StepImporter importer;
    auto imported = importer.readBytes(sourceBytes.toStdString(), originalName);
    const DocumentPtr baseline(
        std::move(std::get<std::unique_ptr<const cad::CadDocument>>(imported)));
    class ReorderedSource final : public Document {
      public:
        explicit ReorderedSource(DocumentPtr source)
            : source_(std::move(source)), metadata_(source_->metadata()) {
            std::reverse(metadata_.bendAnalysis.bends.begin(), metadata_.bendAnalysis.bends.end());
        }
        const DocumentMetadata &metadata() const noexcept override {
            return metadata_;
        }
        const std::vector<FaceInfo> &faces() const noexcept override {
            return source_->faces();
        }
        std::string_view sourceStep() const noexcept override {
            return source_->sourceStep();
        }

      private:
        DocumentPtr source_;
        DocumentMetadata metadata_;
    };
    const auto reordered = std::make_shared<const ReorderedSource>(baseline);
    const auto generated = resultDocument(cad::SheetProfileBuilder{}.build(
        core::SheetProfile{2., 80., {40., 35., 25.}, {{90., true, 8.43}, {90., true, 2.}}},
        activeName, {}, {}));
    require(generated && !generated->sourceStep().empty(), "Cannot generate active STEP fixture");
    const auto activeBytes = std::string(generated->sourceStep());
    const auto path = directory.filePath(QStringLiteral("Радиус и отверстия.bend"));
    QCborMap preserveManifest;
    for (const auto mode :
         {BendRadiusCutoutMode::PreserveContour, BendRadiusCutoutMode::NominalCircles}) {
        const auto applied = std::make_shared<const AppliedBendRadius>(
            AppliedBendRadius{reordered, {8.43, std::nullopt}, mode});
        auto marked = importer.readBendRadiusVariant(activeBytes, activeName, {}, {}, applied);
        const auto &variant = std::get<std::unique_ptr<const cad::CadDocument>>(marked);
        require(!files.save(nativePath(path), *variant, {}, {}, {},
                            {core::SheetMaterial::MildSteel, .5}),
                "Cannot save portable radius recipe");
        if (mode == BendRadiusCutoutMode::PreserveContour)
            preserveManifest = project_fixture::compactRoot(read(path));
        const auto restored = resultDocument(files.load(nativePath(path), {}, {}));
        require(restored && restored->metadata().bendRadiusVariant &&
                    restored->sourceStep() == activeBytes,
                "Recipe changed the active STEP snapshot");
        const auto &recipe = restored->metadata().appliedBendRadius;
        require(recipe && recipe->mode == mode &&
                    recipe->radii == std::vector<std::optional<double>>{std::nullopt, 8.43} &&
                    !recipe->axialRelief && recipe->source &&
                    recipe->source->metadata().sourcePath.filename() == originalName &&
                    recipe->source->sourceStep() == sourceBytes.toStdString() &&
                    !recipe->source->metadata().appliedBendRadius,
                "Original STEP or editing mode did not survive the portable project");
    }

    const auto original = project_fixture::compactRoot(read(path));
    const auto reject = [&](const QCborMap &manifest) {
        write(path, project_fixture::compactBytes(manifest));
        const auto rejected = files.load(nativePath(path), {}, {});
        const auto *error = std::get_if<ImportError>(&rejected);
        require(error && error->code == ImportErrorCode::InvalidProject,
                "Inconsistent radius recipe was accepted");
    };
    const auto rejectEditedRecipe = [&](const QCborMap &recipe) {
        auto changed = original;
        auto source = changed.value("source").toMap();
        source.insert(QStringLiteral("bendRadiusRecipe"), recipe);
        changed.insert(QStringLiteral("source"), source);
        reject(changed);
    };
    const auto record = original.value("source").toMap().value("bendRadiusRecipe").toMap();
    auto changed = record;
    changed.insert(QStringLiteral("data"), QByteArray("changed original bytes"));
    rejectEditedRecipe(changed);
    changed = record;
    changed.insert(QStringLiteral("radiiMm"), QCborArray{9.5, QCborValue(QCborValue::Null)});
    rejectEditedRecipe(changed);
    const auto changeK = [](QCborMap manifest) {
        auto parameters = manifest.value("parameters").toMap();
        auto unfold = parameters.value("unfold").toMap();
        unfold.insert(QStringLiteral("manualK"), .6);
        parameters.insert(QStringLiteral("unfold"), unfold);
        manifest.insert(QStringLiteral("parameters"), parameters);
        return manifest;
    };
    reject(changeK(original));
    write(path, project_fixture::compactBytes(changeK(preserveManifest)));
    const auto contourProject = files.load(nativePath(path), {}, {});
    const auto *preserved = std::get_if<OpenedProject>(&contourProject);
    require(preserved && preserved->unfold.manualK == .6 &&
                preserved->document->metadata().appliedBendRadius &&
                preserved->document->sourceStep() == activeBytes,
            "Preserve-contour recipe did not accept a change of unfold settings");
}

void testAxialRadiusReliefProject() {
    using namespace bending;
    project::ProjectFiles files;
    QTemporaryDir directory;
    require(directory.isValid(), "Cannot create an axial relief recipe test folder");
    const cad::StepImporter importer;
    const auto sourceName = nativePath(QStringLiteral("source-relief.step"));
    const auto activeName = nativePath(QStringLiteral("active-relief.step"));
    const auto profileStep = [](const core::SheetProfile &profile,
                                const std::filesystem::path &logicalName) {
        const auto generated =
            resultDocument(cad::SheetProfileBuilder{}.build(profile, logicalName, {}, {}));
        require(generated && !generated->sourceStep().empty(), "Cannot generate axial relief STEP");
        return std::string(generated->sourceStep());
    };
    const core::SheetProfile profile{2., 80., {40., 35., 25.}, {{90., true, 4.}, {90., true, 4.}}};
    auto imported = importer.readBytes(profileStep(profile, sourceName), sourceName);
    const DocumentPtr source(
        std::move(std::get<std::unique_ptr<const cad::CadDocument>>(imported)));
    const auto &sourceBends = source->metadata().bendAnalysis.bends;
    require(sourceBends.size() == 2, "Axial relief fixture must have two bends");
    auto shorter = profile;
    shorter.lengthMm = 78.;
    shorter.bends[0].insideRadiusMm = 5.;
    shorter.bends[1].insideRadiusMm = 6.;
    const auto activeBytes = profileStep(shorter, activeName);
    const auto secondProfileBend = std::ranges::max_element(
        sourceBends, {}, [](const auto &bend) { return bend.axisStart.y; });
    std::vector<std::optional<double>> radiiTargets(sourceBends.size(), 5.);
    radiiTargets[static_cast<std::size_t>(secondProfileBend - sourceBends.begin())] = 6.;
    BendRadiusAxialRelief relief{.3, .2, {}};
    for (const auto &bend : sourceBends)
        relief.axialInsetsMm.push_back(bend.axisStart.z < bend.axisEnd.z ? std::array{0., 2.}
                                                                         : std::array{2., 0.});
    const auto applied = std::make_shared<const AppliedBendRadius>(AppliedBendRadius{
        source, std::move(radiiTargets), BendRadiusCutoutMode::PreserveContour, relief});
    auto importedVariant = importer.readBendRadiusVariant(activeBytes, activeName, {}, {}, applied);
    const auto &variant = std::get<std::unique_ptr<const cad::CadDocument>>(importedVariant);
    const auto path = directory.filePath(QStringLiteral("axial-relief.bend"));
    const auto projectPath = nativePath(path);
    const auto unfold = core::UnfoldSettings{core::SheetMaterial::MildSteel, .45};
    if (const auto error = files.save(projectPath, *variant, {}, {}, {}, unfold))
        throw std::runtime_error("Cannot save a checked axial relief recipe: " + *error);

    const auto portable = read(path);
    const auto manifest = project_fixture::compactRoot(portable, 22);
    const auto record = manifest.value("source").toMap().value("bendRadiusRecipe").toMap();
    const auto reliefRecord = record.value("axialRelief").toMap();
    require(reliefRecord.size() == 3, "Axial relief parameters missing from the recipe record");
    const auto withRecipe = [&](QCborMap recipe, bool refreshHash = true) {
        auto modified = manifest;
        auto active = modified.value("source").toMap();
        if (refreshHash) {
            const auto baseline = recipe.take(QStringLiteral("data"));
            recipe.remove(QStringLiteral("recipeSha256"));
            constexpr QCborValue::EncodingOptions encoding{QCborValue::SortKeysInMaps,
                                                           QCborValue::UseIntegers};
            QCryptographicHash hash(QCryptographicHash::Sha256);
            hash.addData(active.value("sha256").toString().toLatin1());
            hash.addData(QCborValue(recipe).toCbor(encoding));
            recipe.insert(QStringLiteral("recipeSha256"),
                          QString::fromLatin1(hash.result().toHex()));
            recipe.insert(QStringLiteral("data"), baseline);
        }
        active.insert(QStringLiteral("bendRadiusRecipe"), recipe);
        modified.insert(QStringLiteral("source"), active);
        return project_fixture::compactBytes(modified);
    };
    const auto checkLoadedRelief = [&] {
        const auto restored = resultDocument(files.load(projectPath, {}, {}));
        require(restored && restored->sourceStep() == activeBytes,
                "Axial relief project did not reopen its active STEP");
        const auto &recipe = restored->metadata().appliedBendRadius;
        require(recipe && recipe->radii == applied->radii && recipe->axialRelief == relief &&
                    recipe->source->sourceStep() == source->sourceStep() &&
                    restored->metadata().radiusSourceBends == variant->metadata().radiusSourceBends,
                "Axial relief project did not restore its inputs or bend bindings");
        return restored;
    };
    checkLoadedRelief();

    auto developmentFormat = manifest;
    developmentFormat.insert(QStringLiteral("version"), 20);
    write(path, project_fixture::compactBytes(developmentFormat));
    const auto migrated = checkLoadedRelief();
    require(!files.save(projectPath, *migrated, {}, {}, {}, unfold),
            "Cannot migrate the development axial relief project");
    (void)project_fixture::compactRoot(read(path), 22);

    // Both the order of bends and the orientation of a saved anchor can change.
    auto reordered = record;
    const auto radii = record.value("radiiMm").toArray();
    const auto anchors = record.value("originalBends").toArray();
    const auto anchor = anchors.at(1).toArray();
    auto reversed = anchor;
    for (qsizetype i = 0; i < 3; ++i) {
        reversed[i] = anchor.at(i + 3);
        reversed[i + 3] = anchor.at(i);
    }
    reordered.insert(QStringLiteral("radiiMm"), QCborArray{radii.at(1), radii.at(0)});
    reordered.insert(QStringLiteral("originalBends"), QCborArray{reversed, anchors.at(0)});
    const auto insets = reliefRecord.value("axialInsetsMm").toArray();
    const auto pair = insets.at(1).toArray();
    auto reorderedRelief = reliefRecord;
    reorderedRelief.insert(QStringLiteral("axialInsetsMm"),
                           QCborArray{QCborArray{pair.at(1), pair.at(0)}, insets.at(0)});
    reordered.insert(QStringLiteral("axialRelief"), reorderedRelief);
    write(path, withRecipe(std::move(reordered)));
    checkLoadedRelief();

    const auto reject = [&](const QByteArray &bytes) {
        write(path, bytes);
        const auto checked = files.load(projectPath, {}, {});
        const auto *error = std::get_if<ImportError>(&checked);
        require(error && error->code == ImportErrorCode::InvalidProject,
                "An inconsistent axial relief recipe was accepted");
        return error->detail;
    };
    auto withoutRecipe = manifest;
    auto active = withoutRecipe.value("source").toMap();
    active.remove(QStringLiteral("bendRadiusRecipe"));
    withoutRecipe.insert(QStringLiteral("source"), active);
    reject(project_fixture::compactBytes(withoutRecipe));
    auto withoutRelief = record;
    withoutRelief.remove(QStringLiteral("axialRelief"));
    reject(withRecipe(std::move(withoutRelief)));
    const auto rejectRelief = [&](const QCborValue &edited, bool refreshHash = true) {
        auto modified = record;
        modified.insert(QStringLiteral("axialRelief"), edited);
        return reject(withRecipe(std::move(modified), refreshHash));
    };
    const auto withInsets = [&](const QCborArray &edited) {
        auto modified = reliefRecord;
        modified.insert(QStringLiteral("axialInsetsMm"), edited);
        return modified;
    };
    auto differentClearance = reliefRecord;
    differentClearance.insert(QStringLiteral("clearanceMm"), .4);
    rejectRelief(differentClearance, false);
    rejectRelief(QCborValue(QCborValue::Null));
    rejectRelief(withInsets(QCborArray{insets.at(0)}));
    rejectRelief(withInsets(QCborArray{QCborArray{-1., 2.}, insets.at(1)}));
    rejectRelief(withInsets(QCborArray{QCborArray{40., 40.}, insets.at(1)}));
    rejectRelief(withInsets(QCborArray{QCborArray{0., 0.}, QCborArray{0., 0.}}));
    auto nonfinite = reliefRecord;
    nonfinite.insert(QStringLiteral("clearanceMm"), std::numeric_limits<double>::quiet_NaN());
    rejectRelief(nonfinite);
    auto zeroSupport = reliefRecord;
    zeroSupport.insert(QStringLiteral("supportMm"), 0.);
    rejectRelief(zeroSupport);
    const auto first = insets.at(0).toArray();
    require(
        rejectRelief(withInsets(QCborArray{QCborArray{first.at(1), first.at(0)}, insets.at(1)})) ==
            "Axial relief does not match the bends in the active STEP",
        "Valid record with wrong axial endpoint passed active STEP binding");

    write(path, portable);
    auto invalidRecipe = *applied;
    invalidRecipe.axialRelief->axialInsetsMm.pop_back();
    auto invalidVariant = importer.readBendRadiusVariant(
        activeBytes, activeName, {}, {},
        std::make_shared<const AppliedBendRadius>(std::move(invalidRecipe)));
    const auto &unsavable = std::get<std::unique_ptr<const cad::CadDocument>>(invalidVariant);
    require(files.save(projectPath, *unsavable, {}, {}, {}, unfold) && read(path) == portable,
            "Saving invalid axial relief replaced the last good project");
}

void testProject() {
    bending::project::ProjectFiles files;
    QTemporaryDir temporary;
    require(temporary.isValid(), "No temporary directory");
    const auto source = temporary.path() + QStringLiteral("/Деталь с пробелами.stp");
    require(QFile::copy(QString::fromUtf8(BENDING_EXAMPLE_DIR) + QStringLiteral("/plate-inch.stp"),
                        source),
            "Cannot copy STEP");
    const auto loaded = files.load(nativePath(source), {}, {});
    const auto document = resultDocument(loaded);
    require(document && document->metadata().thickness.thicknessMm.has_value(),
            "No recognized plate");
    testNominalDxfCache(files, *document, temporary.path());
    const auto originalBytes = read(source);
    write(source, "source changed after import");
    const auto destination = temporary.path() + QStringLiteral("/Проект.bend");
    ProjectDrawingSettings drawing;
    drawing.name = "Пластина";
    drawing.designation = "П-01";
    drawing.material = "Сталь";
    drawing.execution = "Левое";
    drawing.quantity = 12;
    drawing.baseFace = 2;
    drawing.quarterTurns = 1;
    drawing.reverseView = true;
    drawing.allowBreaks = false;
    drawing.flatSide = DrawingFlatSide::Opposite;
    drawing.paperFormat = DrawingPaperFormat::A3;
    drawing.shadeIsometric = false;
    drawing.showBendTools = true;
    drawing.sectionEdits = {{{0, 2}, .376, true}};
    drawing.views = {{{DrawingViewKind::Section, 0, {{0, 2}}}, false, .5},
                     {{DrawingViewKind::Isometric, 0}, true, {}, 1},
                     {{DrawingViewKind::Flat, 0}, true, .25, 3}};
    require(!files.save(nativePath(destination), *document, 2.0, {}, {}, {}, drawing, {},
                        std::numbers::pi / 4.),
            "Cannot save project");
    require(QFile::remove(source), "Cannot remove original source");
    const auto relocated = temporary.path() + QStringLiteral("/Перенос");
    require(QDir().mkpath(relocated), "Cannot create relocated folder");
    const auto moved = relocated + QStringLiteral("/Новый путь.bend");
    require(QFile::rename(destination, moved), "Cannot move project");
    const auto reopened = files.load(nativePath(moved), {}, {});
    const auto *project = std::get_if<OpenedProject>(&reopened);
    require(project && project->manualThicknessMm == 2.0 && project->path == nativePath(moved) &&
                project->sheetProfileOrientationRadians == 0.,
            "Portable project parameters/path lost");
    require(project->drawing == drawing, "Portable drawing settings changed");
    require(std::abs(project->document->metadata().volumeMm3 - 12000.0) < 1.0e-5,
            "Embedded model changed");
    require(project->document->sourceStep() == originalBytes.toStdString() &&
                project->document->metadata().sourceLengthUnits == std::vector<std::string>{"INCH"},
            "Save re-read modified source or lost original units");
    const auto originalProject = read(moved);
    const auto compact = project_fixture::compactRoot(originalProject);
    require(compact.value("source").toMap().value("profileOrientationRadians").isUndefined(),
            "An ordinary STEP project cannot carry a drawn profile orientation");
    require(compact.value("source").toMap().value("data").toByteArray() == originalBytes,
            "STEP is not stored as the original bytes");
    auto badDrawing = drawing;
    badDrawing.views.front().paperQuarterTurns = 1;
    require(!validProjectDrawingSettings(badDrawing), "Connected view accepted a paper rotation");
    badDrawing = drawing;
    badDrawing.views.back().paperQuarterTurns = 4;
    require(!validProjectDrawingSettings(badDrawing), "Out-of-range paper rotation accepted");
    badDrawing = drawing;
    badDrawing.sectionEdits.front().fraction = 1;
    require(files.save(nativePath(moved), *document, {}, {}, {}, {}, badDrawing) &&
                read(moved) == originalProject,
            "Invalid drawing settings overwrote the project");
    require(files.save(nativePath(moved), *document, 3.0, {}, {}).has_value() &&
                read(moved) == originalProject,
            "Rejected save overwrote existing project");
    std::stop_source stop;
    stop.request_stop();
    require(files.save(nativePath(moved), *document, {}, {}, stop.get_token()).has_value() &&
                read(moved) == originalProject,
            "Cancelled save overwrote project");
    require(files
                .save(nativePath(temporary.path() + QStringLiteral("/missing/no.bend")), *document,
                      {}, {}, {})
                .has_value(),
            "Write failure was ignored");
    const auto folded = resultDocument(files.load(
        nativePath(QString::fromUtf8(BENDING_EXAMPLE_DIR) + QStringLiteral("/angle-mm.step")), {},
        {}));
    require(folded && validateThickness(2.0, folded->metadata().thickness) ==
                          ThicknessValidation::LocalMatch,
            "Folded part must provide local evidence without a global thickness proof");
    const auto foldedPath = temporary.path() + QStringLiteral("/folded.bend");
    require(!files.save(nativePath(foldedPath), *folded, 2.0, {}, {}),
            "Cannot save local manual thickness");
    const auto foldedProject = files.load(nativePath(foldedPath), {}, {});
    require(std::get<OpenedProject>(foldedProject).manualThicknessMm == 2.0 &&
                resultDocument(foldedProject)->metadata().thickness.status !=
                    ThicknessStatus::Detected,
            "Reload converted a local manual value into automatic recognition");
    for (const auto &name : {"channel-2mm.step", "trimmed-bend-2mm.step"}) {
        const auto bent =
            resultDocument(files.load(nativePath(QString::fromUtf8(BENDING_EXAMPLE_DIR) +
                                                 QLatin1Char('/') + QString::fromLatin1(name)),
                                      {}, {}));
        const auto expected = std::string_view(name) == "channel-2mm.step" ? 2U : 1U;
        require(bent && bent->metadata().bendAnalysis.bends.size() == expected,
                "Missing bend fixtures");
        const auto bendPath = nativePath(temporary.path() + QStringLiteral("/bends.bend"));
        require(!files.save(bendPath, *bent, {}, {}, {}), "Cannot save bent part");
        const auto bendReopened = resultDocument(files.load(bendPath, {}, {}));
        require(bendReopened && bendReopened->metadata().bendAnalysis.bends.size() == expected,
                "Bends not reconstructed from embedded STEP");
        for (std::size_t i = 0; i < expected; ++i) {
            const auto &a = bent->metadata().bendAnalysis.bends[i];
            const auto &b = bendReopened->metadata().bendAnalysis.bends[i];
            require(std::abs(a.angleRadians - b.angleRadians) < 1.0e-6 &&
                        std::abs(a.lengthMm - b.lengthMm) < 1.0e-5 &&
                        std::abs(a.innerRadiusMm - b.innerRadiusMm) < 1.0e-5 &&
                        std::abs(a.thicknessMm - b.thicknessMm) < 1.0e-5 &&
                        a.trimmedEnds == b.trimmedEnds &&
                        std::abs(a.minimumStraightLengthMm - b.minimumStraightLengthMm) < 1.0e-4,
                    "Reopened bend measurements changed");
        }
    }
    const auto invalid = temporary.path() + QStringLiteral("/invalid.bend");
    const auto rejectCompact = [&](const QByteArray &bytes) {
        write(invalid, bytes);
        const auto result = files.load(nativePath(invalid), {}, {});
        const auto *error = std::get_if<ImportError>(&result);
        require(error && error->code == ImportErrorCode::InvalidProject,
                "Malformed compact project accepted");
    };
    rejectCompact(originalProject.chopped(1));
    rejectCompact(originalProject + "extra");
    auto invalidDrawing = compact.value("drawing").toMap();
    invalidDrawing.insert(QStringLiteral("quantity"), -1);
    auto invalidCompact = compact;
    invalidCompact.insert(QStringLiteral("drawing"), invalidDrawing);
    rejectCompact(project_fixture::compactBytes(invalidCompact));
    const auto reject = [&](QJsonObject root, ImportErrorCode expected) {
        write(invalid, QJsonDocument(root).toJson());
        const auto result = files.load(nativePath(invalid), {}, {});
        const auto *error = std::get_if<ImportError>(&result);
        require(error && error->code == expected,
                "Malformed project was accepted or has wrong diagnostic");
    };
    auto root = project_fixture::legacyRoot(originalProject);
    auto changed = root;
    changed.insert(QStringLiteral("version"), 99);
    reject(changed, ImportErrorCode::UnsupportedProjectVersion);
    changed = root;
    auto payload = changed.value(QStringLiteral("source")).toObject();
    payload.insert(QStringLiteral("sha256"), QStringLiteral("bad hash"));
    changed.insert(QStringLiteral("source"), payload);
    reject(changed, ImportErrorCode::InvalidProject);
    changed = root;
    changed.insert(QStringLiteral("parameters"),
                   QJsonObject{{QStringLiteral("manualThicknessMm"), 3.0}});
    reject(changed, ImportErrorCode::InvalidProject);
    changed.insert(QStringLiteral("parameters"),
                   QJsonObject{{QStringLiteral("manualThicknessMm"), -1.0}});
    reject(changed, ImportErrorCode::InvalidProject);
    payload = root.value(QStringLiteral("source")).toObject();
    payload.insert(QStringLiteral("data"), QStringLiteral("invalid base64!"));
    changed = root;
    changed.insert(QStringLiteral("source"), payload);
    reject(changed, ImportErrorCode::InvalidProject);
    write(invalid, "{broken");
    require(std::holds_alternative<ImportError>(files.load(nativePath(invalid), {}, {})),
            "Malformed JSON accepted");
    require(!files.save(nativePath(moved), *document, {}, {}, {}),
            "Automatic parameters could not be saved");
    const auto automatic = files.load(nativePath(moved), {}, {});
    require(!std::get<OpenedProject>(automatic).manualThicknessMm &&
                resultDocument(automatic)->metadata().thickness.thicknessMm,
            "Automatic provenance lost");
}
void testBendProject() {
    bending::project::ProjectFiles files;
    QTemporaryDir temporary;
    const auto destination = temporary.path() + QStringLiteral("/Подготовка.bend");
    const auto path = nativePath(destination);
    for (const auto *fixture : {"channel-2mm.step", "trimmed-bend-2mm.step"}) {
        DocumentSession session;
        session.complete(session.beginImport("part.step"),
                         files.load(nativePath(QString::fromUtf8(BENDING_EXAMPLE_DIR) +
                                               QLatin1Char('/') + QString::fromUtf8(fixture)),
                                    {}, {}));
        require(session.document() && session.bend(0), "Missing bent project fixture");
        const auto id = session.bend(0)->id;
        const bending::core::BendTarget target{2.0, 5.25};
        session.setBendReview(0, BendReview::Confirmed);
        session.setBendTarget(0, target);
        const bending::core::PressTools tools{
            48, std::numbers::pi / 2, 85 * std::numbers::pi / 180, 2, 100, 10};
        require(session.setBendTools(0, tools), "Cannot assign tools");
        if (session.bend(1)) {
            session.setBendReview(1, BendReview::Excluded);
        }
        auto entries = session.bends();
        std::reverse(entries.begin(), entries.end());
        require(!files.save(path, *session.document(), 2.0, entries, {}),
                "Cannot save bend decisions");
        const auto bytes = read(destination);
        auto root = project_fixture::legacyRoot(bytes);
        session.complete(session.beginImport(path), files.load(path, {}, {}));
        require(session.bend(0)->id == id && session.bend(0)->target == target &&
                    session.bend(0)->tools == tools &&
                    session.bend(0)->review == BendReview::Confirmed && !session.modified() &&
                    session.bendBindings().unresolved.empty(),
                "Reopen lost bend target or stable ID");
        require(!session.bend(1) || session.bend(1)->review == BendReview::Excluded,
                "Reopen lost exclusion");
        const auto reject = [&](const QJsonObject &invalid) {
            write(destination, QJsonDocument(invalid).toJson());
            const auto loaded = files.load(path, {}, {});
            require(std::holds_alternative<ImportError>(loaded) &&
                        std::get<ImportError>(loaded).code == ImportErrorCode::InvalidProject,
                    "Malformed bend data accepted");
        };
        auto invalid = root;
        invalid.remove(QStringLiteral("bends"));
        reject(invalid);
        auto bends = root.value(QStringLiteral("bends")).toArray();
        for (const auto &targetJson :
             {QJsonValue(QJsonArray{90, 5}),
              QJsonValue(QJsonObject{{QStringLiteral("angleRadians"), 0},
                                     {QStringLiteral("innerRadiusMm"), 4}}),
              QJsonValue(QJsonObject{{QStringLiteral("angleRadians"), 1},
                                     {QStringLiteral("innerRadiusMm"), -1}})}) {
            auto bad = bends;
            auto entry = bad[0].toObject();
            entry.insert(QStringLiteral("target"), targetJson);
            bad[0] = entry;
            invalid = root;
            invalid.insert(QStringLiteral("bends"), bad);
            reject(invalid);
        }
        for (const auto &toolValue :
             {QJsonValue(QJsonValue::Undefined), QJsonValue(QStringLiteral("bad")),
              QJsonValue(QJsonObject{{QStringLiteral("openingMm"), 48}})}) {
            auto badTools = bends;
            auto entry = badTools[0].toObject();
            entry.insert(QStringLiteral("tools"), toolValue);
            badTools[0] = entry;
            invalid = root;
            invalid.insert(QStringLiteral("bends"), badTools);
            reject(invalid);
        }
        // Legacy v2 retains targets but has no tools. A v3-only record must not be silently read as
        // v2.
        invalid = root;
        invalid.insert(QStringLiteral("version"), 2);
        reject(invalid);
        auto v3Bends = bends;
        for (qsizetype i = 0; i < v3Bends.size(); ++i) {
            auto entry = v3Bends[i].toObject();
            entry.remove(QStringLiteral("catalogTools"));
            auto oldTools = entry.value(QStringLiteral("tools")).toObject();
            if (!oldTools.isEmpty()) {
                oldTools.remove(QStringLiteral("punchLengthMm"));
                entry.insert(QStringLiteral("tools"), oldTools);
            }
            v3Bends[i] = entry;
        }
        auto v3 = withoutWorkpieceOrientation(root);
        v3.insert(QStringLiteral("version"), 3);
        v3.insert(QStringLiteral("bends"), v3Bends);
        v3 = withoutWorkpieceOrientation(v3);
        write(destination, QJsonDocument(v3).toJson());
        session.complete(session.beginImport(path), files.load(path, {}, {}));
        require(session.bend(0)->tools == tools && session.bend(0)->target == target &&
                    !session.modified(),
                "Legacy v3 migration failed");
        auto legacyBends = bends;
        for (qsizetype i = 0; i < legacyBends.size(); ++i) {
            auto entry = legacyBends[i].toObject();
            entry.remove(QStringLiteral("tools"));
            entry.remove(QStringLiteral("catalogTools"));
            legacyBends[i] = entry;
        }
        auto legacy = withoutWorkpieceOrientation(root);
        legacy.insert(QStringLiteral("version"), 2);
        legacy.insert(QStringLiteral("bends"), legacyBends);
        legacy = withoutWorkpieceOrientation(legacy);
        write(destination, QJsonDocument(legacy).toJson());
        session.complete(session.beginImport(path), files.load(path, {}, {}));
        require(session.bend(0)->target == target && !session.bend(0)->tools && !session.modified(),
                "Legacy v2 migration failed");
        auto bad = bends;
        bad.append(bad[0]);
        invalid = root;
        invalid.insert(QStringLiteral("bends"), bad);
        reject(invalid);
        for (const auto &field :
             {QStringLiteral("review"), QStringLiteral("id"), QStringLiteral("geometry")}) {
            auto entry = bends[0].toObject();
            entry.insert(field, QStringLiteral("bad value"));
            bad = bends;
            bad[0] = entry;
            invalid = root;
            invalid.insert(QStringLiteral("bends"), bad);
            reject(invalid);
        }
        auto rejectedEntries = entries;
        rejectedEntries[0].target = bending::core::BendTarget{1, -1};
        write(destination, bytes);
        require(files.save(path, *session.document(), {}, rejectedEntries, {}).has_value() &&
                    read(destination) == bytes,
                "Rejected bend save overwrote project");

        // Previously released v1 has no saved decisions; measurements become pending records.
        root.insert(QStringLiteral("version"), 1);
        root.remove(QStringLiteral("bends"));
        write(destination, QJsonDocument(root).toJson());
        session.complete(session.beginImport(path), files.load(path, {}, {}));
        require(session.bend(0) && session.bend(0)->review == BendReview::Automatic &&
                    !session.bend(0)->target && !session.modified(),
                "Legacy v1 did not open cleanly");
        require(!files.save(path, *session.document(), session.manualThicknessMm(), session.bends(),
                            {}),
                "Legacy project could not be saved as v4");

        // A valid but unmatched geometry record is retained and never transferred to another zone.
        auto unresolved = session.bends();
        unresolved[0].review = BendReview::Confirmed;
        unresolved[0].target = target;
        unresolved[0].tools = tools;
        unresolved[0].anchor.axisStart.x += 20;
        unresolved[0].anchor.axisEnd.x += 20;
        const auto unresolvedId = unresolved[0].id;
        require(!files.save(path, *session.document(), {}, unresolved, {}),
                "Cannot save unmatched record");
        session.complete(session.beginImport(path), files.load(path, {}, {}));
        require(session.bendBindings().unresolved.size() == 1 && session.bend(0) &&
                    !session.bend(0)->target && session.bend(0)->id != unresolvedId,
                "Unmatched target applied to a different zone");
        require(!files.save(path, *session.document(), {}, session.bends(), {}),
                "Cannot retain unresolved decisions");
        session.complete(session.beginImport(path), files.load(path, {}, {}));
        require(session.bendBindings().unresolved.size() == 1 &&
                    session.bends()[session.bendBindings().unresolved[0]].target == target &&
                    session.bends()[session.bendBindings().unresolved[0]].tools == tools,
                "Repeated save discarded unresolved intent");
    }
}
void testPrivatePreparation() {
    const auto source = qEnvironmentVariable("BENDING_RECOGNITION_STEP");
    if (source.isEmpty()) {
        return;
    }
    bending::project::ProjectFiles files;
    DocumentSession session;
    session.complete(session.beginImport(nativePath(source)),
                     files.load(nativePath(source), {}, {}));
    require(session.document() && !session.bends().empty(), "Private fixture has no bend records");
    const auto expected = qEnvironmentVariableIntValue("BENDING_RECOGNITION_COUNT");
    require(expected > 0 && session.bends().size() == static_cast<std::size_t>(expected),
            "Private fixture has unexpected bend count");
    const bending::core::BendTarget target{2, 5.25};
    std::vector<std::string> ids;
    for (std::size_t i = 0; i < session.bends().size(); ++i) {
        ids.push_back(session.bend(i)->id);
        require(session.setBendReview(i, BendReview::Confirmed) && session.setBendTarget(i, target),
                "Cannot prepare private bend");
    }
    session.setBendReview(ids.size() - 1, BendReview::Excluded);
    QTemporaryDir temporary;
    const auto path = nativePath(temporary.path() + QStringLiteral("/private.bend"));
    require(!files.save(path, *session.document(), {}, session.bends(), {}), "Private save failed");
    session.complete(session.beginImport(path), files.load(path, {}, {}));
    require(session.bendBindings().unresolved.empty() && !session.modified(),
            "Private bend records did not resolve cleanly");
    for (std::size_t i = 0; i < ids.size(); ++i) {
        require(session.bend(i) && session.bend(i)->id == ids[i] &&
                    session.bend(i)->target == target &&
                    session.bend(i)->review ==
                        (i + 1 == ids.size() ? BendReview::Excluded : BendReview::Confirmed),
                "Private project lost target/decision/ID");
    }
    std::cout << "Private project: " << ids.size() << " bend records restored\n";
}
void testCatalogProject() {
    using namespace bending;
    auto assignment = tool_fixture::pair();
    assignment.punch.lengthMm = 525;
    assignment.die = tool_fixture::fourWayDie({10, 16, 22, 35});
    assignment.die.lengthMm = 835;
    assignment.groove = 3;
    // Version 4 has one common angle: keep it equal to the selected modern groove.
    assignment.die.angleRadians = core::dieGroove(assignment.die, assignment.groove)->angleRadians;
    assignment.useDrawingGeometry = false; // Exercise legacy snapshot semantics too.
    assignment.machineName = "Test machine";
    assignment.punch.drawing =
        core::ToolDrawing{"own.dxf",
                          std::string(64, 'a'),
                          true,
                          {{{0, 0}, {2, 0}, {}, 0},
                           {{2, 0}, {0, 2}, core::DrawingPoint{0, 0}, std::numbers::pi / 2},
                           {{0, 2}, {0, 0}, {}, 0}}};
    require(assignment.punch.lengthMm == 525 &&
                assignment.die.openingsMm == std::vector<double>{10, 16, 22, 35},
            "Catalogue facts changed");
    project::ProjectFiles files;
    DocumentSession session;
    session.complete(session.beginImport("fixture.step"),
                     files.load(nativePath(QString::fromUtf8(BENDING_EXAMPLE_DIR) +
                                           QStringLiteral("/bend-90-6mm.step")),
                                {}, {}));
    require(session.bend(0) && session.bend(0)->review == BendReview::Automatic &&
                session.bendTarget(0),
            "No automatic target");
    const auto revision = session.editRevision();
    require(
        session.setBendToolAssignment(0, assignment) && session.editRevision() == revision + 1 &&
            session.setBendToolAssignment(0, assignment) && session.editRevision() == revision + 1,
        "Assignment is not atomic/idempotent");
    QTemporaryDir temp;
    const auto path = temp.path() + QStringLiteral("/catalog.bend");
    require(!files.save(nativePath(path), *session.document(), {}, session.bends(), {}),
            "Snapshot save failed");
    const auto bytes = read(path);
    const auto root = project_fixture::legacyRoot(bytes);
    {
        // Equal assignments share a table entry, while each bend keeps its own placement.
        auto bends = session.bends();
        auto second = bends.front();
        second.id = "B02";
        second.workpieceOffsetMm = 12.5;
        bends.push_back(second);
        require(!files.save(nativePath(path), *session.document(), {}, bends, {}),
                "Cannot save repeated tools");
        auto compact = project_fixture::compactRoot(read(path));
        require(compact.value("toolAssignments").toArray().size() == 1,
                "Equal tool assignments were stored more than once");
        const auto loaded = files.load(nativePath(path), {}, {});
        const auto &entries = std::get<OpenedProject>(loaded).bends;
        require(entries.size() == 2 && entries[0].id == bends[0].id && entries[1].id == second.id &&
                    entries[1].workpieceOffsetMm == 12.5 && entries[0].catalogTools == assignment &&
                    entries[1].catalogTools == assignment,
                "Referenced tools or bend placement changed");
        auto rows = compact.value("bends").toArray();
        auto bad = rows[0].toMap();
        bad.insert(QStringLiteral("catalogTools"), 1);
        rows[0] = bad;
        compact.insert(QStringLiteral("bends"), rows);
        write(path, project_fixture::compactBytes(compact));
        require(std::holds_alternative<ImportError>(files.load(nativePath(path), {}, {})),
                "Out of range tool reference accepted");
        write(path, bytes);
    }
    {
        auto legacyRoot = withoutWorkpieceOrientation(root);
        legacyRoot.insert(QStringLiteral("version"), 4);
        auto legacyBends = legacyRoot.value(QStringLiteral("bends")).toArray();
        auto legacyBend = legacyBends[0].toObject();
        auto pair = legacyBend.value(QStringLiteral("catalogTools")).toObject();
        for (const auto &key : {QStringLiteral("punch"), QStringLiteral("die")}) {
            auto tool = pair.value(key).toObject();
            tool.remove(QStringLiteral("drawing"));
            tool.remove(QStringLiteral("parametersConfirmed"));
            tool.remove(QStringLiteral("grooveSettings"));
            tool.remove(QStringLiteral("segments"));
            pair.insert(key, tool);
        }
        legacyBend.insert(QStringLiteral("catalogTools"), pair);
        legacyBends[0] = legacyBend;
        legacyRoot.insert(QStringLiteral("bends"), legacyBends);
        write(path, QJsonDocument(legacyRoot).toJson());
        DocumentSession legacy;
        legacy.complete(legacy.beginImport(nativePath(path)), files.load(nativePath(path), {}, {}));
        require(legacy.document() && legacy.bend(0)->catalogTools &&
                    !legacy.bend(0)->catalogTools->punch.drawing &&
                    legacy.bend(0)->catalogTools->punch.parametersConfirmed,
                "Legacy v4 catalogue without drawing no longer opens");
        write(path, bytes);
    }
    session.complete(session.beginImport(nativePath(path)), files.load(nativePath(path), {}, {}));
    require(!session.modified() && session.bend(0)->catalogTools == assignment &&
                session.bend(0)->tools == core::toolParameters(assignment) &&
                !session.bend(0)->target && session.bendTarget(0),
            "Portable snapshot or automatic target lost");
    auto excluded = session.bends();
    excluded[0].review = BendReview::Excluded;
    require(session.setBendReview(0, BendReview::Excluded) && !session.bendTarget(0) &&
                session.bend(0)->catalogTools == assignment,
            "Exclusion lost snapshot");
    require(session.setBendReview(0, BendReview::Automatic) && session.bendTarget(0),
            "Automatic mode did not recover");
    require(session.setBendTools(0, session.bend(0)->tools) && !session.bend(0)->catalogTools,
            "Manual parameters retained catalogue attribution");
    const auto reject = [&](QJsonObject rootValue) {
        write(path, QJsonDocument(rootValue).toJson());
        const auto loaded = files.load(nativePath(path), {}, {});
        require(std::holds_alternative<ImportError>(loaded) &&
                    std::get<ImportError>(loaded).code == ImportErrorCode::InvalidProject,
                "Corrupt snapshot accepted");
    };
    for (const auto &field :
         {QStringLiteral("groove"), QStringLiteral("clearanceMm"), QStringLiteral("punch")}) {
        auto altered = root;
        auto bends = altered.value(QStringLiteral("bends")).toArray();
        auto bend = bends[0].toObject();
        auto a = bend.value(QStringLiteral("catalogTools")).toObject();
        a.insert(field, field == QStringLiteral("groove")        ? QJsonValue(99)
                        : field == QStringLiteral("clearanceMm") ? QJsonValue(20)
                                                                 : QJsonValue(QJsonValue::Null));
        bend.insert(QStringLiteral("catalogTools"), a);
        bends[0] = bend;
        altered.insert(QStringLiteral("bends"), bends);
        reject(altered);
    }
    auto altered = root;
    auto bends = altered.value(QStringLiteral("bends")).toArray();
    auto bend = bends[0].toObject();
    bend.remove(QStringLiteral("catalogTools"));
    bends[0] = bend;
    altered.insert(QStringLiteral("bends"), bends);
    reject(altered);
    // External catalogue input is data only, bounded and independently validated.
    const auto catalogPath = temp.path() + QStringLiteral("/tools.json");
    const core::ToolCatalog catalog{assignment.punch, assignment.die};
    require(!project::writeToolCatalog(nativePath(catalogPath), catalog),
            "Cannot write own catalogue");
    const auto catalogBytes = read(catalogPath);
    require(std::get<core::ToolCatalog>(project::readToolCatalog(nativePath(catalogPath))) ==
                catalog,
            "External catalogue differs");
    auto catalogRoot = QJsonDocument::fromJson(catalogBytes).object();
    {
        auto legacyCatalog = catalogRoot;
        legacyCatalog.insert(QStringLiteral("version"), 1);
        QJsonArray legacyTools;
        for (const auto &item : legacyCatalog.value(QStringLiteral("tools")).toArray()) {
            auto tool = item.toObject();
            if (tool.value(QStringLiteral("parametersConfirmed")).isBool() &&
                !tool.value(QStringLiteral("parametersConfirmed")).toBool())
                continue;
            tool.remove(QStringLiteral("drawing"));
            tool.remove(QStringLiteral("parametersConfirmed"));
            tool.remove(QStringLiteral("grooveSettings"));
            tool.remove(QStringLiteral("segments"));
            legacyTools.append(tool);
        }
        legacyCatalog.insert(QStringLiteral("tools"), legacyTools);
        write(catalogPath, QJsonDocument(legacyCatalog).toJson());
        require(std::holds_alternative<core::ToolCatalog>(
                    project::readToolCatalog(nativePath(catalogPath))),
                "Legacy catalogue v1 no longer reads");
    }
    auto defs = catalogRoot.value(QStringLiteral("tools")).toArray();
    defs.append(defs[0]);
    catalogRoot.insert(QStringLiteral("tools"), defs);
    write(catalogPath, QJsonDocument(catalogRoot).toJson());
    require(std::holds_alternative<std::string>(project::readToolCatalog(nativePath(catalogPath))),
            "Duplicate catalogue IDs accepted");
    write(catalogPath, QByteArray(1024 * 1024 + 1, ' '));
    require(std::holds_alternative<std::string>(project::readToolCatalog(nativePath(catalogPath))),
            "Unbounded catalogue accepted");
}

void testHornSnapshots() {
    using namespace bending;
    QTemporaryDir folder;
    const auto destination = folder.filePath("horn.bend");
    project::ProjectFiles files;
    DocumentSession session;
    session.complete(
        session.beginImport("source.step"),
        files.load(nativePath(QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/trimmed-bend-2mm.step"),
                   {}, {}));
    auto a = tool_fixture::pair();
    a.punch.segments = std::vector<core::ToolSegment>{
        {100, 1, core::SegmentShape::LeftHorn, core::HornRelief{27, 27, 9}, "left"},
        {200, 1},
        {100, 1, core::SegmentShape::RightHorn, core::HornRelief{27, 27, 9}, "right"}};
    a.punchAssembly = core::ToolAssembly{{0, 1, 2}, 0, {}};
    require(session.setBendToolAssignment(0, a) &&
                !files.save(nativePath(destination), *session.document(), {}, session.bends(), {}),
            "Cannot save horn snapshot");
    auto loaded = files.load(nativePath(destination), {}, {});
    require(std::holds_alternative<OpenedProject>(loaded) &&
                std::get<OpenedProject>(loaded).bends.front().catalogTools == a,
            "Horn geometry/IDs/order lost from portable project snapshot");
    auto root = project_fixture::legacyRoot(read(destination), 19);
    write(destination, QJsonDocument(root).toJson());
    require(std::holds_alternative<OpenedProject>(files.load(nativePath(destination), {}, {})),
            "Legacy horn snapshot was rejected");
    root.insert("version", 18);
    write(destination, QJsonDocument(root).toJson());
    require(std::holds_alternative<ImportError>(files.load(nativePath(destination), {}, {})),
            "Horn geometry silently read as old straight snapshot");
}

void testLocalAssemblies() {
    using namespace bending;
    QTemporaryDir folder;
    const auto destination = folder.filePath("local.bend");
    const auto path = nativePath(destination);
    project::ProjectFiles files;
    DocumentSession session;
    session.complete(
        session.beginImport("source.step"),
        files.load(nativePath(QString::fromUtf8(BENDING_EXAMPLE_DIR) + "/trimmed-bend-2mm.step"),
                   {}, {}));
    require(session.document() && session.bend(0), "No local assembly fixture");
    auto a = tool_fixture::pair();
    a.punch.segments = a.die.segments = std::vector<core::ToolSegment>{{30, 2}, {40, 1}};
    a.punchAssembly = core::ToolAssembly{{0, 1, 0}, 0, {0, 15}};
    a.dieAssembly = core::ToolAssembly{{1, 0, 0}, 0, {8, 2}};
    require(session.setBendToolAssignment(0, a) &&
                !files.save(path, *session.document(), {}, session.bends(), {}),
            "Cannot save independent local assemblies");
    auto loaded = files.load(path, {}, {});
    require(std::holds_alternative<OpenedProject>(loaded) &&
                std::get<OpenedProject>(loaded).bends.front().catalogTools == a,
            "Per-joint gaps/stock/order lost in project");
    const auto root = project_fixture::legacyRoot(read(destination));
    for (int test = 0; test < 8; ++test) {
        auto bad = root;
        auto bends = bad.value("bends").toArray();
        auto bend = bends[0].toObject();
        auto pair = bend.value("catalogTools").toObject();
        auto assembly = pair.value("dieAssembly").toObject();
        if (test == 0)
            bad.insert("version", 17);
        if (test == 1)
            assembly.insert("jointGapsMm", QJsonArray{8});
        if (test == 2)
            assembly.insert("jointGapsMm", QJsonArray{8, -2});
        if (test == 3)
            assembly.insert("jointGapsMm", QJsonArray{8, "2"});
        if (test == 4)
            assembly.insert("jointGapsMm", QJsonValue(QJsonValue::Null));
        if (test == 5)
            assembly.insert("gapMm", 1);
        if (test == 6)
            assembly.insert("pieces", QJsonArray{1, 1, 1});
        if (test == 7)
            assembly.insert("jointGapsMm", QJsonArray{});
        pair.insert("dieAssembly", assembly);
        bend.insert("catalogTools", pair);
        bends[0] = bend;
        bad.insert("bends", bends);
        write(destination, QJsonDocument(bad).toJson());
        require(std::holds_alternative<ImportError>(files.load(path, {}, {})),
                "Malformed gap layout, old schema or stock overuse accepted");
    }
}
void testMachineProfile() {
    bending::project::ProjectFiles files;
    QTemporaryDir folder;
    const auto destination = folder.path() + "/machine.bend";
    const auto path = nativePath(destination);
    for (int variant = 0; variant < 6; ++variant) {
        const bool catalog = variant % 2;
        const bool modern = variant >= 2;
        DocumentSession session;
        session.complete(session.beginImport("source.step"),
                         files.load(nativePath(QString::fromUtf8(BENDING_EXAMPLE_DIR) +
                                               "/trimmed-bend-2mm.step"),
                                    {}, {}));
        require(session.document() && session.bend(0), "Missing machine project fixture");
        require(session.setBendReview(0, BendReview::Confirmed), "Cannot confirm project fixture");
        auto assignment = tool_fixture::pair(16);
        assignment.machineModel = variant >= 4 ? bending::core::MachineModel::DemoPressV3
                                  : modern     ? bending::core::MachineModel::DemoPressV2
                                               : bending::core::MachineModel::DemoPressV1;
        assignment.punchReversed = modern;
        const auto parameters = bending::core::toolParameters(assignment);
        require(parameters.has_value(), "Invalid machine fixture tools");
        const auto tools = *parameters;
        require(catalog ? session.setBendToolAssignment(0, assignment)
                        : session.setBendTools(0, tools),
                "Cannot set machine profile");
        require(session.setBendWorkpieceOrientation(0, modern), "Cannot orient workpiece");
        require(session.setBendWorkpieceOffset(0, modern ? 12.5 : -7.25), "Cannot place workpiece");
        require(!files.save(path, *session.document(), {}, session.bends(), {}),
                "Cannot save machine");
        const auto opened = files.load(path, {}, {});
        require(std::holds_alternative<OpenedProject>(opened), "Machine project rejected");
        const auto &b = std::get<OpenedProject>(opened).bends.at(0);
        require(b.tools && b.tools->machineModel == assignment.machineModel &&
                    b.tools->punchReversed == modern && b.workpieceReversed == modern &&
                    b.workpieceOffsetMm == (modern ? 12.5 : -7.25) &&
                    (!catalog || b.catalogTools == assignment),
                "Lost saved machine profile");
        const auto root = project_fixture::legacyRoot(read(destination));
        for (const auto &badValue :
             {QJsonValue("12.5"), QJsonValue(QJsonValue::Null), QJsonValue(1000001.)}) {
            auto bad = root;
            auto rows = bad.value("bends").toArray();
            auto entry = rows[0].toObject();
            entry.insert("workpieceOffsetMm", badValue);
            rows[0] = entry;
            bad.insert("bends", rows);
            write(destination, QJsonDocument(bad).toJson());
            require(std::holds_alternative<ImportError>(files.load(path, {}, {})),
                    "Invalid axial workpiece offset accepted");
        }
        auto v16 = root;
        auto oldRows = v16.value("bends").toArray();
        auto oldEntry = oldRows[0].toObject();
        oldEntry.remove("workpieceOffsetMm");
        oldRows[0] = oldEntry;
        v16.insert("bends", oldRows);
        v16.insert("version", 16);
        write(destination, QJsonDocument(v16).toJson());
        const auto legacyOffset = files.load(path, {}, {});
        require(std::holds_alternative<OpenedProject>(legacyOffset) &&
                    std::get<OpenedProject>(legacyOffset).bends.front().workpieceOffsetMm == 0,
                "v16 did not retain a centred installation");
        auto old = withoutWorkpieceOrientation(root);
        old.insert("version", 13);
        write(destination, QJsonDocument(old).toJson());
        const auto legacyPart = files.load(path, {}, {});
        require(std::holds_alternative<OpenedProject>(legacyPart) &&
                    !std::get<OpenedProject>(legacyPart).bends.at(0).workpieceReversed,
                "Legacy project changed default workpiece orientation");
        for (const auto &badValue :
             {QJsonValue("true"), QJsonValue(1), QJsonValue(QJsonValue::Null)}) {
            auto bad = root;
            auto rows = bad.value("bends").toArray();
            auto entry = rows[0].toObject();
            entry.insert("workpieceReversed", badValue);
            rows[0] = entry;
            bad.insert("bends", rows);
            write(destination, QJsonDocument(bad).toJson());
            require(std::holds_alternative<ImportError>(files.load(path, {}, {})),
                    "Untyped workpiece orientation accepted");
        }
        auto wrongSchema = root;
        wrongSchema.insert("version", 13);
        write(destination, QJsonDocument(wrongSchema).toJson());
        require(std::holds_alternative<ImportError>(files.load(path, {}, {})),
                "Workpiece orientation accepted under an older schema");
        old.insert("version", 10);
        write(destination, QJsonDocument(old).toJson());
        require(std::holds_alternative<ImportError>(files.load(path, {}, {})),
                "v10 accepted machine data");
        old.insert("version", 12);
        write(destination, QJsonDocument(old).toJson());
        require(variant >= 4 ? std::holds_alternative<ImportError>(files.load(path, {}, {}))
                             : std::holds_alternative<OpenedProject>(files.load(path, {}, {})),
                "v12 changed floor scope or accepted V3");
        old.insert("version", 11);
        write(destination, QJsonDocument(old).toJson());
        require(modern ? std::holds_alternative<ImportError>(files.load(path, {}, {}))
                       : std::holds_alternative<OpenedProject>(files.load(path, {}, {})),
                "v11 changed profile revision or accepted new orientation");
        for (const auto &badValue : {QJsonValue("unknown-machine"), QJsonValue(true)}) {
            auto bad = root;
            auto bends = bad.value("bends").toArray();
            auto entry = bends[0].toObject();
            auto values = entry.value("tools").toObject();
            values.insert("machineModel", badValue);
            entry.insert("tools", values);
            bends[0] = entry;
            bad.insert("bends", bends);
            write(destination, QJsonDocument(bad).toJson());
            require(std::holds_alternative<ImportError>(files.load(path, {}, {})),
                    "Unknown machine accepted");
        }
        auto badOrientation = root;
        auto orientationBends = badOrientation.value("bends").toArray();
        auto orientationEntry = orientationBends[0].toObject();
        auto orientationTools = orientationEntry.value("tools").toObject();
        orientationTools.insert("punchReversed", "true");
        orientationEntry.insert("tools", orientationTools);
        orientationBends[0] = orientationEntry;
        badOrientation.insert("bends", orientationBends);
        write(destination, QJsonDocument(badOrientation).toJson());
        require(std::holds_alternative<ImportError>(files.load(path, {}, {})),
                "Untyped punch orientation accepted");
    }
}
} // namespace
int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    try {
        testProject();
        testSheetProfileProject();
        testSheetProfileRadiusPolicy();
        testBendRadiusVariantProject();
        testBendRadiusRecipeProject();
        testAxialRadiusReliefProject();
        testBendProject();
        testCatalogProject();
        testPrivatePreparation();
        testMachineProfile();
        testLocalAssemblies();
        testHornSnapshots();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    std::cout << "Portable project: embedded snapshot, units, Unicode, relocation, schema, "
                 "integrity and atomic failure passed\n";
}
