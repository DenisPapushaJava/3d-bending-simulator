#include "BendRadiusPanel.h"
#include "FlatDxfPreview.h"
#include "MeasurementText.h"
#include "bending/ui/ImportController.h"

#include <QColor>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QResizeEvent>
#include <QSignalBlocker>
#include <QStringList>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <QVariant>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <map>
#include <span>
#include <utility>

namespace bending::ui {
namespace {
constexpr int stepDelayMs = 260;

class RadiusSpinBox final : public QDoubleSpinBox {
  public:
    using QDoubleSpinBox::QDoubleSpinBox;
    QLineEdit *input() const {
        return lineEdit();
    }
    std::function<void()> stepped;

  protected:
    void stepBy(int steps) override {
        QDoubleSpinBox::stepBy(steps);
        if (stepped)
            stepped();
    }
    void wheelEvent(QWheelEvent *event) override {
        if (hasFocus() || lineEdit()->hasFocus())
            QDoubleSpinBox::wheelEvent(event);
        else
            event->ignore();
    }
};

QString sizeText(const application::FlatPattern &flat) {
    const auto &bounds = flat.info().bounds;
    return QStringLiteral("%1 × %2 мм")
        .arg(measurementText(bounds.maximum.x - bounds.minimum.x),
             measurementText(bounds.maximum.y - bounds.minimum.y));
}

bool sameRadius(double a, double b) {
    return std::abs(a - b) <= 1.e-6;
}

bool sameInputRadius(double value, double exact) {
    // The spin box displays four decimals.
    return std::abs(value - exact) <= .00005 + 1.e-9;
}

const application::DocumentPtr &originalDocument(const application::DocumentPtr &document) {
    if (document && document->metadata().appliedBendRadius)
        return document->metadata().appliedBendRadius->source;
    return document;
}

const application::BendRadiusAxialRelief *axialRelief(const application::Document &document) {
    const auto &recipe = document.metadata().appliedBendRadius;
    return recipe && recipe->axialRelief ? &*recipe->axialRelief : nullptr;
}

QString bendLabel(std::size_t index) {
    return QStringLiteral("B%1").arg(index + 1, 2, 10, QLatin1Char('0'));
}

std::optional<double> estimatedWidth(const application::Document &source,
                                     const application::FlatPattern &flat,
                                     std::span<const std::optional<double>> targets) {
    const auto &info = flat.info();
    const auto &bends = source.metadata().bendAnalysis.bends;
    if (bends.empty() || info.bends.size() != bends.size() || targets.size() != bends.size())
        return {};
    // This estimate is for a single chain of coplanar unfolded bends across one sheet axis.
    const auto &first = info.bends.front();
    const bool acrossX = std::abs(first.offset.x) > std::abs(first.offset.y);
    std::map<std::array<std::size_t, 2>, int> walls;
    std::vector<bool> visited(bends.size());
    double delta = 0.;
    for (const auto &bend : info.bends) {
        if (bend.bendIndex >= bends.size() || visited[bend.bendIndex] ||
            std::abs(acrossX ? bend.offset.y : bend.offset.x) > 1.e-6)
            return {};
        visited[bend.bendIndex] = true;
        const auto &flange = bends[bend.bendIndex].flangeFaces;
        if (++walls[{flange[0], flange[1]}] > 2 || ++walls[{flange[2], flange[3]}] > 2)
            return {};
        const auto radius = targets[bend.bendIndex];
        if (!radius)
            continue;
        const auto k = core::unfoldK(info.settings, *radius, info.thicknessMm);
        const auto allowance =
            k ? core::bendAllowance(*radius, info.thicknessMm, bend.turnRadians, *k) : std::nullopt;
        const double setback = (*radius - bend.radiusMm) * std::tan(bend.turnRadians / 2.);
        if (!allowance || !std::isfinite(setback))
            return {};
        delta += *allowance - bend.allowanceMm - 2. * setback;
    }
    if (walls.size() != bends.size() + 1)
        return {};
    const auto &box = info.bounds;
    const auto width = acrossX ? box.maximum.x - box.minimum.x : box.maximum.y - box.minimum.y;
    return std::isfinite(delta) && width + delta > 0. ? std::optional{width + delta} : std::nullopt;
}
} // namespace

BendRadiusPanel::BendRadiusPanel(ImportController &controller, QWidget *parent)
    : QWidget(parent), controller_(controller), summary_(new QToolButton(this)),
      editSelected_(new QToolButton(this)), editor_(new QWidget(this)),
      scope_(new QComboBox(editor_)), radius_(new RadiusSpinBox(editor_)),
      readOnlyRadius_(new QLabel(editor_)), useCommon_(new QToolButton(editor_)),
      status_(new QLabel(editor_)), offerRelief_(new QToolButton(editor_)),
      reliefInputs_(new QWidget(editor_)), clearance_(new RadiusSpinBox(reliefInputs_)),
      support_(new RadiusSpinBox(reliefInputs_)), checkRelief_(new QToolButton(editor_)),
      previewRelief_(new QToolButton(editor_)), confirmRelief_(new QToolButton(editor_)),
      cancelRelief_(new QToolButton(editor_)), delay_(new QTimer(this)) {
    setObjectName(QStringLiteral("bendRadiusPanel"));
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    summary_->setObjectName(QStringLiteral("editModelBendRadius"));
    summary_->setCheckable(true);
    summary_->setToolButtonStyle(Qt::ToolButtonTextOnly);
    layout->addWidget(summary_, 0, Qt::AlignLeft);
    editSelected_->setObjectName(QStringLiteral("editSelectedModelBendRadius"));
    editSelected_->setAutoRaise(true);
    layout->addWidget(editSelected_, 0, Qt::AlignLeft);
    editSelected_->hide();
    layout->addWidget(editor_);
    editor_->hide();
    auto *editorLayout = new QVBoxLayout(editor_);
    editorLayout->setContentsMargins(0, 0, 0, 0);
    auto *form = new QFormLayout;
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    scope_->setObjectName(QStringLiteral("modelBendRadiusScope"));
    scope_->setAccessibleName(QStringLiteral("Гибы для изменения радиуса модели"));
    form->addRow(QStringLiteral("Гибы"), scope_);
    auto *input = new QHBoxLayout;
    radius_->setObjectName(QStringLiteral("modelBendRadius"));
    radius_->setAccessibleName(QStringLiteral("Внутренний радиус модели"));
    radius_->setDecimals(4);
    radius_->setKeyboardTracking(false);
    radius_->setRange(0., 10000.);
    radius_->setSpecialValueText(QStringLiteral("Разные"));
    radius_->setSuffix(QStringLiteral(" мм"));
    auto *spin = static_cast<RadiusSpinBox *>(radius_);
    spin->installEventFilter(this);
    spin->input()->installEventFilter(this);
    spin->stepped = [this] {
        if (typing_) {
            typing_->acceptable = true;
            finishTyping(true);
        }
    };
    connect(spin->input(), &QLineEdit::textEdited, this, [this] {
        if (typing_) {
            typing_->acceptable = radius_->hasAcceptableInput();
            return;
        }
        typing_ = TypedRadius{scope_->currentIndex(), radius_->hasAcceptableInput()};
        failure_.clear();
        delay_->stop();
        refresh(showingFlat_);
    });
    connect(radius_, &QDoubleSpinBox::editingFinished, this, [this] { finishTyping(false); });
    input->addWidget(radius_, 1);
    readOnlyRadius_->setObjectName(QStringLiteral("modelBendRadiusReadOnly"));
    readOnlyRadius_->setTextFormat(Qt::PlainText);
    input->addWidget(readOnlyRadius_, 1);
    useCommon_->setText(QStringLiteral("Общий R"));
    useCommon_->setToolTip(QStringLiteral("Брать радиус этого гиба из общего значения"));
    input->addWidget(useCommon_);
    form->addRow(QStringLiteral("Радиус R"), input);
    editorLayout->addLayout(form);

    status_->setObjectName(QStringLiteral("modelBendRadiusStatus"));
    status_->setWordWrap(true);
    status_->setTextFormat(Qt::PlainText);
    status_->installEventFilter(this);
    editorLayout->addWidget(status_);

    offerRelief_->setObjectName(QStringLiteral("offerBendRadiusAxialRelief"));
    offerRelief_->setText(QStringLiteral("Подрезать торцы…"));
    editorLayout->addWidget(offerRelief_, 0, Qt::AlignLeft);
    auto *reliefForm = new QFormLayout(reliefInputs_);
    reliefForm->setContentsMargins(0, 0, 0, 0);
    reliefForm->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    clearance_->setObjectName(QStringLiteral("bendRadiusReliefClearance"));
    support_->setObjectName(QStringLiteral("bendRadiusReliefSupport"));
    clearance_->setAccessibleName(QStringLiteral("Минимальный зазор между торцами"));
    support_->setAccessibleName(QStringLiteral("Минимальная ширина оставляемой полосы"));
    support_->setToolTip(QStringLiteral("Ширина металла, который останется у соседнего гиба"));
    for (auto *field : {clearance_, support_}) {
        field->setDecimals(4);
        field->setRange(0., 10000.);
        field->setSingleStep(.1);
        field->setSuffix(QStringLiteral(" мм"));
        field->setSpecialValueText(QStringLiteral("Укажите"));
        field->installEventFilter(this);
        auto *reliefInput = static_cast<RadiusSpinBox *>(field)->input();
        reliefInput->installEventFilter(this);
        connect(reliefInput, &QLineEdit::textEdited, this, [this] { updateAxialReliefControls(); });
        connect(field, &QDoubleSpinBox::valueChanged, this,
                [this] { updateAxialReliefControls(); });
    }
    reliefForm->addRow(QStringLiteral("Зазор от"), clearance_);
    reliefForm->addRow(QStringLiteral("Ширина полосы от"), support_);
    editorLayout->addWidget(reliefInputs_);
    previewRelief_->setObjectName(QStringLiteral("previewBendRadiusAxialRelief"));
    previewRelief_->setText(QStringLiteral("Предпросмотр"));
    previewRelief_->installEventFilter(this);
    editorLayout->addWidget(previewRelief_, 0, Qt::AlignLeft);
    auto *reliefButtons = new QHBoxLayout;
    checkRelief_->setObjectName(QStringLiteral("checkBendRadiusAxialRelief"));
    checkRelief_->setText(QStringLiteral("Проверить подрезку"));
    confirmRelief_->setObjectName(QStringLiteral("applyBendRadiusAxialRelief"));
    confirmRelief_->setText(QStringLiteral("Применить подрезку"));
    cancelRelief_->setText(QStringLiteral("Отмена"));
    cancelRelief_->setObjectName(QStringLiteral("cancelBendRadiusAxialRelief"));
    for (auto *button : {checkRelief_, confirmRelief_, cancelRelief_}) {
        button->installEventFilter(this);
        reliefButtons->addWidget(button);
    }
    reliefButtons->addStretch(1);
    editorLayout->addLayout(reliefButtons);
    connect(offerRelief_, &QToolButton::clicked, this, [this] {
        if (!relief_ || relief_->phase != AxialReliefEdit::Phase::Offer || controller_.hasWork())
            return;
        relief_->phase = AxialReliefEdit::Phase::Parameters;
        refresh(showingFlat_);
        clearance_->setFocus(Qt::OtherFocusReason);
        clearance_->selectAll();
    });
    connect(checkRelief_, &QToolButton::clicked, this, [this] { startAxialRelief(); });
    connect(previewRelief_, &QToolButton::clicked, this, [this] { showAxialReliefPreview(); });
    connect(confirmRelief_, &QToolButton::clicked, this, [this] {
        if (applyVariant && readyAxialRelief())
            applyVariant();
    });
    connect(cancelRelief_, &QToolButton::clicked, this, [this] { cancelDraft(); });
    updateAxialReliefControls();

    delay_->setSingleShot(true);
    connect(summary_, &QToolButton::clicked, this, [this](bool expanded) {
        if (expanded) {
            openEditor(0);
        } else {
            resetForSource(source_);
            refresh(showingFlat_);
        }
    });
    connect(editSelected_, &QToolButton::clicked, this, [this] {
        if (selectedBend_) {
            const auto scope = static_cast<int>(*selectedBend_ + 1);
            if (scopeHasEditableRadius(scope))
                openEditor(scope);
        }
    });
    connect(delay_, &QTimer::timeout, this, [this] { prepare(); });
    connect(scope_, &QComboBox::currentIndexChanged, this, [this] {
        finishTyping(false);
        showScope();
        refresh(showingFlat_);
    });
    connect(radius_, &QDoubleSpinBox::valueChanged, this, [this](double value) {
        if (!typing_)
            changeRadius(value, scope_->currentIndex(), true);
    });
    connect(useCommon_, &QToolButton::clicked, this, [this] {
        if (const auto index = sourceBendForScope(scope_->currentIndex())) {
            individual_[*index].reset();
            showScope();
            schedule(false);
        }
    });
    hide();
}

void BendRadiusPanel::setBuilder(std::shared_ptr<const application::BendRadiusBuilder> builder) {
    builder_ = std::move(builder);
}

void BendRadiusPanel::setSelectedBend(std::optional<std::size_t> index) {
    selectedBend_ = index;
    updateSelectedBend();
}

void BendRadiusPanel::updateSelectedBend() {
    const auto selectedScope = selectedBend_ ? static_cast<int>(*selectedBend_ + 1) : 0;
    const bool showAction = selectedBend_ && scopeHasEditableRadius(selectedScope) &&
                            (!summary_->isChecked() || scope_->currentIndex() != selectedScope);
    editSelected_->setVisible(showAction);
    if (showAction)
        editSelected_->setText(QStringLiteral("Изменить R для %1").arg(bendLabel(*selectedBend_)));
}

void BendRadiusPanel::openEditor(int scopeIndex) {
    finishTyping(false);
    summary_->setChecked(true);
    scope_->setCurrentIndex(scopeIndex);
    refresh(showingFlat_);
    if (source_ && !individual_.empty() && !controller_.flatPattern() && prepareSource)
        prepareSource();
    if (radius_->isEnabled()) {
        radius_->setFocus(Qt::OtherFocusReason);
        radius_->selectAll();
    }
}

void BendRadiusPanel::resetForSource(application::DocumentPtr source, bool keepEditor) {
    const bool expanded = keepEditor && summary_->isChecked();
    const int oldScope = expanded ? scope_->currentIndex() : 0;
    const QVariant oldBend = oldScope > 0 ? scope_->itemData(oldScope) : QVariant{};
    const bool sameDocument = source == source_;
    if (!sameDocument)
        selectedBend_.reset();
    delay_->stop();
    typing_.reset();
    relief_.reset();
    draft_ = false;
    queued_ = false;
    failure_.clear();
    source_ = std::move(source);
    sourceEditRevision_ = controller_.session().editRevision();
    common_.reset();
    individual_.clear();
    requested_.clear();
    const QSignalBlocker scopeBlock(scope_);
    scope_->clear();
    scope_->addItem(QStringLiteral("Все гибы"));
    if (source_) {
        individual_.resize(original().metadata().bendAnalysis.bends.size());
        const auto &metadata = source_->metadata();
        const auto &bindings = metadata.radiusSourceBends;
        for (std::size_t i = 0; i < metadata.bendAnalysis.bends.size(); ++i) {
            auto index = std::optional{i};
            if (metadata.appliedBendRadius)
                index = i < bindings.size() ? bindings[i] : std::nullopt;
            const auto bendData = index && *index < individual_.size()
                                      ? QVariant::fromValue(static_cast<qulonglong>(*index))
                                      : QVariant{};
            scope_->addItem(bendLabel(i), bendData);
        }
        requested_ = targets();
    }
    // Publication can reorder recognized bends. Keep the physical bend in the editor.
    const auto previousScope = sameDocument ? oldScope : 0;
    const auto newScope = oldBend.isValid() ? scope_->findData(oldBend) : previousScope;
    scope_->setCurrentIndex(newScope >= 0 && newScope < scope_->count() ? newScope : 0);
    summary_->setChecked(expanded);
    editor_->setVisible(expanded);
    showScope();
}

const application::Document &BendRadiusPanel::original() const {
    return *originalDocument(source_);
}

std::optional<std::size_t> BendRadiusPanel::sourceBendForScope(int scope) const {
    if (scope <= 0 || scope >= scope_->count())
        return {};
    const auto value = scope_->itemData(scope);
    if (!value.isValid())
        return {};
    return static_cast<std::size_t>(value.toULongLong());
}

bool BendRadiusPanel::scopeHasEditableRadius(int scope) const {
    if (!source_)
        return false;
    const auto &bends = original().metadata().bendAnalysis.bends;
    if (scope == 0) {
        if (std::ranges::any_of(bends, [](const auto &bend) { return !bend.trimmedEnds; }))
            return true;
        const auto flat = controller_.flatPattern();
        return flat && flat->info().cutProfile &&
               (source_->metadata().appliedBendRadius || !flat->info().trimmedRadiusBends.empty());
    }
    const auto index = sourceBendForScope(scope);
    if (!index)
        return false;
    return !bends[*index].trimmedEnds || trimmedScopeConfirmed(scope);
}

bool BendRadiusPanel::trimmedScopeConfirmed(int scope) const {
    const auto flat = controller_.flatPattern();
    if (scope <= 0 || !flat || !flat->info().cutProfile)
        return false;
    const auto index = sourceBendForScope(scope);
    const auto &recipe = source_->metadata().appliedBendRadius;
    // An applied trim can alter the current seam. Retrying or restoring its radius
    // is checked against the same original document in the CAD worker.
    return (index && recipe && *index < recipe->radii.size() && recipe->radii[*index]) ||
           std::ranges::find(flat->info().trimmedRadiusBends,
                             static_cast<std::size_t>(scope - 1)) !=
               flat->info().trimmedRadiusBends.end();
}

double BendRadiusPanel::activeRadius(std::size_t index) const {
    const auto &recipe = source_->metadata().appliedBendRadius;
    const auto baseline = original().metadata().bendAnalysis.bends[index].innerRadiusMm;
    return recipe ? recipe->radii[index].value_or(baseline) : baseline;
}

double BendRadiusPanel::draftRadius(std::size_t index) const {
    return individual_[index].value_or(common_.value_or(activeRadius(index)));
}

void BendRadiusPanel::showScope() {
    const auto selected = scope_->currentIndex();
    const QSignalBlocker radiusBlock(radius_);
    if (selected <= 0 || !source_) {
        double value = 0.;
        if (!individual_.empty()) {
            value = draftRadius(0);
            for (std::size_t i = 1; i < individual_.size(); ++i)
                if (!sameInputRadius(draftRadius(i), value)) {
                    value = 0.;
                    break;
                }
        }
        radius_->setValue(value);
        radius_->setToolTip(QStringLiteral("Сохраняются наружные размеры, толщина и углы детали"));
        useCommon_->hide();
    } else if (const auto index = sourceBendForScope(selected)) {
        const bool editable = scopeHasEditableRadius(selected);
        radius_->setValue(editable ? draftRadius(*index) : activeRadius(*index));
        radius_->setToolTip(
            QStringLiteral("Текущий радиус: %1 мм").arg(measurementText(activeRadius(*index))));
        useCommon_->setVisible(editable && individual_[*index].has_value());
    } else {
        radius_->setValue(source_->metadata()
                              .bendAnalysis.bends[static_cast<std::size_t>(selected - 1)]
                              .innerRadiusMm);
        radius_->setToolTip({});
        useCommon_->hide();
    }
    readOnlyRadius_->setText(radius_->value() > 0. ? QStringLiteral("%1 мм").arg(measurementText(
                                                         radius_->value(), radius_->decimals()))
                                                   : radius_->specialValueText());
}

std::vector<std::optional<double>> BendRadiusPanel::targets() const {
    const auto &bends = original().metadata().bendAnalysis.bends;
    std::vector<std::optional<double>> result(individual_.size());
    for (std::size_t i = 0; i < result.size(); ++i) {
        const auto radius = draftRadius(i);
        if (!sameInputRadius(radius, bends[i].innerRadiusMm))
            result[i] = radius;
    }
    return result;
}

void BendRadiusPanel::changeRadius(double value, int scope, bool defer) {
    if (!scopeHasEditableRadius(scope))
        return;
    if (value <= 0.) {
        cancelDraft(QStringLiteral("Введите радиус больше нуля."));
        return;
    }
    if (scope <= 0) {
        common_ = value;
        std::ranges::fill(individual_, std::nullopt);
    } else if (const auto index = sourceBendForScope(scope)) {
        individual_[*index] = value;
        useCommon_->show();
    }
    schedule(defer);
}

void BendRadiusPanel::finishTyping(bool defer) {
    if (!typing_)
        return;
    const auto edit = *typing_;
    if (!edit.acceptable) {
        cancelDraft(QStringLiteral("Введите радиус больше нуля."));
        return;
    }
    radius_->interpretText();
    typing_.reset();
    changeRadius(radius_->value(), edit.scope, defer);
    refresh(showingFlat_);
}

void BendRadiusPanel::schedule(bool defer) {
    if (!source_)
        return;
    auto requested = targets();
    if (requested == requested_) {
        if (queued_ && !delay_->isActive())
            delay_->start(defer ? stepDelayMs : 0);
        return;
    }
    relief_.reset();
    failure_.clear();
    requested_ = std::move(requested);
    const auto &bends = original().metadata().bendAnalysis.bends;
    bool changed = false;
    for (std::size_t i = 0; i < requested_.size() && !changed; ++i)
        changed = !sameInputRadius(requested_[i].value_or(bends[i].innerRadiusMm), activeRadius(i));
    if (!draft_)
        sourceEditRevision_ = controller_.session().editRevision();
    draft_ = changed;
    queued_ = changed;
    if (changed) {
        delay_->start(defer ? stepDelayMs : 0);
        if (!controller_.setBendRadiusDraft(builder_, requested_))
            cancelDraft(QStringLiteral("Не удалось начать проверку радиуса."));
    } else {
        delay_->stop();
        controller_.cancelBendRadiusDraft();
    }
}

void BendRadiusPanel::prepare() {
    if (!draft_ || typing_ || source_ != controller_.session().document())
        return;
    queued_ = false;
    if (controller_.bendRadiusProposal()) {
        finishDraft();
    } else if (!controller_.prepareBendRadiusVariant()) {
        if (controller_.hasWork())
            queued_ = true;
        else
            cancelDraft(QStringLiteral("Не удалось начать проверку радиуса."));
    }
}

void BendRadiusPanel::finishDraft() {
    if (!draft_ || typing_ || queued_ || controller_.hasWork())
        return;
    const auto &proposal = controller_.bendRadiusProposal();
    if (!proposal)
        return;
    if (const auto *error = std::get_if<application::ImportError>(&*proposal)) {
        auto failure = radiusFailureText(*error);
        if (relief_) {
            rejectAxialRelief(std::move(failure));
        } else if (error->code == application::ImportErrorCode::BendRadiusAxialReliefAvailable) {
            auto radii = requested_;
            cancelDraft(std::move(failure));
            relief_ = AxialReliefEdit{AxialReliefEdit::Phase::Offer, std::move(radii)};
            const auto *previous = axialRelief(*source_);
            clearance_->setValue(previous ? previous->clearanceMm : 0.);
            support_->setValue(previous ? previous->supportMm : 0.);
            refresh(showingFlat_);
        } else {
            cancelDraft(std::move(failure));
        }
    } else if (axialRelief(*std::get<application::BendRadiusVariant>(*proposal).document)) {
        if (relief_ && relief_->phase == AxialReliefEdit::Phase::Checking) {
            relief_->phase = AxialReliefEdit::Phase::Ready;
            refresh(showingFlat_);
        }
    } else if (applyVariant) {
        applyVariant();
    }
}

void BendRadiusPanel::startAxialRelief() {
    if (!relief_ || relief_->phase != AxialReliefEdit::Phase::Parameters || controller_.hasWork() ||
        source_ != controller_.session().document() ||
        sourceEditRevision_ != controller_.session().editRevision() ||
        !clearance_->hasAcceptableInput() || !support_->hasAcceptableInput())
        return;
    clearance_->interpretText();
    support_->interpretText();
    if (clearance_->value() <= 0. || support_->value() <= 0.)
        return;
    failure_.clear();
    requested_ = relief_->radii;
    relief_->phase = AxialReliefEdit::Phase::Checking;
    draft_ = true;
    queued_ = true;
    const application::BendRadiusAxialRelief inputs{clearance_->value(), support_->value(), {}};
    if (!controller_.setBendRadiusDraft(builder_, requested_, inputs)) {
        rejectAxialRelief(QStringLiteral("Не удалось начать проверку подрезки."));
        return;
    }
    delay_->start(0);
}

void BendRadiusPanel::rejectAxialRelief(QString failure) {
    auto radii = std::move(relief_->radii);
    cancelDraft(std::move(failure));
    relief_ = AxialReliefEdit{AxialReliefEdit::Phase::Parameters, std::move(radii)};
    refresh(showingFlat_);
}

void BendRadiusPanel::updateAxialReliefControls() {
    const auto phase = relief_ && !typing_ ? std::optional{relief_->phase} : std::nullopt;
    const bool ready = phase == AxialReliefEdit::Phase::Ready;
    const bool entering = phase == AxialReliefEdit::Phase::Parameters;
    const bool checking = phase == AxialReliefEdit::Phase::Checking;
    const bool idle = !controller_.hasWork();
    offerRelief_->setVisible(phase == AxialReliefEdit::Phase::Offer);
    offerRelief_->setEnabled(idle);
    reliefInputs_->setVisible(entering || checking);
    reliefInputs_->setEnabled(entering && idle);
    checkRelief_->setVisible(entering);
    checkRelief_->setEnabled(idle && clearance_->hasAcceptableInput() &&
                             support_->hasAcceptableInput() && clearance_->value() > 0. &&
                             support_->value() > 0.);
    previewRelief_->setVisible(ready);
    previewRelief_->setEnabled(idle);
    confirmRelief_->setVisible(ready);
    confirmRelief_->setEnabled(idle);
    cancelRelief_->setVisible(entering || checking || ready);
}

const application::BendRadiusVariant *BendRadiusPanel::readyAxialRelief() const {
    if (!draft_ || typing_ || !relief_ || relief_->phase != AxialReliefEdit::Phase::Ready ||
        controller_.hasWork())
        return nullptr;
    const auto &proposal = controller_.bendRadiusProposal();
    const auto *variant =
        proposal ? std::get_if<application::BendRadiusVariant>(&*proposal) : nullptr;
    return variant && axialRelief(*variant->document) ? variant : nullptr;
}

void BendRadiusPanel::showAxialReliefPreview() {
    const auto *candidate = readyAxialRelief();
    if (!candidate)
        return;
    auto *dialog = new QDialog(this);
    dialog->setObjectName(QStringLiteral("bendRadiusAxialReliefPreviewDialog"));
    dialog->setWindowTitle(QStringLiteral("Развёртка с подрезкой"));
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    auto *layout = new QVBoxLayout(dialog);
    auto *preview = new FlatDxfPreview(dialog);
    preview->setObjectName(QStringLiteral("bendRadiusAxialReliefFlatPreview"));
    preview->setAccessibleName(QStringLiteral("Проверенный контур с подрезкой торцов"));
    preview->setPattern(candidate->flat);
    preview->setBends(true, QColor(Qt::red));
    layout->addWidget(preview, 1);
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Close, dialog);
    buttons->button(QDialogButtonBox::Close)->setText(QStringLiteral("Закрыть"));
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::rejected, dialog, &QDialog::reject);
    connect(&controller_, &ImportController::stateChanged, dialog,
            [this, dialog, document = candidate->document] {
                const auto *current = readyAxialRelief();
                if (!current || current->document != document)
                    dialog->reject();
            });
    dialog->resize(760, 540);
    dialog->open();
}

QString BendRadiusPanel::axialReliefText(const application::BendRadiusVariant &variant) const {
    const auto &recipe = *variant.document->metadata().appliedBendRadius;
    const auto &relief = *recipe.axialRelief;
    const auto firstRadius =
        std::ranges::find_if(recipe.radii, [](const auto &radius) { return radius.has_value(); });
    const bool uniform = firstRadius != recipe.radii.end() &&
                         std::ranges::all_of(recipe.radii, [&](const auto &radius) {
                             return !radius || sameRadius(*radius, **firstRadius);
                         });
    QStringList lines;
    if (uniform)
        lines.push_back(QStringLiteral("Новый радиус R%1 мм")
                            .arg(measurementText(**firstRadius, radius_->decimals())));
    lines.push_back(QStringLiteral("Развёртка %1").arg(sizeText(*variant.flat)));
    lines.push_back(
        QStringLiteral("Зазор от %1 мм · ширина полосы от %2 мм")
            .arg(measurementText(relief.clearanceMm, 4), measurementText(relief.supportMm, 4)));
    for (std::size_t i = 0; i < relief.axialInsetsMm.size(); ++i) {
        const auto [first, second] = relief.axialInsetsMm[i];
        if (first <= 0. && second <= 0.)
            continue;
        const auto scope = scope_->findData(QVariant::fromValue(static_cast<qulonglong>(i)));
        const auto label = scope > 0 ? scope_->itemText(scope) : bendLabel(i);
        auto detail = first > 0. && second > 0.
                          ? QStringLiteral("%1 · два торца, %2 и %3 мм")
                                .arg(label, measurementText(first, 4), measurementText(second, 4))
                          : QStringLiteral("%1 · один торец, %2 мм")
                                .arg(label, measurementText(std::max(first, second), 4));
        if (!uniform && recipe.radii[i])
            detail += QStringLiteral(" · R%1 мм")
                          .arg(measurementText(*recipe.radii[i], radius_->decimals()));
        lines.push_back(std::move(detail));
    }
    return lines.join(QLatin1Char('\n'));
}

QString BendRadiusPanel::radiusFailureText(const application::ImportError &error) const {
    // The chosen scope may have changed while the committed request was being checked.
    const auto &bends = original().metadata().bendAnalysis.bends;
    std::optional<std::pair<double, double>> firstChange;
    bool differentAttempts = false;
    bool differentPrevious = false;
    for (std::size_t i = 0; i < requested_.size(); ++i) {
        const auto value = requested_[i].value_or(bends[i].innerRadiusMm);
        const auto applied = activeRadius(i);
        if (sameInputRadius(value, applied))
            continue;
        if (firstChange) {
            differentAttempts |= !sameInputRadius(value, firstChange->first);
            differentPrevious |= !sameInputRadius(applied, firstChange->second);
        } else {
            firstChange = std::pair{value, applied};
        }
    }

    QString message = firstChange && !differentAttempts
                          ? QStringLiteral("R%1 не применён.")
                                .arg(measurementText(firstChange->first, radius_->decimals()))
                          : QStringLiteral("Радиусы не изменены.");
    if (firstChange && !differentPrevious)
        message += QStringLiteral(" Текущий R%1.")
                       .arg(measurementText(firstChange->second, radius_->decimals()));

    const auto detail = QString::fromStdString(error.detail);
    if (!detail.isEmpty()) {
        message += QLatin1Char('\n');
        if (error.sourceBendIndex) {
            const auto scope = scope_->findData(
                QVariant::fromValue(static_cast<qulonglong>(*error.sourceBendIndex)));
            if (scope > 0)
                message += scope_->itemText(scope) + QStringLiteral(" · ");
        }
        message += detail;
    }
    return message;
}

void BendRadiusPanel::cancelDraft(QString failure) {
    resetForSource(source_, true);
    failure_ = std::move(failure);
    controller_.cancelBendRadiusDraft();
    refresh(showingFlat_);
}

bool BendRadiusPanel::eventFilter(QObject *object, QEvent *event) {
    if (object == status_ && event->type() == QEvent::Resize) {
        const auto *resize = static_cast<QResizeEvent *>(event);
        if (resize->oldSize().width() != resize->size().width())
            fitStatusText();
    }
    if ((draft_ || typing_ || relief_) &&
        (event->type() == QEvent::ShortcutOverride || event->type() == QEvent::KeyPress) &&
        static_cast<QKeyEvent *>(event)->key() == Qt::Key_Escape) {
        event->accept();
        if (event->type() == QEvent::KeyPress)
            cancelDraft();
        return true;
    }
    return QWidget::eventFilter(object, event);
}

void BendRadiusPanel::fitStatusText() {
    const auto width = status_->width();
    if (width <= 0)
        return;
    // Let the enclosing scroll area grow to fit the report. QLabel's normal
    // minimum may shrink it to a single line when the sidebar is crowded.
    status_->setMinimumHeight(0);
    status_->setMinimumHeight(
        std::max(status_->fontMetrics().height(), status_->heightForWidth(width)));
}

void BendRadiusPanel::refresh(bool showingFlat) {
    showingFlat_ = showingFlat;
    const auto &session = controller_.session();
    if (source_ != session.document()) {
        const bool sameOriginal = source_ && session.document() &&
                                  originalDocument(source_) == originalDocument(session.document());
        resetForSource(session.document(), sameOriginal);
    } else if (draft_ && !controller_.isBendRadiusEditing()) {
        resetForSource(session.document());
    }
    if ((draft_ || relief_) && sourceEditRevision_ != session.editRevision()) {
        cancelDraft();
        return;
    }
    const auto flat = controller_.flatPattern();
    const bool eligible = builder_ && source_ && !source_->metadata().sheetProfile &&
                          !source_->metadata().confirmedTubeProfile && !individual_.empty();
    setVisible(eligible);
    if (!eligible)
        return;
    const auto radius = activeRadius(0);
    bool uniformRadius = true;
    for (std::size_t i = 1; i < individual_.size() && uniformRadius; ++i)
        uniformRadius = sameRadius(radius, activeRadius(i));
    const bool expanded = summary_->isChecked();
    summary_->setText(QStringLiteral("Радиус детали · %1 %2")
                          .arg(uniformRadius ? QStringLiteral("R%1 мм").arg(measurementText(radius))
                                             : QStringLiteral("разные"),
                               expanded ? QStringLiteral("▾") : QStringLiteral("▸")));
    summary_->setEnabled(!draft_);
    updateSelectedBend();
    editor_->setVisible(expanded);
    if (!expanded)
        return;
    updateAxialReliefControls();
    const bool available = flat && flat->info().cutProfile &&
                           flat->info().bends.size() == individual_.size() &&
                           original().metadata().bendAnalysis.interiorContourDiagnostics.empty();
    const bool canEdit = available && (draft_ || typing_ || !controller_.hasWork());
    const bool editableRadius = scopeHasEditableRadius(scope_->currentIndex());
    radius_->setVisible(editableRadius);
    readOnlyRadius_->setVisible(!editableRadius);
    radius_->setEnabled(canEdit && editableRadius);
    status_->setVisible(!editableRadius || !available || typing_ || draft_ || !failure_.isEmpty() ||
                        !showingFlat);
    if (queued_ && !typing_ && available && !delay_->isActive() && !controller_.hasWork())
        delay_->start(0);
    scope_->setEnabled(canEdit || (!editableRadius && !controller_.hasWork()));
    // Applying emits stateChanged and replaces the source. Finish outside a refresh.
    const auto &proposal = controller_.bendRadiusProposal();
    const auto *verified =
        proposal ? std::get_if<application::BendRadiusVariant>(&*proposal) : nullptr;
    const bool awaitingConfirmation =
        verified && relief_ && relief_->phase == AxialReliefEdit::Phase::Ready;
    if (draft_ && !typing_ && !queued_ && !finishing_ && !controller_.hasWork() && proposal &&
        !awaitingConfirmation) {
        finishing_ = true;
        QTimer::singleShot(0, this, [this] {
            finishing_ = false;
            finishDraft();
        });
    }
    const auto previousStatus = status_->text();
    if (!failure_.isEmpty()) {
        status_->setText(failure_);
        status_->setToolTip(QStringLiteral("В просмотре остаётся применённая развёртка."));
    } else if (typing_ && available) {
        status_->setText(QStringLiteral("Enter — применить, Esc — отменить."));
        status_->setToolTip({});
    } else if (awaitingConfirmation) {
        status_->setText(axialReliefText(*verified));
        status_->setToolTip({});
    } else if (relief_ && relief_->phase == AxialReliefEdit::Phase::Checking) {
        status_->setText(QStringLiteral("Проверяем подрезку торцов…"));
        status_->setToolTip({});
    } else if (draft_) {
        if (std::ranges::none_of(requested_, [](const auto &r) { return r.has_value(); })) {
            status_->setText(QStringLiteral("Проверяем развёртку исходного STEP…"));
        } else {
            const auto estimate = flat && !source_->metadata().appliedBendRadius
                                      ? estimatedWidth(*source_, *flat, requested_)
                                      : std::nullopt;
            status_->setText(estimate ? QStringLiteral("Оценка поперечного размера: %1 мм\n"
                                                       "Пересчитываем…")
                                            .arg(measurementText(*estimate))
                                      : QStringLiteral("Пересчитываем…"));
        }
        status_->setToolTip({});
    } else if (!available) {
        if (!session.hasPartInputs()) {
            status_->setText(QStringLiteral("Укажите материал и толщину."));
        } else if (controller_.isPreparingFlatPattern()) {
            status_->setText(QStringLiteral("Готовим развёртку для правки…"));
        } else if (flat || controller_.flatPatternError()) {
            status_->setText(QStringLiteral("Для правки радиуса нужна развёртка с подтверждёнными "
                                            "гибами и контуром."));
        } else {
            status_->setText(QStringLiteral("Подготовьте развёртку для правки радиуса."));
        }
        status_->setToolTip({});
    } else if (!editableRadius) {
        const auto selected = scope_->currentIndex();
        if (selected > 0 && !sourceBendForScope(selected)) {
            status_->setText(QStringLiteral("Связь с исходным гибом не подтверждена."));
        } else {
            status_->setText(QStringLiteral("Изменение радиуса этого подрезанного гиба "
                                            "пока недоступно."));
        }
        status_->setToolTip({});
    } else {
        status_->setText(QStringLiteral("Развёртка %1").arg(sizeText(*flat)));
        status_->setToolTip({});
    }
    if (status_->text() != previousStatus)
        fitStatusText();
}
} // namespace bending::ui
