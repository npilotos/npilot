#include "ntunepannel.h"
#include "ntunewidget.h"
#include <QStringListModel>
#include <QList>
#include <QHBoxLayout>
#include <QFile>
#include <QStyle>
#include <QScrollArea>
#include <QScroller>
#include <QScrollBar>

#include "selfdrive/ui/qt/offroad/npilot_status.h"

QMap<QString, QString> NTUNE_FILES = {
  { "common", "common.json" },
  { "scc", "scc_v3.json" },
  { "lat_torque", "lat_torque_v4.json" }
};

nTuneMainWidget::nTuneMainWidget(QWidget *parent)
    : QWidget{parent} {

    mainTitles = {tr("Steering"), tr("Accel · Brake")};

    steeringKind = readCarLateralKind();
    mainItems = {
    // Lateral (steering)
    steeringItems(steeringKind),
    {
        // Longitudinal (speed / braking)
        TuneItemInfo(NTUNE_FILES["scc"], "longActuatorDelay", tr("How early to start accelerating and braking."),
                     0.5f, 0.1f, 1.0f, 0.05f, 2, tr("s"))
            .named(tr("Start early"), tr("Starts earlier. Too high stops and starts too early."),
                   tr("Starts later. Feels rushed after closing in on the lead.")),
        TuneItemInfo(NTUNE_FILES["scc"], "comfortBrake", tr("How hard braking may be."),
                     2.6f, 2.3f, 3.0f, 0.1f, 1)
            .named(tr("Brake strength"), tr("Brakes later and harder."),
                   tr("Brakes earlier and softer, keeping more distance.")),
        TuneItemInfo(NTUNE_FILES["scc"], "stopDistance", tr("The distance to keep behind the lead when stopping."),
                     5.0f, 4.0f, 7.0f, 0.1f, 1, "m")
            .named(tr("Stop distance"), tr("Stops further back."),
                   tr("Stops closer. It may not stop at exactly this distance.")),
    },
    };

    if (isNpilotOS()) {
        // modeld shows the model the road from the comma 4's camera position (selfdrive/controls/ntune.py cameraOffset)
        mainTitles.append(tr("Camera"));
        mainItems.append({
            TuneItemInfo(NTUNE_FILES["common"], "cameraOffset",
                         tr("Corrects how far the phone is mounted to the side of the car's center."),
                         0.0f, -20.0f, 20.0f, 0.5f, 1, "cm")
                .withButtons(tr("◀ Car to the left"), tr("Car to the right ▶"), true)
                .named(tr("Car position"), tr("The car keeps further left."), tr("The car keeps further right.")),
        });
    }

    setAttribute(Qt::WA_StyledBackground, true);
    setStyleSheet(QString(R"(
        * { color: #eef1f4; font-size: 40px; }
        nTuneMainWidget { background-color: #1d2126; border-radius: 30px; }
        QLabel#ntHeader { color: #f4c21b; font-size: 40px; font-weight: 700; padding-left: 12px; }
        QListView { background-color: transparent; border: none; font-size: 44px; font-weight: 600; }
        QListView::item { padding: 22px 22px; border-radius: 20px; color: #9aa4b0; }
        QListView::item:selected { background-color: #2f353c; color: #eef1f4; }
        TuneChip { background-color: #262b31; border: 3px solid #262b31; border-radius: 22px; }
        TuneChip[selected="true"] { background-color: #2f353c; border-color: #f4c21b; }
        QLabel#chipName { font-size: 33px; font-weight: 700; color: #cdd3da; }
        QLabel#chipKey { font-family: "@MONO@"; font-size: 35px; color: #f4c21b; }
        QLabel#chipValue { font-family: "@MONO@"; font-size: 42px; font-weight: 600; }
        QLabel#chipValue[accent="true"] { color: #f4c21b; }
        QLabel#chipDot { background-color: #f4c21b; border-radius: 8px; }
        nTuneWidget { background-color: #262b31; border-radius: 26px; }
        QLabel#title { font-size: 54px; font-weight: 700; }
        QLabel#key { font-family: "@MONO@"; font-size: 46px; color: #f4c21b; }
        QLabel#desc { font-size: 43px; color: #d5dbe2; }
        QLabel#tagUp, QLabel#tagDown { font-size: 33px; font-weight: 700; border-radius: 22px; padding: 6px 12px; }
        QLabel#tagUp { background-color: #f4c21b; color: #22272d; }
        QLabel#tagDown { background-color: #3a4149; }
        QLabel#hint { font-size: 39px; color: #cdd3da; }
        QLabel#live { font-size: 36px; color: #9aa4b0; background-color: #1d2126; border-radius: 16px; padding: 14px 20px; }
        QLabel#bigValue { font-family: "@MONO@"; font-size: 120px; font-weight: 600; }
        QLabel#unit { font-size: 44px; color: #9aa4b0; padding-bottom: 14px; }
        QLabel#def { font-size: 39px; color: #9aa4b0; }
        QLabel#def[changed="true"] { color: #f4c21b; }
        QPushButton#adj, QPushButton#adjBig { background-color: #3a4149; border: none; border-radius: 26px; font-weight: 700; }
        QPushButton#adj { font-size: 35px; padding: 0 8px; }
        QPushButton#adjBig { font-size: 80px; font-weight: 500; }
        QPushButton#adj:pressed, QPushButton#adjBig:pressed { background-color: #f4c21b; color: #22272d; }
        QPushButton#step { font-family: "@MONO@"; font-size: 36px; color: #9aa4b0; background-color: transparent;
                           border: 2px solid #3a4149; border-radius: 26px; padding: 8px 22px; }
        QPushButton#step:checked { border-color: #f4c21b; color: #f4c21b; }
        QPushButton#reset { background-color: transparent; border: none; color: #9aa4b0; font-size: 39px; text-decoration: underline; padding: 6px; }
        QLabel#swLabel { font-size: 46px; font-weight: 700; }
        QLabel#progText { font-size: 36px; color: #9aa4b0; }
        QLabel#progPct { font-family: "@MONO@"; font-size: 36px; }
        QLabel#using { font-size: 39px; color: #cdd3da; }
    )").replace("@MONO@", ntuneMonoFamily()));

    QHBoxLayout *layout = new QHBoxLayout(this);
    layout->setContentsMargins(20, 24, 24, 24);
    layout->setSpacing(20);

    auto left = new QVBoxLayout();
    left->setSpacing(18);
    auto header = new QLabel("NTUNE");
    header->setObjectName("ntHeader");
    left->addWidget(header);

    QStringListModel *model = new QStringListModel(mainTitles);
    listView = new QListView();
    listView->setModel(model);
    listView->setSelectionMode(QAbstractItemView::SingleSelection);
    listView->setEditTriggers(QAbstractItemView::NoEditTriggers);
    listView->setSpacing(4);
    listView->setFocusPolicy(Qt::NoFocus);
    listView->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    listView->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    listView->selectionModel()->select(model->index(0, 0), QItemSelectionModel::Select);
    left->addWidget(listView, 1);

    stackedWidget = new QStackedWidget;
    foreach (auto items, mainItems) {
        stackedWidget->addWidget(new nTunePannel(items));
    }

    layout->addLayout(left, 0);
    listView->setFixedWidth(350);
    layout->addWidget(stackedWidget, 1);

    QObject::connect(listView->selectionModel(), &QItemSelectionModel::currentChanged,
                     [&](const QModelIndex &current, const QModelIndex &previous) {
                         this->stackedWidget->setCurrentIndex(current.row());
                     });
}

QList<TuneItemInfo> nTuneMainWidget::steeringItems(CarLateralKind kind) {
    if (kind == CarLateralKind::Other) {
        return {
        TuneItemInfo(NTUNE_FILES["common"], "pathFactor", tr("How much to follow the curve."),
                     0.96f, 0.9f, 1.1f, 0.01f, 2)
            .named(tr("Curve amount"), tr("Turns more. Too high cuts into the inside of the curve."),
                   tr("Turns less. Too low drifts to the outside.")),
        };
    }
    return {
        TuneItemInfo(NTUNE_FILES["lat_torque"], "useLiveTorque",
                     tr("Learns the steering force and friction compensation that fit your car while driving. When on, the learned values are used once learning completes."),
                     1.0f, 0.0f, 1.0f, 1.0f, 0)
            .asSwitch().named(tr("Use learned values")),
        TuneItemInfo(NTUNE_FILES["common"], "pathFactor", tr("How much to follow the curve."),
                     0.96f, 0.9f, 1.1f, 0.01f, 2)
            .named(tr("Curve amount"), tr("Turns more. Too high cuts into the inside of the curve."),
                   tr("Turns less. Too low drifts to the outside.")),
        TuneItemInfo(NTUNE_FILES["lat_torque"], "latAccelFactor",
                     tr("How strongly to turn the wheel in curves. A smaller number is stronger."), 2.3f, 0.5f, 4.5f, 0.1f, 2)
            .named(tr("Steering force"), tr("Lighter steering. May turn less in sharp curves."),
                   tr("Stronger steering. Too low can shake or turn too much."))
            .withLearning(),
        TuneItemInfo(NTUNE_FILES["lat_torque"], "friction",
                     tr("Extra force that pulls the car back when it drifts slightly off the lane center."), 0.1f, 0.0f, 0.2f, 0.01f, 3)
            .named(tr("Friction compensation"), tr("Corrects right away. Too high moves in jerks."),
                   tr("Slow to correct, drifts within the lane."))
            .withLearning(),
        TuneItemInfo(NTUNE_FILES["lat_torque"], "angle_deadzone",
                     tr("Differences smaller than this angle are not corrected."), 0.0f, 0.0f, 2.0f, 0.01f, 2, "°")
            .named(tr("Ignore angle"), tr("Less fine shaking, but small offsets are corrected later."),
                   tr("Corrects even small differences right away.")),
    };
}

void nTuneMainWidget::showEvent(QShowEvent *event) {
    QWidget::showEvent(event);
    const CarLateralKind kind = readCarLateralKind();
    const bool wasOther = steeringKind == CarLateralKind::Other;
    steeringKind = kind;
    if (wasOther == (kind == CarLateralKind::Other)) return;
    QWidget *old = stackedWidget->widget(0);
    mainItems[0] = steeringItems(kind);
    stackedWidget->insertWidget(0, new nTunePannel(mainItems[0]));
    stackedWidget->removeWidget(old);
    old->deleteLater();
    stackedWidget->setCurrentIndex(listView->currentIndex().isValid() ? listView->currentIndex().row() : 0);
}

TuneChip::TuneChip(const TuneItemInfo &item, QWidget *parent) : QFrame(parent) {
    auto v = new QVBoxLayout(this);
    v->setContentsMargins(18, 12, 18, 12);
    v->setSpacing(4);
    auto name = new QLabel(item.name.isEmpty() ? item.key : item.name);
    name->setObjectName("chipName");
    auto key = new QLabel(item.key);
    key->setObjectName("chipKey");
    value = new QLabel("--");
    value->setObjectName("chipValue");
    for (auto l : {name, key, value}) {
        l->setAttribute(Qt::WA_TransparentForMouseEvents);
        v->addWidget(l);
    }
    dot = new QLabel(this);
    dot->setObjectName("chipDot");
    dot->setFixedSize(16, 16);
    dot->setAttribute(Qt::WA_TransparentForMouseEvents);
    dot->hide();
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
}

void TuneChip::setSelected(bool selected) {
    setProperty("selected", selected);
    style()->unpolish(this);
    style()->polish(this);
}

void TuneChip::setValue(const QString &text, bool accent, bool changed) {
    value->setText(text);
    value->setProperty("accent", accent);
    value->style()->unpolish(value);
    value->style()->polish(value);
    dot->setVisible(changed);
}

void TuneChip::resizeEvent(QResizeEvent *event) {
    QFrame::resizeEvent(event);
    dot->move(width() - 34, 18);
}

void TuneChip::mouseReleaseEvent(QMouseEvent *event) {
    if (rect().contains(event->pos())) emit clicked();
    QFrame::mouseReleaseEvent(event);
}

nTunePannel::nTunePannel(QList<TuneItemInfo>& items, QWidget *parent)
    : QWidget{parent} {

    QVBoxLayout *layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(20);

    auto chipBox = new QWidget();
    chipBox->setAttribute(Qt::WA_StyledBackground, true);
    chipBox->setStyleSheet("background-color: transparent;");
    auto chipRow = new QHBoxLayout(chipBox);
    chipRow->setContentsMargins(0, 0, 0, 0);
    chipRow->setSpacing(16);
    chipScroll = new QScrollArea();
    chipScroll->setWidget(chipBox);
    chipScroll->setWidgetResizable(true);
    chipScroll->setFrameShape(QFrame::NoFrame);
    chipScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    chipScroll->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    chipScroll->setStyleSheet("QScrollArea { background-color: transparent; }");
    chipScroll->viewport()->setStyleSheet("background-color: transparent;");
    QScroller::grabGesture(chipScroll->viewport(), QScroller::LeftMouseButtonGesture);
    stackedWidget = new QStackedWidget;

    for (int i = 0; i < items.size(); i++) {
        auto chip = new TuneChip(items[i]);
        auto detail = new nTuneWidget(items[i]);
        connect(detail, &nTuneWidget::displayChanged, chip, &TuneChip::setValue);
        connect(chip, &TuneChip::clicked, [=]() { select(i); });
        detail->reload();
        chips.append(chip);
        chipRow->addWidget(chip, 1);
        stackedWidget->addWidget(detail);
    }
    for (int i = items.size(); i < 5; i++) chipRow->addStretch(1);

    layout->addWidget(chipScroll);
    layout->addWidget(stackedWidget, 1);
    select(0);
}

void nTunePannel::showEvent(QShowEvent *event) {
    QWidget::showEvent(event);
    chipScroll->setFixedHeight(chipScroll->widget()->sizeHint().height());
}

void nTunePannel::select(int index) {
    stackedWidget->setCurrentIndex(index);
    for (int i = 0; i < chips.size(); i++) chips[i]->setSelected(i == index);
    if (index >= 0 && index < chips.size()) {
        QScroller::scroller(chipScroll->viewport())->ensureVisible(QRectF(chips[index]->geometry()), 24, 0, 250);
    }
}
