#include "ntunewidget.h"

#include <algorithm>

#include <QDir>
#include <QFile>
#include <QFontDatabase>
#include <QGridLayout>
#include <QMouseEvent>
#include <QPainter>
#include <QStyle>
#include <cmath>
#include <QDebug>

QString ntuneMonoFamily() {
    static QString family;
    if (family.isEmpty()) {
        family = "monospace";
        for (const auto &f : QFontDatabase().families()) {
            if (f.startsWith("JetBrains Mono")) { family = f; break; }
        }
    }
    return family;
}

static const QColor COLOR_TRACK(0x3a, 0x41, 0x49);
static const QColor COLOR_LANE(0xf4, 0xc2, 0x1b);
static const QColor COLOR_PAINT(0xee, 0xf1, 0xf4);
static const QColor COLOR_MUTED(0x9a, 0xa4, 0xb0);

RangeBar::RangeBar(QWidget *parent) : QWidget(parent) {
    setFixedHeight(90);
}

void RangeBar::setValues(float min, float max, float def, float v) {
    vmin = min; vmax = max; vdef = def; value = v;
    QWidget::update();
}

void RangeBar::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const int pad = 24;
    const int w = width() - 2 * pad;
    auto xOf = [&](float v) { return pad + (vmax > vmin ? (v - vmin) / (vmax - vmin) : 0.f) * w; };

    p.setPen(Qt::NoPen);
    p.setBrush(COLOR_TRACK);
    p.drawRoundedRect(QRectF(pad, 26, w, 14), 7, 7);
    p.setBrush(COLOR_LANE);
    p.drawRoundedRect(QRectF(pad, 26, xOf(value) - pad, 14), 7, 7);
    p.setBrush(COLOR_PAINT);
    p.drawRoundedRect(QRectF(xOf(vdef) - 3, 14, 6, 38), 3, 3);
    QColor halo = COLOR_LANE;
    halo.setAlphaF(0.18);
    p.setBrush(halo);
    p.drawEllipse(QPointF(xOf(value), 33), 27, 27);
    p.setBrush(COLOR_LANE);
    p.drawEllipse(QPointF(xOf(value), 33), 19, 19);

    QFont f(ntuneMonoFamily());
    f.setPixelSize(31);
    p.setFont(f);
    p.setPen(COLOR_MUTED);
    p.drawText(QRectF(pad, 56, w, 34), Qt::AlignLeft | Qt::AlignVCenter, QString::number(vmin));
    p.drawText(QRectF(pad, 56, w, 34), Qt::AlignRight | Qt::AlignVCenter, QString::number(vmax));
}

ProgressBar::ProgressBar(QWidget *parent) : QWidget(parent) {
    setFixedHeight(18);
}

void ProgressBar::setPercent(int p) {
    percent = std::clamp(p, 0, 100);
    QWidget::update();
}

void ProgressBar::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(Qt::NoPen);
    p.setBrush(COLOR_TRACK);
    p.drawRoundedRect(rect(), 9, 9);
    if (percent > 0) {
        p.setBrush(COLOR_LANE);
        p.drawRoundedRect(QRectF(0, 0, width() * percent / 100.0, height()), 9, 9);
    }
}

BigSwitch::BigSwitch(QWidget *parent) : QWidget(parent) {
    setFixedSize(240, 120);
}

void BigSwitch::setOn(bool v) {
    on = v;
    QWidget::update();
}

void BigSwitch::paintEvent(QPaintEvent *) {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(Qt::NoPen);
    p.setBrush(on ? COLOR_LANE : COLOR_TRACK);
    p.drawRoundedRect(rect(), 60, 60);
    p.setBrush(COLOR_PAINT);
    p.drawEllipse(QRectF(on ? 132 : 12, 12, 96, 96));
}

void BigSwitch::mouseReleaseEvent(QMouseEvent *event) {
    if (event->button() == Qt::LeftButton && rect().contains(event->pos())) {
        setOn(!on);
        emit toggled(on);
    }
}


nTuneWidget::nTuneWidget(const TuneItemInfo &itemInfo, QWidget *parent) :
    QWidget(parent), itemInfo(itemInfo)  {
    setAttribute(Qt::WA_StyledBackground, true);
    setupUi();
    if (itemInfo.isSwitch || itemInfo.showsLearning) {
        learnTimer = new QTimer(this);
        learnTimer->setInterval(1000);
        connect(learnTimer, &QTimer::timeout, this, &nTuneWidget::refreshLearning);
    }
    reload();
}

void nTuneWidget::setupUi() {
    auto root = new QHBoxLayout(this);
    root->setContentsMargins(40, 30, 40, 30);
    root->setSpacing(40);

    auto info = new QVBoxLayout();
    info->setSpacing(12);
    auto title = new QLabel(itemInfo.name.isEmpty() ? itemInfo.key : itemInfo.name);
    title->setObjectName("title");
    title->setWordWrap(true);
    auto key = new QLabel(itemInfo.key);
    key->setObjectName("key");
    auto desc = new QLabel(itemInfo.desc);
    desc->setObjectName("desc");
    desc->setWordWrap(true);
    info->addWidget(title);
    info->addWidget(key);
    info->addSpacing(6);
    info->addWidget(desc);

    if (!itemInfo.isSwitch && !itemInfo.upText.isEmpty()) {
        auto hints = new QGridLayout();
        hints->setHorizontalSpacing(18);
        hints->setVerticalSpacing(10);
        hints->setColumnMinimumWidth(0, 140);
        const bool lr = !itemInfo.leftText.isEmpty();
        const QString tags[2] = {lr ? tr("◀ Left") : tr("Raise"), lr ? tr("Right ▶") : tr("Lower")};
        const QString texts[2] = {itemInfo.upText, itemInfo.downText};
        for (int i = 0; i < 2; i++) {
            auto tag = new QLabel(tags[i]);
            tag->setObjectName(i == 0 ? "tagUp" : "tagDown");
            tag->setAlignment(Qt::AlignCenter);
            auto text = new QLabel(texts[i]);
            text->setObjectName("hint");
            text->setWordWrap(true);
            hints->addWidget(tag, i, 0, Qt::AlignTop);
            hints->addWidget(text, i, 1);
        }
        hints->setColumnStretch(1, 1);
        info->addSpacing(8);
        info->addLayout(hints);
    }
    info->addStretch(1);
    if (itemInfo.showsLearning) {
        textLive = new QLabel();
        textLive->setObjectName("live");
        textLive->setWordWrap(true);
        textLive->setTextFormat(Qt::RichText);
        textLive->hide();
        info->addWidget(textLive);
    }
    root->addLayout(info, 1);

    root->addWidget(itemInfo.isSwitch ? buildSwitchControls() : buildNumberControls());
}

QWidget *nTuneWidget::buildNumberControls() {
    auto box = new QWidget();
    box->setFixedWidth(560);
    auto v = new QVBoxLayout(box);
    v->setContentsMargins(0, 0, 0, 0);
    v->setSpacing(18);
    v->addStretch(1);

    auto valueRow = new QHBoxLayout();
    valueRow->setSpacing(8);
    textValue = new QLabel("--");
    textValue->setObjectName("bigValue");
    textUnit = new QLabel(itemInfo.unit);
    textUnit->setObjectName("unit");
    valueRow->addStretch(1);
    valueRow->addWidget(textValue, 0, Qt::AlignBottom);
    valueRow->addWidget(textUnit, 0, Qt::AlignBottom);
    valueRow->addStretch(1);
    v->addLayout(valueRow);

    textDefault = new QLabel();
    textDefault->setObjectName("def");
    textDefault->setAlignment(Qt::AlignCenter);
    v->addWidget(textDefault);

    rangeBar = new RangeBar();
    v->addWidget(rangeBar);

    const bool lr = !itemInfo.leftText.isEmpty() && !itemInfo.rightText.isEmpty();
    btnDecrease = new QPushButton(lr ? itemInfo.leftText : "−");
    btnIncrease = new QPushButton(lr ? itemInfo.rightText : "+");
    for (auto b : {btnDecrease, btnIncrease}) {
        b->setObjectName(lr ? "adj" : "adjBig");
        b->setFixedHeight(120);
    }
    auto btnRow = new QHBoxLayout();
    btnRow->setSpacing(20);
    btnRow->addWidget(btnDecrease);
    btnRow->addWidget(btnIncrease);
    v->addLayout(btnRow);
    connect(btnIncrease, &QPushButton::clicked, [=]() { increase(itemInfo.leftRaises ? -itemInfo.step * stepScale : itemInfo.step * stepScale); });
    connect(btnDecrease, &QPushButton::clicked, [=]() { increase(itemInfo.leftRaises ? itemInfo.step * stepScale : -itemInfo.step * stepScale); });

    auto stepRow = new QHBoxLayout();
    stepRow->setSpacing(12);
    stepRow->addStretch(1);
    for (float scale : {1.0f, 10.0f}) {
        auto b = new QPushButton(tr("by %1").arg(QString::number(itemInfo.step * scale, 'f', itemInfo.precision)));
        b->setObjectName("step");
        b->setCheckable(true);
        b->setChecked(scale == stepScale);
        stepButtons.append(b);
        stepRow->addWidget(b);
        connect(b, &QPushButton::clicked, [=]() {
            stepScale = scale;
            for (auto other : stepButtons) other->setChecked(other == b);
        });
    }
    stepRow->addStretch(1);
    v->addLayout(stepRow);

    auto btnReset = new QPushButton(tr("Reset to default"));
    btnReset->setObjectName("reset");
    connect(btnReset, &QPushButton::clicked, this, &nTuneWidget::reset);
    v->addWidget(btnReset, 0, Qt::AlignHCenter);
    v->addStretch(1);
    return box;
}

QWidget *nTuneWidget::buildSwitchControls() {
    auto box = new QWidget();
    box->setFixedWidth(560);
    auto v = new QVBoxLayout(box);
    v->setContentsMargins(0, 0, 0, 0);
    v->setSpacing(20);
    v->addStretch(1);

    liveSwitch = new BigSwitch();
    v->addWidget(liveSwitch, 0, Qt::AlignHCenter);
    connect(liveSwitch, &BigSwitch::toggled, [=](bool on) { update(load(), on ? 1.0f : 0.0f); });

    textSwitch = new QLabel();
    textSwitch->setObjectName("swLabel");
    textSwitch->setAlignment(Qt::AlignCenter);
    v->addWidget(textSwitch);

    if (itemInfo.key == "useLiveTorque") {
        auto progRow = new QHBoxLayout();
        auto progLabel = new QLabel(tr("Learning progress (builds up above 54 km/h)"));
        progLabel->setObjectName("progText");
        progLabel->setWordWrap(true);
        textProgress = new QLabel("0%");
        textProgress->setObjectName("progPct");
        progRow->addWidget(progLabel, 1);
        progRow->addWidget(textProgress, 0, Qt::AlignBottom);
        v->addSpacing(10);
        v->addLayout(progRow);
        progressBar = new ProgressBar();
        v->addWidget(progressBar);
        textUsing = new QLabel();
        textUsing->setObjectName("using");
        textUsing->setAlignment(Qt::AlignCenter);
        v->addWidget(textUsing);
    }

    auto btnReset = new QPushButton(tr("Reset to default"));
    btnReset->setObjectName("reset");
    connect(btnReset, &QPushButton::clicked, this, &nTuneWidget::reset);
    v->addWidget(btnReset, 0, Qt::AlignHCenter);
    v->addStretch(1);
    return box;
}

void nTuneWidget::showEvent(QShowEvent *event) {
    QWidget::showEvent(event);
    reload();
    if (learnTimer) {
        refreshLearning();
        learnTimer->start();
    }
}

void nTuneWidget::hideEvent(QHideEvent *event) {
    QWidget::hideEvent(event);
    if (learnTimer) learnTimer->stop();
}

QJsonObject nTuneWidget::load() {
    QFile file(itemInfo.fullPath());
    if (!file.open(QIODevice::ReadOnly)) {
        qDebug() << "Failed to open" << itemInfo.fullPath();
        return QJsonObject();
    }

    QByteArray fileContent = file.readAll();
    file.close();

    QJsonDocument jsonDoc = QJsonDocument::fromJson(fileContent);
    if (jsonDoc.isNull()) {
        qDebug() << "Failed to create JSON doc.";
        return QJsonObject();
    }
    if (!jsonDoc.isObject()) {
        qDebug() << "JSON is not an object.";
        return QJsonObject();
    }

    return jsonDoc.object();
}

void nTuneWidget::increase(float step) {

    auto json = load();
    float value = json.value(itemInfo.key).toDouble(defaultValue());

    value += step;
    value = std::round(value * std::pow(10, itemInfo.precision)) / std::pow(10, itemInfo.precision);

    if (value < itemInfo.min) value = itemInfo.min;
    if (value > itemInfo.max) value = itemInfo.max;

    update(json, value);
}

void nTuneWidget::reset() {
    auto json = load();
    const float def = defaultValue();
    if (def != itemInfo.defValue) {
        update(json, def);
        return;
    }
    if (json.contains(itemInfo.key)) {
        json.remove(itemInfo.key);
        save(json);
    }
    showValue(def);
}

float nTuneWidget::defaultValue() const {
    float latAccelFactor, friction;
    if ((itemInfo.key == "latAccelFactor" || itemInfo.key == "friction") && readCarTorqueDefaults(&latAccelFactor, &friction)) {
        const float scale = std::pow(10, itemInfo.precision);
        return std::round((itemInfo.key == "friction" ? friction : latAccelFactor) * scale) / scale;
    }
    return itemInfo.defValue;
}

void nTuneWidget::update(QJsonObject json, float value) {
    json[itemInfo.key] = value;
    showValue(value);
    save(json);
}

void nTuneWidget::showValue(float value) {
    const float def = defaultValue();
    const bool changed = std::abs(value - def) > 0.5 * std::pow(10, -itemInfo.precision);
    if (itemInfo.isSwitch) {
        const bool on = value > 0.5f;
        liveSwitch->setOn(on);
        textSwitch->setText(on ? tr("On") : tr("Off"));
        emit displayChanged(on ? tr("On") : tr("Off"), on, changed);
        if (learnTimer) refreshLearning();
        return;
    }
    textValue->setText(QString::number(value, 'f', itemInfo.precision));
    textDefault->setText(tr("Default %1").arg(itemInfo.toString(def)) + (changed ? tr(" · changed") : ""));
    textDefault->setProperty("changed", changed);
    textDefault->style()->unpolish(textDefault);
    textDefault->style()->polish(textDefault);
    rangeBar->setValues(itemInfo.min, itemInfo.max, def, value);
    emit displayChanged(itemInfo.toString(value), false, changed);
}

void nTuneWidget::reload() {
    auto json = load();
    float value = json.value(itemInfo.key).toDouble(defaultValue());
    showValue(value);
}

void nTuneWidget::refreshLearning() {
    QFile f(QString("%1/%2").arg(CONF_PATH, NTUNE_FILES["lat_torque"]));
    bool switchOn = true;
    if (f.open(QIODevice::ReadOnly)) {
        auto json = QJsonDocument::fromJson(f.readAll()).object();
        switchOn = json.value("useLiveTorque").toDouble(1.0) > 0.5;
    }
    const TorqueLearnState s = readTorqueLearnState();
    const bool usingLearned = switchOn && s.known && s.valid;

    if (textProgress) {
        textProgress->setText(QString("%1%").arg(s.percent));
        progressBar->setPercent(s.percent);
        textUsing->setText(usingLearned ? tr("Now using the learned values") : tr("Now using the nTune values"));
    }
    if (textLive) {
        textLive->setVisible(switchOn);
        if (usingLearned) {
            const float learned = itemInfo.key == "friction" ? s.friction : s.latAccelFactor;
            textLive->setText(tr("Now using the learned value %1. This value is only the base for learning.")
                              .arg(QString("<span style='color:#f4c21b; font-weight:700;'>%1</span>").arg(learned, 0, 'f', itemInfo.precision)));
        } else {
            textLive->setText(tr("Learning %1% · this value is used until learning completes.").arg(s.percent));
        }
    }
}

void nTuneWidget::save(QJsonObject json) {
    QDir().mkpath(CONF_PATH);
    QFile file(itemInfo.fullPath());
    if (!file.open(QIODevice::WriteOnly)) {
        qWarning() << "Could not open file for writing:" << itemInfo.fullPath();
        return;
    }

    QJsonDocument doc(json);
    file.write(doc.toJson());
    file.close();
}
