#pragma once

#include <QWidget>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <QHBoxLayout>
#include <QJsonObject>
#include <QJsonDocument>
#include <QMap>
#include <QTimer>

#define CONF_PATH "/data/ntune"

extern QMap<QString, QString> NTUNE_FILES;

class TuneItemInfo {
private:
    QString confPath;
public:
    QString key;
    QString desc;
    float defValue;
    float min;
    float max;
    float step;
    int precision;
    QString unit;
    // Optional texts for the left and right buttons instead of - / +;
    // leftRaises: the left button raises the value (the right one lowers it)
    QString leftText;
    QString rightText;
    bool leftRaises = false;
    bool isSwitch = false;
    QString name;
    QString upText;
    QString downText;
    bool showsLearning = false;

    TuneItemInfo() : confPath(""), key(""), desc(""), defValue(0), min(0), max(0), step(0), precision(0), unit("") {}
    TuneItemInfo(QString confPath, QString key, QString desc, float defValue, float min, float max, float step, int precision)
        : confPath(confPath), key(key), desc(desc), defValue(defValue), min(min), max(max), step(step), precision(precision), unit("") {}
    TuneItemInfo(QString confPath, QString key, QString desc, float defValue, float min, float max, float step, int precision, QString unit)
        : confPath(confPath), key(key), desc(desc), defValue(defValue), min(min), max(max), step(step), precision(precision), unit(unit) {}

    TuneItemInfo &withButtons(const QString &left, const QString &right, bool raises) {
        leftText = left;
        rightText = right;
        leftRaises = raises;
        return *this;
    }

    TuneItemInfo &asSwitch() {
        isSwitch = true;
        return *this;
    }

    TuneItemInfo &named(const QString &n, const QString &up = "", const QString &down = "") {
        name = n;
        upText = up;
        downText = down;
        return *this;
    }

    TuneItemInfo &withLearning() {
        showsLearning = true;
        return *this;
    }

    QString toString(float value) const {
        return QString("%1%2").arg(value, 0, 'f', precision).arg(unit);
    }

    QString fullPath() const {
        return QString("%1/%2").arg(CONF_PATH, confPath);
    }
};

struct TorqueLearnState {
    bool known = false;
    int percent = 0;
    bool valid = false;
    float latAccelFactor = 0.f;
    float friction = 0.f;
};
TorqueLearnState readTorqueLearnState();

bool readCarTorqueDefaults(float *latAccelFactor, float *friction);

enum class CarLateralKind { Unknown, Torque, Other };
CarLateralKind readCarLateralKind();

bool readCarSteerRatio(float *steerRatio);

struct SteerRatioLearnState {
    bool known = false;
    float steerRatio = 0.f;
};
SteerRatioLearnState readSteerRatioLearnState();

QString ntuneMonoFamily();


class RangeBar : public QWidget {
public:
    explicit RangeBar(QWidget *parent = nullptr);
    void setValues(float min, float max, float def, float value);

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    float vmin = 0.f, vmax = 1.f, vdef = 0.f, value = 0.f;
};

class ProgressBar : public QWidget {
public:
    explicit ProgressBar(QWidget *parent = nullptr);
    void setPercent(int p);

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    int percent = 0;
};

class BigSwitch : public QWidget {
    Q_OBJECT
public:
    explicit BigSwitch(QWidget *parent = nullptr);
    void setOn(bool v);
    bool isOn() const { return on; }

signals:
    void toggled(bool on);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;

private:
    bool on = false;
};


class nTuneWidget : public QWidget {
    Q_OBJECT

public:
    explicit nTuneWidget(const TuneItemInfo &itemInfo, QWidget *parent = nullptr);
    const TuneItemInfo &info() const { return itemInfo; }
    void reload();

signals:
    void displayChanged(const QString &text, bool accent, bool changed);

private:
    TuneItemInfo itemInfo;
    float stepScale = 1.0f;

    QLabel *textValue = nullptr;
    QLabel *textUnit = nullptr;
    QLabel *textDefault = nullptr;
    QLabel *textLive = nullptr;
    RangeBar *rangeBar = nullptr;
    QPushButton *btnIncrease = nullptr;
    QPushButton *btnDecrease = nullptr;
    QList<QPushButton *> stepButtons;

    BigSwitch *liveSwitch = nullptr;
    QLabel *textSwitch = nullptr;
    QLabel *textProgress = nullptr;
    ProgressBar *progressBar = nullptr;
    QLabel *textUsing = nullptr;

    QTimer *learnTimer = nullptr;

    void setupUi();
    QWidget *buildNumberControls();
    QWidget *buildSwitchControls();
    void increase(float step);
    void reset();
    void update(QJsonObject json, float value);
    void showValue(float value);
    float defaultValue() const;
    void refreshLearning();
    QJsonObject load();
    void save(QJsonObject json);

protected:
    void showEvent(QShowEvent *event) override;
    void hideEvent(QHideEvent *event) override;
};
