#pragma once

#include <QWidget>
#include <QFrame>
#include <QLabel>
#include <QStackedWidget>
#include <QVBoxLayout>
#include <QMouseEvent>
#include <QListView>
#include <QScrollArea>
#include "ntunewidget.h"

class nTuneMainWidget : public QWidget {
    Q_OBJECT
public:
    explicit nTuneMainWidget(QWidget *parent = nullptr);

protected:
    void showEvent(QShowEvent *event) override;

private:
    CarLateralKind steeringKind = CarLateralKind::Unknown;
    QList<TuneItemInfo> steeringItems(CarLateralKind kind);
    QList<QString> mainTitles;
    QList<QList<TuneItemInfo>> mainItems;
    QListView* listView;
    QStackedWidget *stackedWidget;
};

class TuneChip : public QFrame {
    Q_OBJECT
public:
    explicit TuneChip(const TuneItemInfo &item, QWidget *parent = nullptr);
    void setSelected(bool selected);
    void setValue(const QString &text, bool accent, bool changed);

signals:
    void clicked();

protected:
    void mouseReleaseEvent(QMouseEvent *event) override;
    void resizeEvent(QResizeEvent *event) override;

private:
    QLabel *value;
    QLabel *dot;
};

class nTunePannel : public QWidget
{
    Q_OBJECT
public:
    explicit nTunePannel(QList<TuneItemInfo>& items, QWidget *parent = nullptr);

private:
    QList<TuneChip *> chips;
    QScrollArea *chipScroll;
    QStackedWidget *stackedWidget;
    QPoint startPos;
    void select(int index);

protected:
    void showEvent(QShowEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override {
        startPos = event->pos();
    }

    void mouseReleaseEvent(QMouseEvent *event) override {
        const int SWIPE_THRESHOLD = 50;
        int distance = event->pos().x() - startPos.x();

        if (abs(distance) > SWIPE_THRESHOLD) {
            int index = stackedWidget->currentIndex() + (distance > 0 ? -1 : 1);
            if (index >= 0 && index < stackedWidget->count()) {
                select(index);
            }
        }
    }
};
