#pragma once

#include <algorithm>
#include <functional>
#include <string>
#include <vector>

#include <QAbstractButton>
#include <QButtonGroup>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QPushButton>

#include "common/params.h"
#include "selfdrive/ui/qt/widgets/input.h"
#include "selfdrive/ui/qt/widgets/toggle.h"

class ElidedLabel : public QLabel {
  Q_OBJECT

public:
  explicit ElidedLabel(QWidget *parent = 0);
  explicit ElidedLabel(const QString &text, QWidget *parent = 0);

signals:
  void clicked();

protected:
  void paintEvent(QPaintEvent *event) override;
  void resizeEvent(QResizeEvent* event) override;
  void mouseReleaseEvent(QMouseEvent *event) override {
    if (rect().contains(event->pos())) {
      emit clicked();
    }
  }
  QString lastText_, elidedText_;
};


QString controlValueStyle();

class AbstractControl : public QFrame {
  Q_OBJECT

public:
  void setDescription(const QString &desc) {
    if (description) {
      description->setText(desc);
      description->setVisible(!desc.isEmpty());
    }
  }

  void setTitle(const QString &title) {
    title_label->setText(title);
  }

  void setValue(const QString &val) {
    value->setText(val);
  }

  void setBadge(const QString &text, const QString &color) {
    value->setText(text);
    QColor c(color);
    value->setAlignment(text.isEmpty() ? (Qt::AlignRight | Qt::AlignVCenter) : Qt::AlignCenter);
    value->setStyleSheet(text.isEmpty() ? controlValueStyle()
                         : QString("font-size: 40px; font-weight: 700; color: %1; padding: 14px 34px; border-radius: 36px; background-color: rgba(%2, %3, %4, 46);")
                               .arg(color).arg(c.red()).arg(c.green()).arg(c.blue()));
  }

  const QString getDescription() {
    return description->text();
  }

  QPushButton *addInfoButton();

  QLabel *icon_label;
  QPixmap icon_pixmap;

public slots:
  void showDescription() {
    description->setVisible(true);
  }

signals:
  void showDescriptionEvent();

protected:
  AbstractControl(const QString &title, const QString &desc = "", const QString &icon = "", QWidget *parent = nullptr);
  void showEvent(QShowEvent *e) override;

  QHBoxLayout *hlayout;
  QPushButton *title_label;

private:
  QVBoxLayout *text_layout;
  ElidedLabel *value;
  QLabel *description = nullptr;
};

// widget to display a value
class LabelControl : public AbstractControl {
  Q_OBJECT

public:
  LabelControl(const QString &title, const QString &text = "", const QString &desc = "", QWidget *parent = nullptr) : AbstractControl(title, desc, "", parent) {
    label.setText(text);
    label.setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    label.setStyleSheet(controlValueStyle());
    hlayout->addWidget(&label);
  }
  void setText(const QString &text) { label.setText(text); }

private:
  ElidedLabel label;
};

// widget for a button with a label
class ButtonControl : public AbstractControl {
  Q_OBJECT

public:
  ButtonControl(const QString &title, const QString &text, const QString &desc = "", QWidget *parent = nullptr);
  inline void setText(const QString &text) { btn.setText(text); }
  inline QString text() const { return btn.text(); }
  void makePrimary();

signals:
  void clicked();

public slots:
  void setEnabled(bool enabled) { btn.setEnabled(enabled); }

private:
  QPushButton btn;
};

class ToggleControl : public AbstractControl {
  Q_OBJECT

public:
  ToggleControl(const QString &title, const QString &desc = "", const QString &icon = "", const bool state = false, QWidget *parent = nullptr) : AbstractControl(title, desc, icon, parent) {
    toggle.setFixedSize(150, 100);
    if (state) {
      toggle.togglePosition();
    }
    hlayout->addWidget(&toggle);
    QObject::connect(&toggle, &Toggle::stateChanged, this, &ToggleControl::toggleFlipped);
  }

  void setEnabled(bool enabled) {
    toggle.setEnabled(enabled);
    toggle.update();
  }

signals:
  void toggleFlipped(bool state);

protected:
  Toggle toggle;
};

// widget to toggle params
class ParamControl : public ToggleControl {
  Q_OBJECT

public:
  ParamControl(const QString &param, const QString &title, const QString &desc, const QString &icon, QWidget *parent = nullptr);
  void setConfirmation(bool _confirm, bool _store_confirm) {
    confirm = _confirm;
    store_confirm = _store_confirm;
  }

  void setCheck(std::function<bool(bool)> fn) { check = fn; }

  void setActiveIcon(const QString &icon) {
    active_icon_pixmap = QPixmap(icon).scaledToWidth(80, Qt::SmoothTransformation);
  }

  void refresh() {
    bool state = params.getBool(key);
    if (state != toggle.on) {
      toggle.togglePosition();
      setIcon(state);
    }
  }

  void showEvent(QShowEvent *event) override {
    refresh();
  }

private:
  void toggleClicked(bool state);
  void setIcon(bool state) {
    if (state && !active_icon_pixmap.isNull()) {
      icon_label->setPixmap(active_icon_pixmap);
    } else if (!icon_pixmap.isNull()) {
      icon_label->setPixmap(icon_pixmap);
    }
  }

  std::string key;
  Params params;
  QPixmap active_icon_pixmap;
  bool confirm = false;
  bool store_confirm = false;
  std::function<bool(bool)> check;
};

class MultiButtonControl : public AbstractControl {
  Q_OBJECT
public:
  MultiButtonControl(const QString &title, const QString &desc, const QString &icon,
                     const std::vector<QString> &button_texts, const int minimum_button_width = 225) : AbstractControl(title, desc, icon) {
    const QString style = R"(
      QPushButton {
        border-radius: 18px;
        font-size: 44px;
        font-weight: 600;
        height: 88px;
        padding: 0 30px;
        color: #9aa4b0;
        background-color: transparent;
      }
      QPushButton:pressed {
        background-color: #3a4149;
      }
      QPushButton:checked:enabled {
        background-color: #f4c21b;
        color: #22272d;
      }
      QPushButton:checked:disabled {
        background-color: #99f4c21b;
      }
      QPushButton:disabled {
        color: #4a525c;
      }
    )";
    QFrame *segment = new QFrame(this);
    segment->setObjectName("segment");
    segment->setStyleSheet("#segment { background-color: #262b31; border-radius: 22px; }");
    QHBoxLayout *segment_layout = new QHBoxLayout(segment);
    segment_layout->setContentsMargins(6, 6, 6, 6);
    segment_layout->setSpacing(6);
    button_group = new QButtonGroup(this);
    button_group->setExclusive(true);
    for (int i = 0; i < button_texts.size(); i++) {
      QPushButton *button = new QPushButton(button_texts[i], this);
      button->setCheckable(true);
      button->setChecked(i == 0);
      button->setStyleSheet(style);
      button->setMinimumWidth(std::min(minimum_button_width, 160));
      segment_layout->addWidget(button);
      button_group->addButton(button, i);
    }
    hlayout->addWidget(segment, 0, Qt::AlignVCenter);
    QObject::connect(button_group, QOverload<int>::of(&QButtonGroup::buttonClicked), this, &MultiButtonControl::buttonClicked);
  }

  void setEnabled(bool enable) {
    for (auto btn : button_group->buttons()) {
      btn->setEnabled(enable);
    }
  }

  void setCheckedButton(int id) {
    button_group->button(id)->setChecked(true);
  }

signals:
  void buttonClicked(int id);

protected:
  QButtonGroup *button_group;
};

class ButtonParamControl : public MultiButtonControl {
  Q_OBJECT
public:
  ButtonParamControl(const QString &param, const QString &title, const QString &desc, const QString &icon,
                     const std::vector<QString> &button_texts, const int minimum_button_width = 225) : MultiButtonControl(title, desc, icon,
                                                                                                                          button_texts, minimum_button_width) {
    key = param.toStdString();
    refresh();

    QObject::connect(this, QOverload<int>::of(&MultiButtonControl::buttonClicked), [=](int id) {
      params.put(key, std::to_string(id));
    });
  }

  void refresh() {
    // npilot: an unset param shows its default (params_keys.h), not the first button; a value without a button checks none
    std::string value = params.get(key);
    if (value.empty()) value = params.getKeyDefaultValue(key).value_or("");
    QAbstractButton *button = value.empty() ? nullptr : button_group->button(atoi(value.c_str()));
    if (button) {
      button->setChecked(true);
    } else {
      button_group->setExclusive(false);
      for (auto btn : button_group->buttons()) btn->setChecked(false);
      button_group->setExclusive(true);
    }
  }

  void showEvent(QShowEvent *event) override {
    refresh();
  }

private:
  std::string key;
  Params params;
};

class ListWidget : public QWidget {
  Q_OBJECT
 public:
  explicit ListWidget(QWidget *parent = 0) : QWidget(parent), outer_layout(this) {
    outer_layout.setMargin(0);
    outer_layout.setSpacing(0);
    outer_layout.addLayout(&inner_layout);
    inner_layout.setMargin(0);
    inner_layout.setSpacing(0);
    outer_layout.addStretch(1);
  }
  inline void addItem(QWidget *w) { inner_layout.addWidget(w); }
  inline void addItem(QLayout *layout) { inner_layout.addLayout(layout); }
  inline void setSpacing(int spacing) { inner_layout.setSpacing(spacing); }
  // npilot: a group title in the list, no separator line under it
  inline QLabel *addHeader(const QString &text) {
    QLabel *header = new QLabel(text, this);
    header->setProperty("listHeader", true);
    header->setStyleSheet("font-size: 37px; font-weight: 700; color: #f4c21b; padding: 34px 0px 8px 0px;");
    inner_layout.addWidget(header);
    return header;
  }

private:
  void paintEvent(QPaintEvent *) override {
    QPainter p(this);
    p.setPen(QColor(0x3a, 0x41, 0x49));
    for (int i = 0; i < inner_layout.count() - 1; ++i) {
      QWidget *widget = inner_layout.itemAt(i)->widget();
      if (widget != nullptr && widget->property("listHeader").toBool()) continue;  // no line under a group title
      if (widget == nullptr || widget->isVisible()) {
        QRect r = inner_layout.itemAt(i)->geometry();
        int bottom = r.bottom() + inner_layout.spacing() / 2;
        p.drawLine(r.left() + 40, bottom, r.right() - 40, bottom);
      }
    }
  }
  QVBoxLayout outer_layout;
  QVBoxLayout inner_layout;
};

// convenience class for wrapping layouts
class LayoutWidget : public QWidget {
  Q_OBJECT

public:
  LayoutWidget(QLayout *l, QWidget *parent = nullptr) : QWidget(parent) {
    setLayout(l);
  }
};

#include <QWidget>
#include <QtWidgets>
#include <QtNetwork>

class NetworkImageWidget : public QWidget
{
    Q_OBJECT

public:
    explicit NetworkImageWidget(QWidget *parent = nullptr);

public slots:
    void requestImage(const QString &imageUrl);

private slots:
    void onImageDownloaded(QNetworkReply *reply);

private:
    QVBoxLayout *layout;
    QLabel *imageLabel;
    QNetworkAccessManager *networkManager;
    QString lastUrl;
};
