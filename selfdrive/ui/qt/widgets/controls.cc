#include "selfdrive/ui/qt/widgets/controls.h"

#include <QPainter>
#include <QFontDatabase>
#include <QStyleOption>

QString controlValueStyle() {
  static QString style;
  if (style.isEmpty()) {
    QString family = "monospace";
    for (const auto &f : QFontDatabase().families()) {
      if (f.startsWith("JetBrains Mono")) { family = f; break; }
    }
    style = QString("font-family: '%1'; font-size: 46px; color: #cdd3da;").arg(family);
  }
  return style;
}

AbstractControl::AbstractControl(const QString &title, const QString &desc, const QString &icon, QWidget *parent) : QFrame(parent) {
  QVBoxLayout *main_layout = new QVBoxLayout(this);
  main_layout->setContentsMargins(0, 26, 0, 26);

  hlayout = new QHBoxLayout;
  hlayout->setMargin(0);
  hlayout->setSpacing(30);

  icon_label = new QLabel(this);
  icon_label->setVisible(false);

  text_layout = new QVBoxLayout();
  text_layout->setSpacing(8);
  title_label = new QPushButton(title);
  title_label->setStyleSheet("font-size: 50px; font-weight: 600; text-align: left; border: none; padding: 0;");
  text_layout->addWidget(title_label);

  description = new QLabel(desc);
  description->setStyleSheet("font-size: 41px; color: #9aa4b0;");
  description->setWordWrap(true);
  description->setVisible(!desc.isEmpty());
  text_layout->addWidget(description);
  hlayout->addLayout(text_layout, 1);

  // value next to control button
  value = new ElidedLabel();
  value->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
  value->setStyleSheet(controlValueStyle());
  hlayout->addWidget(value, 0, Qt::AlignVCenter);

  main_layout->addLayout(hlayout);

  connect(title_label, &QPushButton::clicked, this, &AbstractControl::showDescriptionEvent);
}

QPushButton *AbstractControl::addInfoButton() {
  QPushButton *info = new QPushButton("i", this);
  info->setFixedSize(66, 66);
  info->setStyleSheet(R"(
    QPushButton { padding: 0; font-size: 38px; font-weight: 700; color: #cdd3da; background-color: transparent;
                  border: 3px solid #6f7883; border-radius: 33px; }
    QPushButton:pressed { background-color: #3a4149; }
  )");
  QHBoxLayout *title_row = new QHBoxLayout();
  title_row->setSpacing(22);
  text_layout->removeWidget(title_label);
  title_row->addWidget(title_label);
  title_row->addWidget(info, 0, Qt::AlignVCenter);
  title_row->addStretch(1);
  text_layout->insertLayout(0, title_row);
  return info;
}

void AbstractControl::showEvent(QShowEvent *e) {
  QFrame::showEvent(e);
  emit showDescriptionEvent();
}

// controls

ButtonControl::ButtonControl(const QString &title, const QString &text, const QString &desc, QWidget *parent) : AbstractControl(title, desc, "", parent) {
  btn.setText(text);
  btn.setStyleSheet(R"(
    QPushButton {
      padding: 0;
      border-radius: 22px;
      padding: 0 34px;
      font-size: 44px;
      font-weight: 600;
      color: #eef1f4;
      background-color: #2f353c;
    }
    QPushButton:pressed {
      background-color: #3a4149;
    }
    QPushButton:disabled {
      color: #33E4E4E4;
    }
  )");
  btn.setFixedHeight(108);
  btn.setMinimumWidth(200);
  QObject::connect(&btn, &QPushButton::clicked, this, &ButtonControl::clicked);
  hlayout->addWidget(&btn);
}

void ButtonControl::makePrimary() {
  btn.setStyleSheet(R"(
    QPushButton { border-radius: 22px; padding: 0 34px; font-size: 44px; font-weight: 600; color: #f4c21b;
                  background-color: #2f353c; border: 2px solid rgba(244, 194, 27, 0.45); }
    QPushButton:pressed { background-color: #3a4149; }
    QPushButton:disabled { color: #6f7883; border-color: #3a4149; }
  )");
}

// ElidedLabel

ElidedLabel::ElidedLabel(QWidget *parent) : ElidedLabel({}, parent) {}

ElidedLabel::ElidedLabel(const QString &text, QWidget *parent) : QLabel(text.trimmed(), parent) {
  setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Preferred);
  setMinimumWidth(1);
}

void ElidedLabel::resizeEvent(QResizeEvent* event) {
  QLabel::resizeEvent(event);
  lastText_ = elidedText_ = "";
}

void ElidedLabel::paintEvent(QPaintEvent *event) {
  const QString curText = text();
  if (curText != lastText_) {
    elidedText_ = fontMetrics().elidedText(curText, Qt::ElideRight, contentsRect().width());
    lastText_ = curText;
  }

  QPainter painter(this);
  drawFrame(&painter);
  QStyleOption opt;
  opt.initFrom(this);
  style()->drawItemText(&painter, contentsRect(), alignment(), opt.palette, isEnabled(), elidedText_, foregroundRole());
}

// ParamControl

ParamControl::ParamControl(const QString &param, const QString &title, const QString &desc, const QString &icon, QWidget *parent)
    : ToggleControl(title, desc, icon, false, parent) {
  key = param.toStdString();
  QObject::connect(this, &ParamControl::toggleFlipped, this, &ParamControl::toggleClicked);
}

void ParamControl::toggleClicked(bool state) {
  auto do_confirm = [this]() {
    QString content("<body><h2 style=\"text-align: center;\">" + title_label->text() + "</h2><br>"
                    "<p style=\"text-align: center; margin: 0 128px; font-size: 50px;\">" + getDescription() + "</p></body>");
    return ConfirmationDialog(content, tr("Enable"), tr("Cancel"), true, this).exec();
  };

  bool confirmed = store_confirm && params.getBool(key + "Confirmed");
  if ((!confirm || confirmed || !state || do_confirm()) && (!check || check(state))) {
    if (store_confirm && state) params.putBool(key + "Confirmed", true);
    params.putBool(key, state);
    setIcon(state);
  } else {
    toggle.togglePosition();
  }
}

NetworkImageWidget::NetworkImageWidget(QWidget *parent)
    : QWidget(parent)
{
    layout = new QVBoxLayout(this);
    imageLabel = new QLabel(this);
    networkManager = new QNetworkAccessManager(this);
    connect(networkManager, &QNetworkAccessManager::finished, this, &NetworkImageWidget::onImageDownloaded);

    layout->addWidget(imageLabel);
}

void NetworkImageWidget::requestImage(const QString &imageUrl)
{
    if(imageUrl == lastUrl) return;
    lastUrl = imageUrl;
    QNetworkRequest request(imageUrl);
    networkManager->get(request);
}

void NetworkImageWidget::onImageDownloaded(QNetworkReply *reply)
{
    if (reply->error() == QNetworkReply::NoError) {
        QByteArray imageData = reply->readAll();
        QImage image = QImage::fromData(imageData);
        if (!image.isNull()) {
            QPixmap pixmap = QPixmap::fromImage(image);
            imageLabel->setPixmap(pixmap.scaledToWidth(200, Qt::SmoothTransformation));
        }
    }

    reply->deleteLater();
}
