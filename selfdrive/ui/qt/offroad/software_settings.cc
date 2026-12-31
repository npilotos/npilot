#include "selfdrive/ui/qt/offroad/settings.h"

#include <cassert>
#include <cmath>
#include <string>

#include <QDebug>
#include <QFileInfo>
#include <QLabel>

#include "common/params.h"
#include "common/util.h"
#include "selfdrive/ui/ui.h"
#include "selfdrive/ui/qt/util.h"
#include "selfdrive/ui/qt/widgets/controls.h"
#include "selfdrive/ui/qt/widgets/input.h"
#include "system/hardware/hw.h"


void SoftwarePanel::checkForUpdates() {
  std::system("pkill -SIGUSR1 -f system.updated.updated");
}

SoftwarePanel::SoftwarePanel(QWidget* parent) : ListWidget(parent) {
  onroadLbl = new QLabel(tr("Updates are only available while openpilot is not engaged."));
  onroadLbl->setStyleSheet("font-size: 50px; font-weight: 400; text-align: left; padding-top: 30px; padding-bottom: 30px;");
  addItem(onroadLbl);

  // current version
  versionLbl = new LabelControl(tr("Current Version"), "");
  addItem(versionLbl);

  // npilot: CHECK, then UPDATE once there is one: updated (UserRequest.INSTALL, SIGUSR2) downloads it and reboots into it.
  // While engaged it asks first, then an onroad cycle disengages and starts updated.
  // UpdaterInstallRequested keeps the request while updated isn't running.
  updateBtn = new ButtonControl(tr("Update"), tr("CHECK"));
  updateBtn->makePrimary();
  connect(updateBtn, &ButtonControl::clicked, [=]() {
    const bool update = updateBtn->text() == tr("UPDATE");
    if (uiState()->engaged() &&
        !ConfirmationDialog::confirm(tr("openpilot will disengage and restart. Update now?"), tr("Update"), this)) {
      return;
    }
    updateBtn->setEnabled(false);
    const bool failed = std::atoi(params.get("UpdateFailedCount").c_str()) > 0;
    if (update && is_onroad && params.getBool("UpdateAvailable") && (failed || !params.getBool("UpdaterFetchAvailable"))) {
      params.putBool("DoReboot", true);
      return;
    }
    updateBtn->setValue(tr("starting..."));
    if (!update) {
      checkForUpdates();
      return;
    }
    params.putBool("UpdaterInstallRequested", true);
    if (uiState()->engaged()) {
      params.putBool("OnroadCycleRequested", true);
    } else {
      std::system("pkill -SIGUSR2 -f system.updated.updated");
    }
  });
  addItem(updateBtn);

  // branch selecting
  targetBranchBtn = new ButtonControl(tr("Target Branch"), tr("SELECT"));
  connect(targetBranchBtn, &ButtonControl::clicked, [=]() {
    auto current = params.get("GitBranch");
    QStringList branches = QString::fromStdString(params.get("UpdaterAvailableBranches")).split(",");
    for (QString b : {current.c_str(), "devel-staging", "devel", "nightly", "nightly-dev", "master"}) {
      auto i = branches.indexOf(b);
      if (i >= 0) {
        branches.removeAt(i);
        branches.insert(0, b);
      }
    }

    QString cur = QString::fromStdString(params.get("UpdaterTargetBranch"));
    QString selection = MultiOptionDialog::getSelection(tr("Select a branch"), branches, cur, this);
    if (!selection.isEmpty()) {
      params.put("UpdaterTargetBranch", selection.toStdString());
      targetBranchBtn->setValue(QString::fromStdString(params.get("UpdaterTargetBranch")));
      checkForUpdates();
    }
  });
  if (!params.getBool("IsTestedBranch")) {
    addItem(targetBranchBtn);
  }
  targetBranchBtn->setDescription(tr("Changing it downloads that branch and installs it on reboot."));

  // uninstall button
  if (QFileInfo::exists("/etc/npilot-rootfs-version")) {
    auto deleteBtn = new ButtonControl(tr("Delete openpilot"), tr("DELETE"), tr("Opens the install screen, for example to change the repository."));
    connect(deleteBtn, &ButtonControl::clicked, [=]() {
      if (uiState()->engaged()) {
        ConfirmationDialog::alert(tr("Disengage to Delete openpilot"), this);
        return;
      }
      const QString text = QString("<p style='font-size: 64px; font-weight: 700;'>%1</p><p><b>%2</b>: %3</p><p><b>%4</b>: %5</p><p>%6</p>").arg(
        tr("Delete openpilot?"),
        tr("Deleted"),
        tr("The openpilot program (/data/openpilot), all settings (options, selected car, language, nTune), learned values (camera calibration, steering torque, steering lag, vehicle parameters), and the GitHub login"),
        tr("Kept"),
        tr("Drive logs and videos"),
        tr("The device reboots after deleting and opens the install screen. Enter the repository there to install again."));
      ConfirmationDialog d(text, tr("Delete"), tr("Cancel"), true, this);
      if (d.exec() && !uiState()->engaged()) {
        params.putBool("DoUninstall", true);
      }
    });
    addItem(deleteBtn);
  } else {
    auto uninstallBtn = new ButtonControl(tr("Uninstall %1").arg(getBrand()), tr("UNINSTALL"));
    connect(uninstallBtn, &ButtonControl::clicked, [&]() {
      if (ConfirmationDialog::confirm(tr("Are you sure you want to uninstall?"), tr("Uninstall"), this)) {
        params.putBool("DoUninstall", true);
      }
    });
    addItem(uninstallBtn);
  }

  fs_watch = new ParamWatcher(this);
  QObject::connect(fs_watch, &ParamWatcher::paramChanged, [=](const QString &param_name, const QString &param_value) {
    updateLabels();
  });

  connect(uiState(), &UIState::offroadTransition, [=](bool offroad) {
    is_onroad = !offroad;
    updateLabels();
  });
  connect(uiState(), &UIState::engagedChanged, [=](bool en) {
    engaged = en;
    updateLabels();
  });

  updateLabels();
}

void SoftwarePanel::showEvent(QShowEvent *event) {
  updateLabels();
}

void SoftwarePanel::updateLabels() {
  // add these back in case the files got removed
  fs_watch->addParam("LastUpdateTime");
  fs_watch->addParam("UpdateFailedCount");
  fs_watch->addParam("UpdaterState");
  fs_watch->addParam("UpdateAvailable");

  if (!isVisible()) {
    return;
  }

  // check, download and install
  QString updater_state = QString::fromStdString(params.get("UpdaterState"));
  bool failed = std::atoi(params.get("UpdateFailedCount").c_str()) > 0;
  const bool ready = params.getBool("UpdateAvailable");  // downloaded, installs on reboot

  // npilot: updater runs offroad, and onroad while not engaged (process_config not_engaged)
  const bool onroad_engaged = is_onroad && engaged;
  const bool blocked = onroad_engaged && !ready && (failed || !params.getBool("UpdaterFetchAvailable"));
  onroadLbl->setVisible(blocked);
  updateBtn->setVisible(!blocked);
  if (updater_state != "idle") {
    updateBtn->setEnabled(false);
    updateBtn->setDescription(updater_state);
    updateBtn->setBadge("", "");
  } else {
    if (ready && is_onroad) {
      updateBtn->setText(tr("UPDATE"));
      updateBtn->setDescription(QString::fromStdString(params.get("UpdaterNewDescription")));
      updateBtn->setBadge(tr("Ready"), "#f4c21b");
    } else if (failed) {
      updateBtn->setText(tr("CHECK"));
      updateBtn->setDescription(tr("failed to check for update"));
      updateBtn->setBadge(tr("Failed"), "#ff7b7f");
    } else if (ready) {
      updateBtn->setText(tr("UPDATE"));
      updateBtn->setDescription(QString::fromStdString(params.get("UpdaterNewDescription")));
      updateBtn->setBadge(tr("New"), "#f4c21b");
    } else if (params.getBool("UpdaterFetchAvailable")) {
      updateBtn->setText(tr("UPDATE"));
      updateBtn->setDescription(tr("update available"));
      updateBtn->setBadge(tr("New"), "#f4c21b");
    } else {
      QString lastUpdate = tr("never");
      auto tm = params.get("LastUpdateTime");
      if (!tm.empty()) {
        lastUpdate = timeAgo(QDateTime::fromString(QString::fromStdString(tm + "Z"), Qt::ISODate));
      }
      updateBtn->setText(tr("CHECK"));
      updateBtn->setDescription(tr("Last checked %1").arg(lastUpdate));
      updateBtn->setBadge(tr("Up to date"), "#4fbf6c");
    }
    updateBtn->setEnabled(true);
  }
  const QString target_branch = QString::fromStdString(params.get("UpdaterTargetBranch"));
  targetBranchBtn->setText(target_branch.isEmpty() ? tr("SELECT") : target_branch);
  targetBranchBtn->setEnabled(!onroad_engaged);

  const QStringList parts = QString::fromStdString(params.get("UpdaterCurrentDescription")).split(" / ");
  if (parts.size() >= 4) {
    versionLbl->setText(parts[2]);
    versionLbl->setDescription(QString("openpilot %1 · %2").arg(parts[0], parts[3]));
  } else {
    versionLbl->setText(parts.join(" / "));
    versionLbl->setDescription("");
  }

  update();
}
