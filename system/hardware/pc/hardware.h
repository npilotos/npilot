#pragma once

#include <string>

#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
#include <cstring>

#include "system/hardware/base.h"

class HardwarePC : public HardwareNone {
public:
  static std::string get_os_version() { return "openpilot for PC"; }
  static std::string get_name() { return "pc"; }
  static cereal::InitData::DeviceType get_device_type() { return cereal::InitData::DeviceType::PC; }
  static bool PC() { return true; }
  static bool TICI() { return util::getenv("TICI", 0) == 1; }
  static bool AGNOS() { return util::getenv("TICI", 0) == 1; }

  // nPilotOS: reboot and power off go to Android, as system/hardware/s20/hardware.py does:
  // the rootfs's npilot user has passwordless sudo and Android's root is /proc/1/root.
  // /system/bin/reboot sets sys.powerctl and init shuts Android down in order.
  // Elsewhere (a plain PC) these stay no-ops.
  static void reboot() { android_reboot(false); }
  static void poweroff() { android_reboot(true); }

  // nPilotOS: the Android HOME app shows the UI, so display power goes to the display
  // bridge (/usr/local/bin/npilot-display), which blacks the app's screen out.
  // Elsewhere nothing listens on the socket and this does nothing.
  static void set_display_power(bool on) {
    int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return;
    sockaddr_un addr = {};
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, "/tmp/npilot-display/control.sock", sizeof(addr.sun_path) - 1);
    const uint32_t msg[2] = {1, on ? 1u : 0u};  // display power, on
    sendto(fd, msg, sizeof(msg), 0, (sockaddr *)&addr, sizeof(addr));
    close(fd);
  }

private:
  static void android_reboot(bool poweroff) {
    struct stat st;
    if (stat("/etc/npilot-rootfs-version", &st) != 0) return;
    if (fork() == 0) {
      if (poweroff) {
        execlp("sudo", "sudo", "-n", "chroot", "/proc/1/root", "/system/bin/reboot", "-p", (char *)nullptr);
      } else {
        execlp("sudo", "sudo", "-n", "chroot", "/proc/1/root", "/system/bin/reboot", (char *)nullptr);
      }
      _exit(1);
    }
  }
};
