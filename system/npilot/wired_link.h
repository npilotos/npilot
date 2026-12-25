#pragma once

#include <atomic>
#include <string>
#include <vector>

// Runs this program again as root for one step. Returns its exit status, an errno; a descriptor it hands over goes to fd.
int run_as_root(std::vector<std::string> args, int *fd = nullptr);
// The other end of that descriptor, in the program run as root. Returns an errno.
int hand_over(int fd);

// Both carry the traffic of a device on a USB cable until it is gone or stop is set, and return why it could not connect,
// or nothing.
std::string mac_link(const std::atomic<bool> &stop);
std::string iphone_link(const std::atomic<bool> &stop);

int make_tap(const std::string &address);  // as root
