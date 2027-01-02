// Address for an inference device on a direct Ethernet or USB cable.
//
// A Mac, an iPhone or a Jetson hands out no address by default, and neither does Android. When nothing gives this device
// an address on the cable, it takes 192.168.60.1 and gives 192.168.60.2 to the other end over DHCP. The default route in a
// table of its own is what selfdrive/modeld/remote_model.py looks for with the address "auto".
//
// Over USB a Jetson does give an address, which Android takes. When no gateway comes with it, the other end is looked for.
//
// A Mac, an iPhone and an Android phone on a USB cable need their traffic carried, each in a thread that lasts as long as the
// device is there.
// Otherwise there is one thread, which sleeps until the kernel tells of a change. It runs as the npilot user; the steps that
// need root run in a short child.

#include <arpa/inet.h>
#include <dirent.h>
#include <ifaddrs.h>
#include <linux/filter.h>
#include <linux/netlink.h>
#include <linux/rtnetlink.h>
#include <net/if.h>
#include <poll.h>
#include <pthread.h>
#include <spawn.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <functional>
#include <limits>
#include <optional>
#include <thread>
#include <utility>

#include "common/params.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"
#include "system/npilot/wired_link.h"

extern char **environ;

namespace {

const std::string NET = "/sys/class/net/";
const in_addr_t OWN = inet_addr("192.168.60.1"), PEER = inet_addr("192.168.60.2"), MASK = inet_addr("255.255.255.0");
constexpr int PREFIX = 24;
constexpr uint32_t TABLE = 2012;
constexpr double GRACE = 10.0;  // for a DHCP server on the other end, e.g. a router or internet sharing, to answer first
constexpr uint32_t LEASE_TIME = 3600;
constexpr double GATEWAY_WAIT = 2.0;  // Android sets the address first, the gateway that came with it later
constexpr double SEARCH_INTERVAL = 5.0;
constexpr double RETRY = 1.0;
constexpr uint16_t DISCARD_PORT = 9;
constexpr double NEVER = std::numeric_limits<double>::infinity();

constexpr uint8_t DISCOVER = 1, OFFER = 2, REQUEST = 3, ACK = 5, NAK = 6;
constexpr uint8_t MAGIC[] = {0x63, 0x82, 0x53, 0x63};
constexpr int OPTIONS = 240, SMALLEST = 300;  // bytes into a BOOTP packet, bytes in one

using Mac = std::array<uint8_t, 6>;

ExitHandler do_exit;

double now() { return nanos_since_boot() * 1e-9; }

std::string text(in_addr_t address) {
  char out[INET_ADDRSTRLEN];
  return inet_ntop(AF_INET, &address, out, sizeof(out));
}

// *** kernel's tables ***

struct Message {
  alignas(nlmsghdr) uint8_t data[256] = {};

  template <typename T>
  Message(uint16_t type, uint16_t flags, const T &body) {
    header()->nlmsg_type = type;
    header()->nlmsg_flags = NLM_F_REQUEST | flags;
    header()->nlmsg_len = NLMSG_LENGTH(sizeof(T));
    memcpy(NLMSG_DATA(header()), &body, sizeof(T));
  }
  nlmsghdr *header() { return (nlmsghdr *)data; }
  Message &add(uint16_t type, uint32_t value) {
    rtattr *attribute = (rtattr *)(data + NLMSG_ALIGN(header()->nlmsg_len));
    attribute->rta_type = type;
    attribute->rta_len = RTA_LENGTH(sizeof(value));
    memcpy(RTA_DATA(attribute), &value, sizeof(value));
    header()->nlmsg_len = NLMSG_ALIGN(header()->nlmsg_len) + attribute->rta_len;
    return *this;
  }
};

// sends one message and hands each answer over; returns an errno
int netlink(nlmsghdr *message, const std::function<void(const nlmsghdr *)> &each = nullptr) {
  unique_fd sock(socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC, NETLINK_ROUTE));
  const timeval timeout = {.tv_sec = 2, .tv_usec = 0};
  setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  if (send(sock, message, message->nlmsg_len, 0) < 0) return errno;

  std::vector<uint8_t> buffer(65536);
  while (true) {
    const ssize_t n = recv(sock, buffer.data(), buffer.size(), 0);
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) return errno;
    unsigned int left = n;
    for (nlmsghdr *h = (nlmsghdr *)buffer.data(); NLMSG_OK(h, left); h = NLMSG_NEXT(h, left)) {
      if (h->nlmsg_type == NLMSG_DONE) return 0;
      if (h->nlmsg_type == NLMSG_ERROR) return -((const nlmsgerr *)NLMSG_DATA(h))->error;
      if (each) each(h);
    }
  }
}

template <typename T>
std::vector<const rtattr *> attributes(const nlmsghdr *h, int last) {
  std::vector<const rtattr *> out(last + 1);
  int left = h->nlmsg_len - NLMSG_LENGTH(sizeof(T));
  for (const rtattr *a = (const rtattr *)((const uint8_t *)NLMSG_DATA(h) + NLMSG_ALIGN(sizeof(T))); RTA_OK(a, left); a = RTA_NEXT(a, left)) {
    if (a->rta_type <= last) out[a->rta_type] = a;
  }
  return out;
}

uint32_t number(const rtattr *a) {
  uint32_t v = 0;
  if (a != nullptr && RTA_PAYLOAD(a) >= sizeof(v)) memcpy(&v, RTA_DATA(a), sizeof(v));
  return v;
}

struct Route {
  uint32_t table;
  int index;
  bool standard, gateway;  // standard is the default route
  const nlmsghdr *message;
};

void routes(const std::function<void(const Route &)> &each) {
  netlink(Message(RTM_GETROUTE, NLM_F_DUMP, rtmsg{.rtm_family = AF_INET}).header(), [&](const nlmsghdr *h) {
    if (h->nlmsg_type != RTM_NEWROUTE) return;
    const rtmsg *r = (const rtmsg *)NLMSG_DATA(h);
    const auto a = attributes<rtmsg>(h, RTA_TABLE);
    each({a[RTA_TABLE] ? number(a[RTA_TABLE]) : r->rtm_table, (int)number(a[RTA_OIF]), r->rtm_dst_len == 0, a[RTA_GATEWAY] != nullptr, h});
  });
}

// whether the interface has a default route from Android, and whether it has the one from here
std::pair<bool, bool> default_routes(int index) {
  std::pair<bool, bool> out = {false, false};
  routes([&](const Route &r) {
    if (r.standard && r.gateway && r.index == index) (r.table != TABLE ? out.first : out.second) = true;
  });
  return out;
}

// this device's address on the interface, other than the one it takes by itself, and whether it has that one
std::pair<in_addr_t, bool> addresses(const std::string &name) {
  std::pair<in_addr_t, bool> out = {0, false};
  ifaddrs *list = nullptr;
  if (getifaddrs(&list) != 0) return out;
  for (const ifaddrs *a = list; a != nullptr; a = a->ifa_next) {
    if (a->ifa_addr == nullptr || a->ifa_addr->sa_family != AF_INET || name != a->ifa_name) continue;
    const in_addr_t address = ((const sockaddr_in *)a->ifa_addr)->sin_addr.s_addr;
    if (address == OWN) out.second = true;
    else if (out.first == 0) out.first = address;
  }
  freeifaddrs(list);
  return out;
}

// the first Ethernet or USB interface with a cable in it
std::pair<std::string, int> wired_interface() {
  std::pair<std::string, int> out = {"", 0};
  DIR *directory = opendir(NET.c_str());
  if (directory == nullptr) return out;
  while (const dirent *entry = readdir(directory)) {
    const std::string name = entry->d_name;
    if ((name.rfind("eth", 0) != 0 && name.rfind("usb", 0) != 0) || name.size() < 4) continue;
    if (!std::all_of(name.begin() + 3, name.end(), ::isdigit) || (!out.first.empty() && out.first < name)) continue;
    // carrier cannot be read while the interface is down
    if (util::strip(util::read_file(NET + name + "/carrier")) != "1") continue;
    if (const int index = if_nametoindex(name.c_str()); index != 0) out = {name, index};
  }
  closedir(directory);
  return out;
}

// *** as root ***

int route(int index, in_addr_t own, in_addr_t peer) {
  rtmsg r = {.rtm_family = AF_INET, .rtm_dst_len = PREFIX, .rtm_protocol = RTPROT_BOOT, .rtm_scope = RT_SCOPE_LINK, .rtm_type = RTN_UNICAST};
  Message link(RTM_NEWROUTE, NLM_F_ACK | NLM_F_CREATE | NLM_F_REPLACE, r);
  link.add(RTA_TABLE, TABLE).add(RTA_DST, own & MASK).add(RTA_OIF, index).add(RTA_PREFSRC, own);
  if (int err = netlink(link.header()); err != 0) return err;

  r.rtm_dst_len = 0;
  r.rtm_scope = RT_SCOPE_UNIVERSE;
  Message standard(RTM_NEWROUTE, NLM_F_ACK | NLM_F_CREATE | NLM_F_REPLACE, r);
  standard.add(RTA_TABLE, TABLE).add(RTA_GATEWAY, peer).add(RTA_OIF, index).add(RTA_PREFSRC, own);
  return netlink(standard.header());
}

int own_address(uint16_t type, uint16_t flags, int index) {
  const ifaddrmsg a = {.ifa_family = AF_INET, .ifa_prefixlen = PREFIX, .ifa_index = (uint32_t)index};
  return netlink(Message(type, NLM_F_ACK | flags, a).add(IFA_LOCAL, OWN).add(IFA_ADDRESS, OWN).header());
}

int claim(const std::string &name) {
  const int index = if_nametoindex(name.c_str());
  if (index == 0) return errno;
  if (int err = own_address(RTM_NEWADDR, NLM_F_CREATE | NLM_F_REPLACE, index); err != 0) return err;
  return route(index, OWN, PEER);
}

int release() {
  ifaddrs *list = nullptr;
  if (getifaddrs(&list) == 0) {
    for (const ifaddrs *a = list; a != nullptr; a = a->ifa_next) {
      if (a->ifa_addr == nullptr || a->ifa_addr->sa_family != AF_INET) continue;
      if (((const sockaddr_in *)a->ifa_addr)->sin_addr.s_addr == OWN) own_address(RTM_DELADDR, 0, if_nametoindex(a->ifa_name));
    }
    freeifaddrs(list);
  }

  std::vector<std::vector<uint8_t>> old;
  routes([&](const Route &r) {
    if (r.table == TABLE) old.emplace_back((const uint8_t *)r.message, (const uint8_t *)r.message + r.message->nlmsg_len);
  });
  for (auto &message : old) {
    nlmsghdr *h = (nlmsghdr *)message.data();
    h->nlmsg_type = RTM_DELROUTE;
    h->nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
    netlink(h);
  }
  return 0;
}

int serve_addresses(const std::string &name) {
  const int sock = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  const int on = 1;
  sockaddr_in address = {.sin_family = AF_INET, .sin_port = htons(67)};
  if (setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on)) != 0 || setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &on, sizeof(on)) != 0 ||
      setsockopt(sock, SOL_SOCKET, SO_BINDTODEVICE, name.c_str(), name.size() + 1) != 0 || bind(sock, (sockaddr *)&address, sizeof(address)) != 0) {
    return errno;
  }
  int err = claim(name);
  if (err == 0) err = hand_over(sock);
  if (err != 0) release();
  return err;
}

// Who else is on the cable: sending to an address has the kernel ask for its MAC, and only a device answers that.
int find_peer(const std::string &name, in_addr_t own) {
  const int index = if_nametoindex(name.c_str());
  unique_fd sock(socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0));
  const int size = 1 << 20;
  setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &size, sizeof(size));
  if (index == 0 || setsockopt(sock, SOL_SOCKET, SO_BINDTODEVICE, name.c_str(), name.size() + 1) != 0) return errno;
  for (uint32_t host = 1; host < 255; host++) {
    const in_addr_t to = (own & MASK) | htonl(host);
    const sockaddr_in address = {.sin_family = AF_INET, .sin_port = htons(DISCARD_PORT), .sin_addr = {to}};
    if (to != own) sendto(sock, nullptr, 0, 0, (const sockaddr *)&address, sizeof(address));
  }
  util::sleep_for(300);

  in_addr_t peer = 0;
  netlink(Message(RTM_GETNEIGH, NLM_F_DUMP, ndmsg{.ndm_family = AF_INET}).header(), [&](const nlmsghdr *h) {
    const ndmsg *n = (const ndmsg *)NLMSG_DATA(h);
    if (h->nlmsg_type != RTM_NEWNEIGH || n->ndm_ifindex != index || (n->ndm_state & NUD_NOARP)) return;
    const auto a = attributes<ndmsg>(h, NDA_LLADDR);
    const in_addr_t address = number(a[NDA_DST]);
    if (a[NDA_LLADDR] == nullptr || address == own || (address & MASK) != (own & MASK)) return;
    if (peer == 0 || ntohl(address) < ntohl(peer)) peer = address;
  });
  return peer != 0 ? route(index, own, peer) : EHOSTUNREACH;
}

// *** addresses ***

// the answer to a DHCP packet, if any; client is the MAC the address belongs to
std::vector<uint8_t> reply(const uint8_t *packet, int size, const Mac &own, std::optional<Mac> &client) {
  if (size <= OPTIONS || packet[0] != 1 || memcmp(packet + OPTIONS - sizeof(MAGIC), MAGIC, sizeof(MAGIC)) != 0) return {};
  Mac mac;
  memcpy(mac.data(), packet + 28, mac.size());
  if (mac == own || (client && *client != mac)) return {};

  uint8_t kind = 0;
  in_addr_t wanted = 0, server = OWN;
  memcpy(&wanted, packet + 12, sizeof(wanted));
  for (int i = OPTIONS; i + 1 < size && packet[i] != 255; i += packet[i] == 0 ? 1 : 2 + packet[i + 1]) {
    const int length = packet[i + 1];
    if (packet[i] == 0 || i + 2 + length > size) continue;
    if (packet[i] == 53 && length >= 1) kind = packet[i + 2];
    if (packet[i] == 50 && length == 4) memcpy(&wanted, packet + i + 2, 4);
    if (packet[i] == 54 && length == 4) memcpy(&server, packet + i + 2, 4);
  }

  uint8_t answer;
  if (kind == DISCOVER) answer = OFFER;
  else if (kind == REQUEST && server == OWN) answer = wanted == PEER ? ACK : NAK;
  else return {};

  std::vector<uint8_t> out(OPTIONS);
  out[0] = 2;
  out[1] = 1;
  out[2] = 6;
  memcpy(&out[4], packet + 4, 4);
  out[10] = 0x80;
  if (answer != NAK) memcpy(&out[16], &PEER, 4);
  memcpy(&out[20], &OWN, 4);
  memcpy(&out[28], packet + 28, 16);
  memcpy(&out[OPTIONS - sizeof(MAGIC)], MAGIC, sizeof(MAGIC));
  const auto option = [&out](uint8_t code, uint32_t value) {
    out.insert(out.end(), {code, 4});
    out.insert(out.end(), (const uint8_t *)&value, (const uint8_t *)&value + 4);
  };
  out.insert(out.end(), {53, 1, answer});
  option(54, OWN);
  if (answer != NAK) {
    option(51, htonl(LEASE_TIME));
    option(1, MASK);
  }
  out.push_back(255);
  out.resize(std::max<size_t>(out.size(), SMALLEST));
  client = mac;
  return out;
}

class Address {
 public:
  ~Address() { stop(); }
  double update();  // returns when to call it again without a change
  void answer();
  int server = -1;

 private:
  void stop();
  void report(int err);

  std::string name;
  int index = 0;  // another one when the same name comes back
  double since = 0, search_at = 0, claim_at = 0;
  Mac own_mac = {};
  std::optional<Mac> client;
  std::optional<std::pair<Mac, Mac>> known;  // the MACs of both ends where this one last gave an address
  bool returning = false;  // on that link again: no need to wait, but only the same device is answered
  in_addr_t given = 0;  // the address from the other end
  bool routed = false;  // by this process, for want of a gateway
  int reported = 0;
};

void Address::report(int err) {
  if (err != 0 && err != reported) LOGW("wired link: %s: %s", name.c_str(), strerror(err));
  reported = err;
}

void Address::stop() {
  if (server >= 0) close(server);
  if (server >= 0 || routed) run_as_root({"--release"});
  server = -1;
  client.reset();
  given = 0;
  routed = returning = false;
}

double Address::update() {
  const double t = now();
  const auto [found, found_index] = wired_interface();
  if (found != name || found_index != index) {
    if (client) known = {own_mac, *client};
    stop();
    name = found;
    index = found_index;
    since = t;
    claim_at = 0;
    own_mac = {};
    const std::string mac = name.empty() ? "" : util::read_file(NET + name + "/address");
    sscanf(mac.c_str(), "%hhx:%hhx:%hhx:%hhx:%hhx:%hhx", &own_mac[0], &own_mac[1], &own_mac[2], &own_mac[3], &own_mac[4], &own_mac[5]);
    if (known && known->first == own_mac) {
      returning = true;
      client = known->second;
    }
  }
  if (name.empty()) return NEVER;

  const auto [other, own] = addresses(name);
  const auto [gateway, ours] = default_routes(index);  // lost while the address stays, when the interface goes down and up
  if (other != 0) {
    since = t;
    if (other != given) {
      stop();
      given = other;
      search_at = t + GATEWAY_WAIT;
    }
    if (gateway) {
      if (routed) run_as_root({"--release"});
      routed = false;
      return NEVER;
    }
    if (routed && ours) return NEVER;
    if (!routed && t < search_at) return search_at;
    search_at = t + SEARCH_INTERVAL;
    const int err = run_as_root({"--search", name, text(other)});
    routed = err == 0;
    if (err != EHOSTUNREACH) report(err);
    return routed ? NEVER : search_at;
  }

  if (given != 0) {
    stop();
    since = t;
  }
  const double end = since + GRACE;
  if (server < 0 && !returning && t < end) return end;
  if (returning && t >= end) {
    returning = false;
    client.reset();
  }
  if (server < 0 || !own || !ours) {
    if (t < claim_at) return claim_at;
    claim_at = t + RETRY;
    const int err = server < 0 ? run_as_root({"--serve", name}, &server) : run_as_root({"--claim", name});
    report(err);
    if (err != 0) return claim_at;
  }
  return returning ? end : NEVER;
}

void Address::answer() {
  uint8_t packet[2048];
  const ssize_t n = recv(server, packet, sizeof(packet), MSG_DONTWAIT);
  if (n < 0) return;
  const std::vector<uint8_t> out = reply(packet, n, own_mac, client);
  if (out.empty()) return;
  returning = false;
  const sockaddr_in to = {.sin_family = AF_INET, .sin_port = htons(68), .sin_addr = {INADDR_BROADCAST}};
  sendto(server, out.data(), out.size(), MSG_DONTWAIT, (const sockaddr *)&to, sizeof(to));
}

// *** devices on USB ***

// A thread that carries the traffic of a device while it is wanted
class Carrier {
 public:
  Carrier(const char *name, std::string (*link)(const std::atomic<bool> &), int wake) : name(name), link(link), wake(wake) {}
  ~Carrier() {
    stop = true;
    if (thread.joinable()) thread.join();
  }
  double update(bool wanted);  // returns when to call it again without a change

 private:
  void run();

  const char *name;
  std::string (*link)(const std::atomic<bool> &);
  int wake;
  std::thread thread;
  std::atomic<bool> stop = false, ended = false;
  std::string reported;
  double start_at = 0;
};

void Carrier::run() {
  pthread_setname_np(pthread_self(), name);
  const std::string problem = link(stop);
  if (!problem.empty() && problem != reported) LOGW("%s: %s", name, problem.c_str());
  reported = problem;
  ended = true;
  const uint64_t one = 1;
  if (write(wake, &one, sizeof(one)) < 0) LOGE("%s: %s", name, strerror(errno));
}

double Carrier::update(bool wanted) {
  if (thread.joinable() && ended) {
    thread.join();
    start_at = now() + RETRY;
  }
  if (thread.joinable()) {
    if (!wanted) stop = true;
    return NEVER;
  }
  if (!wanted) {
    start_at = 0;
    return NEVER;
  }
  if (now() < start_at) return start_at;
  stop = ended = false;
  thread = std::thread(&Carrier::run, this);
  return NEVER;
}

struct Plugged {
  bool mac = false, iphone = false, android = false;
};

Plugged plugged_devices() {
  Plugged out;
  std::error_code ec;
  std::filesystem::directory_iterator it("/sys/bus/usb/devices", ec), last;
  for (; !ec && it != last; it.increment(ec)) {
    const std::string path = it->path().string();
    out.android |= util::strip(util::read_file(path + "/bInterfaceClass")) == "ff" &&
                   util::strip(util::read_file(path + "/bInterfaceSubClass")) == "42" &&
                   util::strip(util::read_file(path + "/bInterfaceProtocol")) == "01";
    if (util::strip(util::read_file(path + "/idVendor")) != "05ac") continue;
    (util::read_file(path + "/idProduct").rfind("12a", 0) == 0 ? out.iphone : out.mac) = true;
  }
  return out;
}

// *** the kernel's notices ***

int listen_to(int protocol, uint32_t groups) {
  const int sock = socket(AF_NETLINK, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, protocol);
  sockaddr_nl address = {.nl_family = AF_NETLINK, .nl_groups = groups};
  if (protocol == NETLINK_KOBJECT_UEVENT) {
    // not the "change" ones: the battery sends them all the time
    sock_filter code[] = {
      BPF_STMT(BPF_LD | BPF_B | BPF_ABS, 0),
      BPF_JUMP(BPF_JMP | BPF_JEQ | BPF_K, 'c', 0, 1),
      BPF_STMT(BPF_RET | BPF_K, 0),
      BPF_STMT(BPF_RET | BPF_K, 0xffffffff),
    };
    const sock_fprog filter = {.len = std::size(code), .filter = code};
    setsockopt(sock, SOL_SOCKET, SO_ATTACH_FILTER, &filter, sizeof(filter));
  }
  if (sock >= 0 && bind(sock, (sockaddr *)&address, sizeof(address)) == 0) return sock;
  LOGE("wired link: no notices from the kernel: %s", strerror(errno));
  if (sock >= 0) close(sock);
  return -1;
}

bool drain(int sock) {
  uint8_t buffer[8192];
  bool any = false;
  while (true) {
    const ssize_t n = recv(sock, buffer, sizeof(buffer), MSG_DONTWAIT);
    if (n < 0 && errno != ENOBUFS && errno != EINTR) return any;
    any = true;
  }
}

void run() {
  sigset_t none;
  sigemptyset(&none);
  const int network = listen_to(NETLINK_ROUTE, RTMGRP_LINK | RTMGRP_IPV4_IFADDR | RTMGRP_IPV4_ROUTE);
  const int devices = listen_to(NETLINK_KOBJECT_UEVENT, 1);
  const int wake = eventfd(0, EFD_CLOEXEC | EFD_NONBLOCK);

  bool left_over = false;
  routes([&](const Route &r) { left_over |= r.table == TABLE; });
  if (left_over) run_as_root({"--release"});

  Params params;
  Address address;
  Carrier mac("mac_link", mac_link, wake), iphone("iphone_link", iphone_link, wake), android("android_link", android_link, wake);
  Plugged plugged = plugged_devices();
  double address_at = 0;
  while (!do_exit) {
    double at = NEVER;
    if (now() >= address_at) address_at = address.update();
    at = std::min({at, address_at, mac.update(plugged.mac), iphone.update(plugged.iphone && params.getBool("IsOnroad")),
                   android.update(plugged.android)});
    if (plugged.iphone || network < 0 || devices < 0) at = std::min(at, now() + RETRY);

    pollfd fds[] = {{network, POLLIN, 0}, {devices, POLLIN, 0}, {wake, POLLIN, 0}, {address.server, POLLIN, 0}};
    timespec timeout = {};
    if (at != NEVER) {
      const double left = std::max(at - now(), 0.0);
      timeout.tv_sec = left;
      timeout.tv_nsec = std::min((left - timeout.tv_sec) * 1e9 + 1e5, 999999999.0);
    }
    if (ppoll(fds, std::size(fds), at != NEVER ? &timeout : nullptr, &none) < 0) continue;

    uint64_t count;
    if (fds[2].revents) while (read(wake, &count, sizeof(count)) > 0) {}
    if (fds[3].revents) address.answer();
    if ((fds[0].revents && drain(network)) || network < 0) address_at = 0;
    if ((fds[1].revents && drain(devices)) || devices < 0) plugged = plugged_devices();
  }
}

}  // namespace

int run_as_root(std::vector<std::string> args, int *fd) {
  const std::string self = util::readlink("/proc/self/exe");
  args.insert(args.begin(), {"sudo", "-n", self});
  std::vector<char *> argv;
  for (auto &a : args) argv.push_back(a.data());
  argv.push_back(nullptr);

  int pair[2];
  if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, pair) != 0) return errno;
  posix_spawn_file_actions_t actions;
  posix_spawn_file_actions_init(&actions);
  posix_spawn_file_actions_adddup2(&actions, pair[1], STDIN_FILENO);
  posix_spawnattr_t attributes;
  posix_spawnattr_init(&attributes);
  sigset_t none;
  sigemptyset(&none);
  posix_spawnattr_setsigmask(&attributes, &none);
  posix_spawnattr_setflags(&attributes, POSIX_SPAWN_SETSIGMASK);
  pid_t pid;
  const int err = posix_spawnp(&pid, "sudo", &actions, &attributes, argv.data(), environ);
  posix_spawn_file_actions_destroy(&actions);
  posix_spawnattr_destroy(&attributes);
  close(pair[1]);
  if (err != 0) {
    close(pair[0]);
    return err;
  }

  char byte;
  alignas(cmsghdr) char ancillary[CMSG_SPACE(sizeof(int))] = {};
  iovec io = {&byte, 1};
  msghdr message = {};
  message.msg_iov = &io;
  message.msg_iovlen = 1;
  message.msg_control = ancillary;
  message.msg_controllen = sizeof(ancillary);
  const ssize_t n = HANDLE_EINTR(recvmsg(pair[0], &message, MSG_CMSG_CLOEXEC));
  close(pair[0]);
  int status = 0;
  HANDLE_EINTR(waitpid(pid, &status, 0));

  const cmsghdr *c = n == 1 ? CMSG_FIRSTHDR(&message) : nullptr;
  if (c != nullptr && c->cmsg_type == SCM_RIGHTS) {
    int received;
    memcpy(&received, CMSG_DATA(c), sizeof(received));
    if (fd != nullptr) *fd = received;
    else close(received);
    return 0;
  }
  if (WIFEXITED(status) && WEXITSTATUS(status) != 0) return WEXITSTATUS(status);
  return fd != nullptr || !WIFEXITED(status) ? EIO : 0;
}

int hand_over(int fd) {
  char byte = 0;
  alignas(cmsghdr) char ancillary[CMSG_SPACE(sizeof(int))] = {};
  iovec io = {&byte, 1};
  msghdr message = {};
  message.msg_iov = &io;
  message.msg_iovlen = 1;
  message.msg_control = ancillary;
  message.msg_controllen = sizeof(ancillary);
  cmsghdr *c = CMSG_FIRSTHDR(&message);
  c->cmsg_level = SOL_SOCKET;
  c->cmsg_type = SCM_RIGHTS;
  c->cmsg_len = CMSG_LEN(sizeof(int));
  memcpy(CMSG_DATA(c), &fd, sizeof(fd));
  return sendmsg(STDIN_FILENO, &message, MSG_NOSIGNAL) == 1 ? 0 : errno;
}

int main(int argc, char *argv[]) {
  const std::vector<std::string> args(argv + 1, argv + argc);
  const std::string step = args.empty() ? "" : args[0];
  if (step == "--release") return release();
  if (step == "--claim" && args.size() == 2) return claim(args[1]);
  if (step == "--serve" && args.size() == 2) return serve_addresses(args[1]);
  if (step == "--search" && args.size() == 3) return find_peer(args[1], inet_addr(args[2].c_str()));
  if (step == "--tap" && args.size() == 2) return make_tap(args[1]);
  if (!step.empty()) return EINVAL;

  // only the wait in run() takes them, so none is missed and no other thread gets one
  sigset_t signals;
  sigemptyset(&signals);
  for (int s : {SIGINT, SIGTERM, SIGPWR}) sigaddset(&signals, s);
  pthread_sigmask(SIG_BLOCK, &signals, nullptr);
  run();
  return 0;
}
