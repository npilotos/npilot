// A network interface for a Mac on a USB cable.
//
// Plugged into a USB host, a Mac offers an Ethernet function (CDC NCM) without the notification endpoint that this
// device's kernel driver asks for, so the frames are carried here: between the Mac's bulk endpoints and a TAP interface.
// To wired_link.py and selfdrive/modeld/remote_model.py it is an Ethernet cable like any other.

#include <arpa/inet.h>
#include <endian.h>
#include <fcntl.h>
#include <linux/if.h>
#include <linux/if_arp.h>
#include <linux/if_tun.h>
#include <poll.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <libusb-1.0/libusb.h>

#include "common/swaglog.h"
#include "common/util.h"

namespace {

constexpr char INTERFACE[] = "usb9";  // named as wired_link.py expects, out of the way of the kernel's own
constexpr uint16_t APPLE = 0x05ac, FIRST_IPHONE = 0x12a0, LAST_IPHONE = 0x12af;
constexpr uint8_t GET_NTB_PARAMETERS = 0x80, SET_NTB_INPUT_SIZE = 0x86;
constexpr uint32_t BLOCK_MAGIC = 0x484d434e, TABLE_MAGIC = 0x304d434e;  // NCMH, NCM0
constexpr int BLOCK_HEADER = 12, TABLE_HEADER = 8, ENTRY = 4;
constexpr int BLOCK_SIZE = 32768;
constexpr int MAX_FRAMES = 40;  // in one block
constexpr int TABLE_SIZE = TABLE_HEADER + (MAX_FRAMES + 1) * ENTRY;
constexpr int ETHERNET = 14, MAX_FRAME = ETHERNET + 1500;
constexpr int IN_FLIGHT = 16;
constexpr int READS = 4;
constexpr unsigned int SEND_TIMEOUT = 1000;  // ms
constexpr int POLL_TIMEOUT = 250;  // ms

// virtio_net_hdr of linux/virtio_net.h, which C++ does not take
struct PacketHeader {
  uint8_t flags, gso_type;
  uint16_t headers, gso_size, csum_start, csum_offset;
};
constexpr int PACKET_HEADER = sizeof(PacketHeader);
constexpr uint8_t NEEDS_CSUM = 1, GSO_NONE = 0, GSO_TCPV4 = 1, GSO_ECN = 0x80;

ExitHandler do_exit;

void put16(uint8_t *p, uint16_t v) { v = htole16(v); memcpy(p, &v, sizeof(v)); }
void put32(uint8_t *p, uint32_t v) { v = htole32(v); memcpy(p, &v, sizeof(v)); }
uint16_t get16(const uint8_t *p) { uint16_t v; memcpy(&v, p, sizeof(v)); return le16toh(v); }
uint32_t get32(const uint8_t *p) { uint32_t v; memcpy(&v, p, sizeof(v)); return le32toh(v); }
uint16_t net16(const uint8_t *p) { uint16_t v; memcpy(&v, p, sizeof(v)); return ntohs(v); }
uint32_t net32(const uint8_t *p) { uint32_t v; memcpy(&v, p, sizeof(v)); return ntohl(v); }
void put_net16(uint8_t *p, uint16_t v) { v = htons(v); memcpy(p, &v, sizeof(v)); }
void put_net32(uint8_t *p, uint32_t v) { v = htonl(v); memcpy(p, &v, sizeof(v)); }

// the Internet checksum's running sum, in the byte order of the data
uint64_t add(const uint8_t *p, size_t size, uint64_t sum) {
  for (; size >= 4; p += 4, size -= 4) {
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    sum += v;
  }
  uint8_t rest[4] = {};
  memcpy(rest, p, size);
  uint32_t v;
  memcpy(&v, rest, sizeof(v));
  return sum + v;
}

void put_checksum(uint8_t *p, uint64_t sum) {
  while (sum >> 16) sum = (sum & 0xffff) + (sum >> 16);
  const uint16_t v = ~sum;
  memcpy(p, &v, sizeof(v));
}

struct Function {
  int control = -1, data = -1, setting = 0;
  uint8_t mac_string = 0, ep_in = 0, ep_out = 0;
};

class Link {
 public:
  Link(libusb_context *context, libusb_device_handle *handle, const Function &function, int tap, int block_size)
      : context(context), handle(handle), function(function), tap(tap), block_size(block_size) {}
  ~Link();
  void run();

 private:
  struct Block {
    Link *link;
    libusb_transfer *transfer;
    int size, frames;
    uint8_t data[BLOCK_SIZE];
  };

  uint8_t *frame(int size);
  void flush();
  void send(const uint8_t *packet, int size);
  void received(const uint8_t *data, int size);
  void lost(const std::string &reason);
  static void sent(libusb_transfer *transfer);
  static void read_done(libusb_transfer *transfer);

  libusb_context *context;
  libusb_device_handle *handle;
  Function function;
  int tap, block_size;
  uint16_t sequence = 0;
  bool gone = false;
  int in_flight = 0, reading = 0;
  Block *block = nullptr;  // being filled
  std::vector<std::unique_ptr<Block>> blocks;
  std::vector<Block *> idle;
  std::vector<libusb_transfer *> reads;
  std::vector<uint8_t> read_buffers = std::vector<uint8_t>(READS * BLOCK_SIZE);
};

Link::~Link() {
  gone = true;
  for (auto &b : blocks) libusb_cancel_transfer(b->transfer);
  for (auto *t : reads) libusb_cancel_transfer(t);
  timeval tv = {.tv_sec = 0, .tv_usec = 50000};
  while (in_flight > 0 || reading > 0) libusb_handle_events_timeout_completed(context, &tv, nullptr);
  for (auto &b : blocks) libusb_free_transfer(b->transfer);
  for (auto *t : reads) libusb_free_transfer(t);
}

void Link::lost(const std::string &reason) {
  if (!gone) LOGW("mac link: %s", reason.c_str());
  gone = true;
}

// where to write the next frame to send
uint8_t *Link::frame(int size) {
  if (block != nullptr && (block->frames == MAX_FRAMES || ((block->size + 3) & ~3) + size > block_size)) flush();
  if (block == nullptr) {
    if (idle.empty()) {
      blocks.push_back(std::make_unique<Block>());
      blocks.back()->link = this;
      blocks.back()->transfer = libusb_alloc_transfer(0);
      idle.push_back(blocks.back().get());
    }
    block = idle.back();
    idle.pop_back();
    block->size = BLOCK_HEADER + TABLE_SIZE;
    block->frames = 0;
  }
  const int at = (block->size + 3) & ~3;
  uint8_t *entry = block->data + BLOCK_HEADER + TABLE_HEADER + block->frames++ * ENTRY;
  put16(entry, at);
  put16(entry + 2, size);
  block->size = at + size;
  return block->data + at;
}

void Link::flush() {
  if (block == nullptr) return;
  Block *b = block;
  block = nullptr;
  uint8_t *p = b->data;
  put32(p, BLOCK_MAGIC);
  put16(p + 4, BLOCK_HEADER);
  put16(p + 6, sequence++);
  put16(p + 8, b->size);
  put16(p + 10, BLOCK_HEADER);
  p += BLOCK_HEADER;
  put32(p, TABLE_MAGIC);
  put16(p + 4, TABLE_HEADER + (b->frames + 1) * ENTRY);
  put16(p + 6, 0);
  put32(p + TABLE_HEADER + b->frames * ENTRY, 0);

  libusb_fill_bulk_transfer(b->transfer, handle, function.ep_out, b->data, b->size, sent, b, SEND_TIMEOUT);
  b->transfer->flags = LIBUSB_TRANSFER_ADD_ZERO_PACKET;
  const int err = gone ? LIBUSB_ERROR_NO_DEVICE : libusb_submit_transfer(b->transfer);
  if (err != 0) {
    idle.push_back(b);
    lost(std::string("send failed: ") + libusb_error_name(err));
    return;
  }
  in_flight++;
}

void Link::sent(libusb_transfer *transfer) {
  Block *b = (Block *)transfer->user_data;
  Link *link = b->link;
  link->in_flight--;
  link->idle.push_back(b);
  if (transfer->status != LIBUSB_TRANSFER_COMPLETED) link->lost("send status " + std::to_string(transfer->status));
}

// a packet from the TAP interface: one frame, or a TCP segment the kernel left to be cut into frames
void Link::send(const uint8_t *packet, int size) {
  PacketHeader header;
  if (size < PACKET_HEADER + ETHERNET) return;
  memcpy(&header, packet, sizeof(header));
  const uint8_t *in = packet + PACKET_HEADER;
  size -= PACKET_HEADER;

  const int start = header.csum_start, place = start + header.csum_offset;
  const bool partial = header.flags & NEEDS_CSUM;
  if (partial && place + 2 > size) return;

  if (header.gso_type == GSO_NONE) {
    if (size > MAX_FRAME) return;
    uint8_t *out = frame(size);
    memcpy(out, in, size);
    // the field already holds the sum of the pseudo header
    if (partial) put_checksum(out + place, add(out + start, size - start, 0));
    return;
  }

  if ((header.gso_type & ~GSO_ECN) != GSO_TCPV4 || !partial || start < ETHERNET + 20 || start + 20 > size) return;
  const int headers = start + (in[start + 12] >> 4) * 4, segment = header.gso_size;
  if (headers < start + 20 || headers > size || segment <= 0 || headers + segment > MAX_FRAME) return;

  const uint8_t *ip = in + ETHERNET, *tcp = in + start;
  const uint16_t id = net16(ip + 4);
  const uint32_t number = net32(tcp + 4);
  for (int at = headers, i = 0; at < size; at += segment, i++) {
    const int n = std::min(segment, size - at);
    uint8_t *out = frame(headers + n);
    memcpy(out, in, headers);
    memcpy(out + headers, in + at, n);

    uint8_t *oip = out + ETHERNET, *otcp = out + start;
    const int tcp_size = headers - start + n;
    put_net16(oip + 2, start - ETHERNET + tcp_size);
    put_net16(oip + 4, id + i);
    put_net16(oip + 10, 0);
    put_checksum(oip + 10, add(oip, start - ETHERNET, 0));

    put_net32(otcp + 4, number + (at - headers));
    if (at + n < size) otcp[13] &= ~0x09;  // FIN and PSH belong to the last one
    if (i > 0) otcp[13] &= ~0x80;  // CWR to the first
    put_net16(otcp + 16, 0);
    uint8_t rest[4] = {0, IPPROTO_TCP};
    put_net16(rest + 2, tcp_size);
    put_checksum(otcp + 16, add(otcp, tcp_size, add(rest, sizeof(rest), add(oip + 12, 8, 0))));
  }
}

void Link::read_done(libusb_transfer *transfer) {
  Link *link = (Link *)transfer->user_data;
  link->reading--;
  if (link->gone) return;
  if (transfer->status != LIBUSB_TRANSFER_COMPLETED) {
    link->lost("read status " + std::to_string(transfer->status));
    return;
  }
  link->received(transfer->buffer, transfer->actual_length);
  if (int err = libusb_submit_transfer(transfer); err != 0) {
    link->lost(std::string("read failed: ") + libusb_error_name(err));
    return;
  }
  link->reading++;
}

void Link::received(const uint8_t *data, int size) {
  if (size < BLOCK_HEADER || get32(data) != BLOCK_MAGIC) return;
  int table = get16(data + 10);
  for (int tables = 0; table != 0 && tables < 32; tables++) {
    if (table + TABLE_HEADER > size || (get32(data + table) & 0x00ffffff) != (TABLE_MAGIC & 0x00ffffff)) return;
    const int end = std::min(size, table + get16(data + table + 4));
    for (int entry = table + TABLE_HEADER; entry + ENTRY <= end; entry += ENTRY) {
      const int at = get16(data + entry), n = get16(data + entry + 2);
      if (at == 0 || n == 0) break;
      if (n < ETHERNET || at + n > size) return;
      PacketHeader header = {};
      iovec parts[2] = {{&header, sizeof(header)}, {const_cast<uint8_t *>(data) + at, (size_t)n}};
      if (writev(tap, parts, 2) < 0 && errno != EAGAIN && errno != EINVAL) {
        lost(std::string("interface: ") + strerror(errno));
        return;
      }
    }
    table = get16(data + table + 6);
  }
}

void Link::run() {
  for (int i = 0; i < READS; i++) {
    libusb_transfer *transfer = libusb_alloc_transfer(0);
    reads.push_back(transfer);
    libusb_fill_bulk_transfer(transfer, handle, function.ep_in, &read_buffers[i * BLOCK_SIZE], BLOCK_SIZE, read_done, this, 0);
    if (int err = libusb_submit_transfer(transfer); err != 0) {
      lost(std::string("read failed: ") + libusb_error_name(err));
      return;
    }
    reading++;
  }

  std::vector<pollfd> fds = {{tap, POLLIN, 0}};
  const libusb_pollfd **list = libusb_get_pollfds(context);
  for (int i = 0; list != nullptr && list[i] != nullptr; i++) fds.push_back({list[i]->fd, list[i]->events, 0});
  libusb_free_pollfds(list);

  std::vector<uint8_t> packet(PACKET_HEADER + ETHERNET + 65536);
  while (!gone && !do_exit) {
    fds[0].events = in_flight < IN_FLIGHT ? POLLIN : 0;
    if (poll(fds.data(), fds.size(), POLL_TIMEOUT) < 0 && errno != EINTR) {
      lost(std::string("poll failed: ") + strerror(errno));
      break;
    }
    timeval tv = {};
    if (int err = libusb_handle_events_timeout_completed(context, &tv, nullptr); err != 0 && err != LIBUSB_ERROR_INTERRUPTED) {
      lost(std::string("usb events failed: ") + libusb_error_name(err));
    }
    while (!gone && in_flight < IN_FLIGHT) {
      const ssize_t n = read(tap, packet.data(), packet.size());
      if (n < 0 && errno == EINTR) continue;
      if (n < 0 && errno != EAGAIN) lost(std::string("interface: ") + strerror(errno));
      if (n <= 0) break;
      send(packet.data(), n);
    }
    flush();
  }
}

// The Ethernet function without a notification endpoint; the kernel drives one that has it
bool find_function(libusb_device *device, Function &f) {
  libusb_config_descriptor *config;
  if (libusb_get_active_config_descriptor(device, &config) != 0) return false;
  for (int i = 0; i < config->bNumInterfaces && f.control < 0; i++) {
    const auto &control = config->interface[i].altsetting[0];
    if (control.bInterfaceClass != LIBUSB_CLASS_COMM || control.bInterfaceSubClass != 13 || control.bNumEndpoints != 0) continue;

    Function found;
    const uint8_t *p = control.extra;
    for (int left = control.extra_length; left >= 3 && p[0] >= 3 && p[0] <= left; left -= p[0], p += p[0]) {
      if (p[1] != 0x24) continue;
      if (p[2] == 6 && p[0] >= 5) found.data = p[4];
      if (p[2] == 15 && p[0] >= 4) found.mac_string = p[3];
    }
    for (int j = 0; j < config->bNumInterfaces; j++) {
      for (int k = 0; k < config->interface[j].num_altsetting; k++) {
        const auto &setting = config->interface[j].altsetting[k];
        if (setting.bInterfaceNumber != found.data || setting.bNumEndpoints != 2) continue;
        for (int e = 0; e < 2; e++) {
          const uint8_t address = setting.endpoint[e].bEndpointAddress;
          (address & LIBUSB_ENDPOINT_IN ? found.ep_in : found.ep_out) = address;
        }
        found.setting = setting.bAlternateSetting;
      }
    }
    if (found.ep_in != 0 && found.ep_out != 0) {
      found.control = control.bInterfaceNumber;
      f = found;
    }
  }
  libusb_free_config_descriptor(config);
  return f.control >= 0;
}

libusb_device_handle *open_mac(libusb_context *context, Function &f, std::string &problem) {
  libusb_device **devices = nullptr;
  libusb_device_handle *handle = nullptr;
  const ssize_t count = libusb_get_device_list(context, &devices);
  for (ssize_t i = 0; i < count && handle == nullptr; i++) {
    libusb_device_descriptor d;
    if (libusb_get_device_descriptor(devices[i], &d) != 0 || d.idVendor != APPLE) continue;
    if ((d.idProduct >= FIRST_IPHONE && d.idProduct <= LAST_IPHONE) || !find_function(devices[i], f)) continue;
    if (int err = libusb_open(devices[i], &handle); err != 0) {
      problem = std::string("open failed: ") + libusb_error_name(err);
      handle = nullptr;
      break;
    }
  }
  if (count >= 0) libusb_free_device_list(devices, 1);
  return handle;
}

// the address the Mac expects at this end, as twelve hexadecimal digits
std::string mac_address(libusb_device_handle *handle, uint8_t index) {
  uint8_t text[32] = {};
  if (index == 0 || libusb_get_string_descriptor_ascii(handle, index, text, sizeof(text) - 1) != 12) return "-";
  return std::all_of(text, text + 12, ::isxdigit) ? (const char *)text : "-";
}

// Run as root, for this kernel lets nobody else have an interface: makes it, up for as long as something holds it, and
// hands it over the socket that is the standard input
int make_tap(const std::string &address) {
  const int tap = open("/dev/net/tun", O_RDWR | O_CLOEXEC | O_NONBLOCK);
  const int control = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  ifreq request = {};
  strcpy(request.ifr_name, INTERFACE);
  request.ifr_flags = IFF_TAP | IFF_NO_PI | IFF_VNET_HDR;
  if (tap < 0 || ioctl(tap, TUNSETIFF, &request) != 0 || ioctl(tap, TUNSETOFFLOAD, TUN_F_CSUM | TUN_F_TSO4) != 0) return errno;

  uint8_t *mac = (uint8_t *)request.ifr_hwaddr.sa_data;
  memset(&request.ifr_hwaddr, 0, sizeof(request.ifr_hwaddr));
  request.ifr_hwaddr.sa_family = ARPHRD_ETHER;
  if (sscanf(address.c_str(), "%2hhx%2hhx%2hhx%2hhx%2hhx%2hhx", &mac[0], &mac[1], &mac[2], &mac[3], &mac[4], &mac[5]) == 6) {
    ioctl(control, SIOCSIFHWADDR, &request);
  }
  if (ioctl(control, SIOCGIFFLAGS, &request) != 0) return errno;
  request.ifr_flags |= IFF_UP;
  if (ioctl(control, SIOCSIFFLAGS, &request) != 0) return errno;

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
  memcpy(CMSG_DATA(c), &tap, sizeof(tap));
  return sendmsg(STDIN_FILENO, &message, 0) == 1 ? 0 : errno;
}

int open_tap(const std::string &address, std::string &problem) {
  const std::string self = std::filesystem::read_symlink("/proc/self/exe").string();
  int pair[2];
  if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, pair) != 0) {
    problem = std::string("no interface: ") + strerror(errno);
    return -1;
  }
  const pid_t pid = fork();
  if (pid == 0) {
    dup2(pair[1], STDIN_FILENO);
    execlp("sudo", "sudo", "-n", self.c_str(), "--tap", address.c_str(), nullptr);
    _exit(127);
  }
  close(pair[1]);

  char byte;
  alignas(cmsghdr) char ancillary[CMSG_SPACE(sizeof(int))] = {};
  iovec io = {&byte, 1};
  msghdr message = {};
  message.msg_iov = &io;
  message.msg_iovlen = 1;
  message.msg_control = ancillary;
  message.msg_controllen = sizeof(ancillary);
  ssize_t n;
  while ((n = recvmsg(pair[0], &message, MSG_CMSG_CLOEXEC)) < 0 && errno == EINTR) {}
  close(pair[0]);
  int status = -1;
  while (pid > 0 && waitpid(pid, &status, 0) < 0 && errno == EINTR) {}

  const cmsghdr *c = n == 1 ? CMSG_FIRSTHDR(&message) : nullptr;
  if (c == nullptr || c->cmsg_type != SCM_RIGHTS) {
    problem = "no interface: " + (WIFEXITED(status) ? std::string(strerror(WEXITSTATUS(status))) : "status " + std::to_string(status));
    return -1;
  }
  int tap;
  memcpy(&tap, CMSG_DATA(c), sizeof(tap));
  return tap;
}

// why it could not connect, or nothing
std::string serve() {
  libusb_context *context = nullptr;
  if (int err = libusb_init(&context); err != 0) return std::string("libusb: ") + libusb_error_name(err);

  std::string problem;
  Function f;
  if (libusb_device_handle *handle = open_mac(context, f, problem); handle != nullptr) {
    uint8_t parameters[28] = {};
    int err = libusb_claim_interface(handle, f.control);
    if (err == 0) err = libusb_claim_interface(handle, f.data);
    if (err == 0) err = libusb_set_interface_alt_setting(handle, f.data, f.setting);
    if (err == 0) err = std::min(0, libusb_control_transfer(handle, 0xa1, GET_NTB_PARAMETERS, 0, f.control, parameters, sizeof(parameters), 1000));
    if (err == 0 && get32(parameters + 4) > BLOCK_SIZE) {
      uint8_t size[4];
      put32(size, BLOCK_SIZE);
      err = std::min(0, libusb_control_transfer(handle, 0x21, SET_NTB_INPUT_SIZE, 0, f.control, size, sizeof(size), 1000));
    }
    const int block_size = std::min<uint32_t>(get32(parameters + 16), BLOCK_SIZE - 4);
    if (err != 0) {
      problem = std::string("claim failed: ") + libusb_error_name(err);
    } else if (block_size < BLOCK_HEADER + TABLE_SIZE + MAX_FRAME) {
      problem = "blocks of " + std::to_string(block_size) + " bytes";
    } else if (const int tap = open_tap(mac_address(handle, f.mac_string), problem); tap >= 0) {
      LOGW("mac link: connected, usb speed %d", libusb_get_device_speed(libusb_get_device(handle)));
      // looking for a Mac takes longer than others on this core can wait, so only the carrying goes first
      if (util::set_core_affinity({5}) != 0 || util::set_realtime_priority(51) != 0) {
        LOGE("mac link: no realtime priority: %s", strerror(errno));
      }
      Link(context, handle, f, tap, block_size).run();
      const sched_param normal = {};
      sched_setscheduler(0, SCHED_OTHER, &normal);
      close(tap);
      libusb_set_interface_alt_setting(handle, f.data, 0);
    }
    libusb_close(handle);
  }
  libusb_exit(context);
  return problem;
}

bool mac_plugged() {
  std::error_code ec;
  for (const auto &entry : std::filesystem::directory_iterator("/sys/bus/usb/devices", ec)) {
    const std::string path = entry.path().string();
    if (util::strip(util::read_file(path + "/idVendor")) == "05ac" && util::read_file(path + "/idProduct").rfind("12a", 0) != 0) return true;
  }
  return false;
}

}  // namespace

int main(int argc, char *argv[]) {
  if (argc == 3 && std::string(argv[1]) == "--tap") return make_tap(argv[2]);

  std::string reported;
  while (!do_exit) {
    if (mac_plugged()) {
      const std::string problem = serve();
      if (!problem.empty() && problem != reported) LOGW("mac link: %s", problem.c_str());
      reported = problem;
    }
    if (!do_exit) util::sleep_for(1000);
  }
  return 0;
}
