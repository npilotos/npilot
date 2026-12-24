// TCP connections to an iPhone on a USB cable.
//
// This device is the USB host, for the panda and the hub, so the iPhone is reached the way a computer reaches it: over
// Apple's USB multiplexer, a TCP lookalike on two bulk endpoints. No pairing is needed for a port an app listens on.
// While an iPhone is connected, LOCAL_PORT on the loopback leads to the Jetlink app's port on it;
// selfdrive/modeld/remote_model.py tries it first with the address "auto".

#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <libusb-1.0/libusb.h>

#include "common/params.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"

namespace {

constexpr uint16_t LOCAL_PORT = 5598;
constexpr uint16_t DEFAULT_APP_PORT = 5599;
constexpr uint16_t APPLE = 0x05ac, FIRST_PRODUCT = 0x12a0, LAST_PRODUCT = 0x12af;

constexpr uint32_t VERSION = 0, SETUP = 2, TCP = 6;
constexpr uint32_t MAGIC = 0xfeedface;
constexpr uint8_t FIN = 1, SYN = 2, RST = 4, ACK = 16;
constexpr int MUX_HEADER = 16, TCP_HEADER = 20, HEADERS = MUX_HEADER + TCP_HEADER;
constexpr int CHUNK = 3 * 16384 - 40;  // the most data in one packet, which then ends in a short USB packet
constexpr int IN_FLIGHT = 16;
constexpr int READS = 4;
constexpr int READ_SIZE = 16384;
constexpr uint32_t MAX_PACKET = 1 << 17;
constexpr uint32_t WINDOW = 1 << 20;
constexpr unsigned int SEND_TIMEOUT = 1000;  // ms
constexpr double HANDSHAKE_TIMEOUT = 3.0, CONNECT_TIMEOUT = 2.0, STALL_TIMEOUT = 2.0;
constexpr int POLL_TIMEOUT = 250;  // ms

ExitHandler do_exit;

double now() { return nanos_since_boot() * 1e-9; }

void put16(uint8_t *p, uint16_t v) { v = htons(v); memcpy(p, &v, sizeof(v)); }
void put32(uint8_t *p, uint32_t v) { v = htonl(v); memcpy(p, &v, sizeof(v)); }
uint16_t get16(const uint8_t *p) { uint16_t v; memcpy(&v, p, sizeof(v)); return ntohs(v); }
uint32_t get32(const uint8_t *p) { uint32_t v; memcpy(&v, p, sizeof(v)); return ntohl(v); }

struct Stream {
  int sock = -1;
  uint32_t seq = 0, ack = 0, acked = 0, peer_ack = 0, peer_window = 0;
  bool open = false, closed = false;
  double progress = 0;  // when it was last able to send, or for a new one when it was made
  std::string out;

  int room() const { return (int)(peer_window - (seq - peer_ack)); }
};

struct Mux {
  int configuration = 0, interface = 0;
  uint8_t ep_out = 0, ep_in = 0;
};

class Phone {
 public:
  Phone(libusb_context *context, libusb_device_handle *handle, const Mux &mux, uint16_t app_port)
      : context(context), handle(handle), mux(mux), app_port(app_port) {}
  ~Phone();
  bool start();
  void run();

 private:
  struct Packet {
    Phone *phone;
    libusb_transfer *transfer;
    uint8_t data[HEADERS + CHUNK];
  };

  Packet *take();
  void submit(Packet *packet, uint32_t protocol, int size);
  void sendTcp(uint16_t port, Stream &s, uint8_t flags, Packet *packet = nullptr, int size = 0);
  void received(const uint8_t *data, int size);
  void receivedTcp(const uint8_t *data, int size);
  void step();
  void acceptClient();
  void pump(uint16_t port, Stream &s);
  void flush(Stream &s);
  void lost(const std::string &reason);
  static void sent(libusb_transfer *transfer);
  static void read(libusb_transfer *transfer);

  libusb_context *context;
  libusb_device_handle *handle;
  Mux mux;
  uint16_t app_port;
  uint32_t version = 0;
  uint16_t tx_seq = 0, rx_seq = 0xffff, next_port = 1;
  bool gone = false;
  int server = -1, in_flight = 0, reading = 0;
  std::map<uint16_t, Stream> streams;
  std::vector<std::unique_ptr<Packet>> packets;
  std::vector<Packet *> idle;
  std::vector<libusb_transfer *> reads;
  std::vector<uint8_t> read_buffers = std::vector<uint8_t>(READS * READ_SIZE);
  std::vector<uint8_t> pending;
  std::vector<pollfd> usb_fds;
};

Phone::~Phone() {
  for (auto &[port, s] : streams) {
    if (!gone && !s.closed) sendTcp(port, s, RST);
    close(s.sock);
  }
  if (server >= 0) close(server);

  const double end = now() + STALL_TIMEOUT;
  timeval tv = {.tv_sec = 0, .tv_usec = 50000};
  while (in_flight > 0 && !gone && now() < end) libusb_handle_events_timeout_completed(context, &tv, nullptr);
  gone = true;
  for (auto &p : packets) libusb_cancel_transfer(p->transfer);
  for (auto *t : reads) libusb_cancel_transfer(t);
  while (in_flight > 0 || reading > 0) libusb_handle_events_timeout_completed(context, &tv, nullptr);
  for (auto &p : packets) libusb_free_transfer(p->transfer);
  for (auto *t : reads) libusb_free_transfer(t);
  libusb_release_interface(handle, mux.interface);
}

void Phone::lost(const std::string &reason) {
  if (!gone) LOGW("iphone link: %s", reason.c_str());
  gone = true;
}

Phone::Packet *Phone::take() {
  if (idle.empty()) {
    packets.push_back(std::make_unique<Packet>());
    packets.back()->phone = this;
    packets.back()->transfer = libusb_alloc_transfer(0);
    idle.push_back(packets.back().get());
  }
  Packet *packet = idle.back();
  idle.pop_back();
  return packet;
}

// size is what follows the multiplexer's header, written at data + MUX_HEADER
void Phone::submit(Packet *packet, uint32_t protocol, int size) {
  uint8_t *start = packet->data;
  if (version >= 2) {
    size += MUX_HEADER;
    put32(start + 8, MAGIC);
    put16(start + 12, tx_seq++);
    put16(start + 14, rx_seq);
  } else {
    start += MUX_HEADER / 2;
    size += MUX_HEADER / 2;
  }
  put32(start, protocol);
  put32(start + 4, size);

  libusb_fill_bulk_transfer(packet->transfer, handle, mux.ep_out, start, size, sent, packet, SEND_TIMEOUT);
  packet->transfer->flags = LIBUSB_TRANSFER_ADD_ZERO_PACKET;
  int err = gone ? LIBUSB_ERROR_NO_DEVICE : libusb_submit_transfer(packet->transfer);
  if (err != 0) {
    idle.push_back(packet);
    lost(std::string("send failed: ") + libusb_error_name(err));
    return;
  }
  in_flight++;
}

void Phone::sent(libusb_transfer *transfer) {
  Packet *packet = (Packet *)transfer->user_data;
  Phone *phone = packet->phone;
  phone->in_flight--;
  phone->idle.push_back(packet);
  if (transfer->status != LIBUSB_TRANSFER_COMPLETED) {
    phone->lost("send status " + std::to_string(transfer->status));
  }
}

void Phone::read(libusb_transfer *transfer) {
  Phone *phone = (Phone *)transfer->user_data;
  phone->reading--;
  if (phone->gone) return;
  if (transfer->status != LIBUSB_TRANSFER_COMPLETED) {
    phone->lost("read status " + std::to_string(transfer->status));
    return;
  }
  phone->received(transfer->buffer, transfer->actual_length);
  if (phone->gone) return;
  if (int err = libusb_submit_transfer(transfer); err != 0) {
    phone->lost(std::string("read failed: ") + libusb_error_name(err));
    return;
  }
  phone->reading++;
}

void Phone::received(const uint8_t *data, int size) {
  pending.insert(pending.end(), data, data + size);
  size_t at = 0;
  while (pending.size() - at >= 8) {
    const uint8_t *p = pending.data() + at;
    const uint32_t protocol = get32(p), length = get32(p + 4);
    if (length < 8 || length > MAX_PACKET) {
      lost("bad packet of " + std::to_string(length) + " bytes");
      return;
    }
    if (pending.size() - at < length) break;
    at += length;

    const bool numbered = version >= 2;
    if (numbered && length >= MUX_HEADER) rx_seq = get16(p + 14);
    if (protocol == VERSION && length >= 20 && version == 0) {
      version = std::max(get32(p + 8), 1u);
      if (version >= 2) {
        Packet *packet = take();
        packet->data[MUX_HEADER] = 7;
        submit(packet, SETUP, 1);
      }
    } else if (protocol == TCP) {
      const int header = numbered ? MUX_HEADER : MUX_HEADER / 2;
      receivedTcp(p + header, (int)length - header);
    }
  }
  pending.erase(pending.begin(), pending.begin() + at);
}

void Phone::receivedTcp(const uint8_t *p, int size) {
  if (size < TCP_HEADER) return;
  const int header = (p[12] >> 4) * 4;
  auto it = streams.find(get16(p + 2));
  if (it == streams.end() || header < TCP_HEADER || header > size) return;

  auto &[port, s] = *it;
  const uint8_t flags = p[13];
  s.peer_ack = get32(p + 8);
  s.peer_window = (uint32_t)get16(p + 14) << 8;
  if (flags & (RST | FIN)) {
    s.closed = true;
  } else if (!s.open) {
    if ((flags & (SYN | ACK)) == (SYN | ACK)) {
      s.seq = 1;
      s.ack = get32(p + 4) + 1;
      s.open = true;
      sendTcp(port, s, ACK);
    }
  } else if (size > header) {
    s.ack += size - header;
    s.out.append((const char *)p + header, size - header);
    flush(s);
    if (!s.closed && s.ack - s.acked >= WINDOW / 4) sendTcp(port, s, ACK);
  }
}

// data is already in the packet, at HEADERS
void Phone::sendTcp(uint16_t port, Stream &s, uint8_t flags, Packet *packet, int size) {
  if (packet == nullptr) packet = take();
  uint8_t *p = packet->data + MUX_HEADER;
  put16(p, port);
  put16(p + 2, app_port);
  put32(p + 4, s.seq);
  put32(p + 8, s.ack);
  p[12] = (TCP_HEADER / 4) << 4;
  p[13] = flags;
  put16(p + 14, (WINDOW - std::min<uint32_t>(s.out.size(), WINDOW)) >> 8);
  put32(p + 16, 0);
  s.acked = s.ack;
  s.seq += size;
  submit(packet, TCP, TCP_HEADER + size);
}

void Phone::flush(Stream &s) {
  while (!s.out.empty()) {
    ssize_t n = send(s.sock, s.out.data(), s.out.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
    if (n < 0) {
      if (errno == EINTR) continue;
      if (errno != EAGAIN) s.closed = true;
      return;
    }
    s.out.erase(0, n);
  }
}

void Phone::pump(uint16_t port, Stream &s) {
  while (s.open && !s.closed && !gone && in_flight < IN_FLIGHT && s.room() > 0) {
    Packet *packet = take();
    ssize_t n = recv(s.sock, packet->data + HEADERS, std::min(CHUNK, s.room()), MSG_DONTWAIT);
    if (n > 0) {
      sendTcp(port, s, ACK, packet, n);
      continue;
    }
    const int err = errno;
    idle.push_back(packet);
    if (n < 0 && err == EINTR) continue;
    if (n == 0 || err != EAGAIN) s.closed = true;
    break;
  }
}

void Phone::acceptClient() {
  int sock = accept4(server, nullptr, nullptr, SOCK_CLOEXEC | SOCK_NONBLOCK);
  if (sock < 0) return;
  int on = 1;
  setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &on, sizeof(on));

  while (next_port == 0 || streams.count(next_port)) next_port++;
  const uint16_t port = next_port++;
  Stream &s = streams[port];
  s.sock = sock;
  s.progress = now();
  sendTcp(port, s, SYN);
}

void Phone::step() {
  std::vector<pollfd> fds = usb_fds;
  if (server >= 0) fds.push_back({server, POLLIN, 0});
  const size_t first = fds.size();
  std::vector<uint16_t> ports;
  for (auto &[port, s] : streams) {
    const bool sending = s.open && in_flight < IN_FLIGHT && s.room() > 0;
    fds.push_back({s.sock, (short)((sending ? POLLIN : 0) | (s.out.empty() ? 0 : POLLOUT)), 0});
    ports.push_back(port);
  }
  if (poll(fds.data(), fds.size(), POLL_TIMEOUT) < 0 && errno != EINTR) {
    lost(std::string("poll failed: ") + strerror(errno));
    return;
  }

  timeval tv = {};
  if (int err = libusb_handle_events_timeout_completed(context, &tv, nullptr); err != 0 && err != LIBUSB_ERROR_INTERRUPTED) {
    lost(std::string("usb events failed: ") + libusb_error_name(err));
  }
  if (gone) return;

  if (server >= 0 && (fds[first - 1].revents & POLLIN)) acceptClient();
  for (size_t i = 0; i < ports.size(); i++) {
    if (fds[first + i].revents & (POLLERR | POLLHUP | POLLNVAL)) streams[ports[i]].closed = true;
  }

  const double t = now();
  for (auto it = streams.begin(); it != streams.end();) {
    auto &[port, s] = *it;
    if (!s.closed) flush(s);
    pump(port, s);
    if (s.open && s.room() > 0) s.progress = t;
    if (!s.closed && t - s.progress > (s.open ? STALL_TIMEOUT : CONNECT_TIMEOUT)) s.closed = true;
    if (s.closed) {
      if (!gone) sendTcp(port, s, RST);
      close(s.sock);
      it = streams.erase(it);
    } else {
      ++it;
    }
  }
}

bool Phone::start() {
  const libusb_pollfd **list = libusb_get_pollfds(context);
  for (int i = 0; list != nullptr && list[i] != nullptr; i++) usb_fds.push_back({list[i]->fd, list[i]->events, 0});
  libusb_free_pollfds(list);

  for (int i = 0; i < READS; i++) {
    libusb_transfer *transfer = libusb_alloc_transfer(0);
    reads.push_back(transfer);
    libusb_fill_bulk_transfer(transfer, handle, mux.ep_in, &read_buffers[i * READ_SIZE], READ_SIZE, read, this, 0);
    if (int err = libusb_submit_transfer(transfer); err != 0) {
      lost(std::string("read failed: ") + libusb_error_name(err));
      return false;
    }
    reading++;
  }

  Packet *hello = take();
  put32(hello->data + MUX_HEADER, 2);
  put32(hello->data + MUX_HEADER + 4, 0);
  put32(hello->data + MUX_HEADER + 8, 0);
  submit(hello, VERSION, 12);
  const double end = now() + HANDSHAKE_TIMEOUT;
  while (version == 0 && !gone && !do_exit && now() < end) step();
  if (version == 0) {
    if (!do_exit) lost("no answer");
    return false;
  }

  server = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  int on = 1;
  setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
  sockaddr_in address = {};
  address.sin_family = AF_INET;
  address.sin_port = htons(LOCAL_PORT);
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  if (bind(server, (sockaddr *)&address, sizeof(address)) != 0 || listen(server, 8) != 0) {
    lost(std::string("listen failed: ") + strerror(errno));
    return false;
  }
  return !gone;
}

void Phone::run() {
  while (!gone && !do_exit) step();
}

bool iphone_plugged() {
  std::error_code ec;
  for (const auto &entry : std::filesystem::directory_iterator("/sys/bus/usb/devices", ec)) {
    if (util::strip(util::read_file(entry.path().string() + "/idVendor")) == "05ac") return true;
  }
  return false;
}

libusb_device_handle *open_iphone(libusb_context *context, std::string &problem) {
  libusb_device **devices = nullptr;
  libusb_device_handle *handle = nullptr;
  const ssize_t count = libusb_get_device_list(context, &devices);
  for (ssize_t i = 0; i < count; i++) {
    libusb_device_descriptor d;
    if (libusb_get_device_descriptor(devices[i], &d) != 0) continue;
    if (d.idVendor != APPLE || d.idProduct < FIRST_PRODUCT || d.idProduct > LAST_PRODUCT) continue;
    if (int err = libusb_open(devices[i], &handle); err != 0) {
      problem = std::string("open failed: ") + libusb_error_name(err);
      handle = nullptr;
    }
    break;
  }
  if (count >= 0) libusb_free_device_list(devices, 1);
  return handle;
}

// the multiplexer in the current configuration, or else in the last one that has it
bool find_mux(libusb_device_handle *handle, Mux &mux, std::string &problem) {
  libusb_device *device = libusb_get_device(handle);
  libusb_device_descriptor d;
  int current = 0;
  libusb_get_configuration(handle, &current);
  if (libusb_get_device_descriptor(device, &d) != 0) return false;

  for (int i = 0; i < d.bNumConfigurations; i++) {
    libusb_config_descriptor *config;
    if (libusb_get_config_descriptor(device, i, &config) != 0) continue;
    for (int j = 0; j < config->bNumInterfaces; j++) {
      for (int k = 0; k < config->interface[j].num_altsetting; k++) {
        const auto &setting = config->interface[j].altsetting[k];
        if (setting.bInterfaceClass != 255 || setting.bInterfaceSubClass != 254 || setting.bInterfaceProtocol != 2) continue;
        if (mux.configuration == current && current != 0) continue;
        if (config->bConfigurationValue != current && config->bConfigurationValue < mux.configuration) continue;
        mux = {config->bConfigurationValue, setting.bInterfaceNumber};
        for (int e = 0; e < setting.bNumEndpoints; e++) {
          const uint8_t address = setting.endpoint[e].bEndpointAddress;
          (address & LIBUSB_ENDPOINT_IN ? mux.ep_in : mux.ep_out) = address;
        }
      }
    }
    libusb_free_config_descriptor(config);
  }
  if (mux.ep_in == 0 || mux.ep_out == 0) {
    problem = "no multiplexer interface";
    return false;
  }
  int err = mux.configuration != current ? libusb_set_configuration(handle, mux.configuration) : 0;
  if (err == 0) err = libusb_claim_interface(handle, mux.interface);
  if (err != 0) problem = std::string("claim failed: ") + libusb_error_name(err);
  return err == 0;
}

// why it could not connect, or nothing
std::string serve(uint16_t app_port) {
  libusb_context *context = nullptr;
  if (int err = libusb_init(&context); err != 0) return std::string("libusb: ") + libusb_error_name(err);

  std::string problem;
  if (libusb_device_handle *handle = open_iphone(context, problem); handle != nullptr) {
    Mux mux;
    if (find_mux(handle, mux, problem)) {
      Phone phone(context, handle, mux, app_port);
      if (phone.start()) {
        LOGW("iphone link: connected, usb speed %d", libusb_get_device_speed(libusb_get_device(handle)));
        phone.run();
      }
    }
    libusb_close(handle);
  }
  libusb_exit(context);
  return problem;
}

uint16_t app_port_from(const std::string &address) {
  const size_t colon = address.find(':');
  if (colon == std::string::npos) return DEFAULT_APP_PORT;
  const std::string port = address.substr(colon + 1);
  if (port.empty() || port.size() > 5 || !std::all_of(port.begin(), port.end(), ::isdigit)) return DEFAULT_APP_PORT;
  return std::stoi(port);
}

}  // namespace

int main() {
  if (util::set_realtime_priority(51) != 0 || util::set_core_affinity({5}) != 0) {
    LOGE("iphone link: no realtime priority: %s", strerror(errno));
  }

  const uint16_t app_port = app_port_from(Params().get("JetlinkAddress"));
  std::string reported;
  while (!do_exit) {
    if (iphone_plugged()) {
      const std::string problem = serve(app_port);
      if (!problem.empty() && problem != reported) LOGW("iphone link: %s", problem.c_str());
      reported = problem;
    }
    if (!do_exit) util::sleep_for(1000);
  }
  return 0;
}
