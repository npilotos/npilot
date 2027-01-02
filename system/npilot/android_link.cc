// TCP connections to an Android phone on a USB cable.
//
// This device is the USB host, for the panda and the hub, so the phone is reached the way a computer reaches it: over adb,
// which opens a TCP port on the phone for its host. USB debugging has to be on, and the phone asks once whether to trust
// this device. While the phone is connected, a port on the loopback leads to the Jetlink app's port on it, as for an iPhone.

#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <libusb-1.0/libusb.h>
#include <openssl/bn.h>
#include <openssl/core_names.h>
#include <openssl/evp.h>
#include <openssl/pem.h>
#include <openssl/rsa.h>

#include "common/params.h"
#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"
#include "system/hardware/hw.h"
#include "system/npilot/wired_link.h"

namespace {

constexpr uint16_t LOCAL_PORT = 5598;  // the same as in iphone_link.cc
constexpr uint16_t DEFAULT_APP_PORT = 5599;

constexpr uint32_t CNXN = 0x4e584e43, AUTH = 0x48545541, OPEN = 0x4e45504f, OKAY = 0x59414b4f, CLSE = 0x45534c43, WRTE = 0x45545257;
constexpr uint32_t AUTH_TOKEN = 1, AUTH_SIGNATURE = 2, AUTH_PUBLIC_KEY = 3;
constexpr uint32_t VERSION = 0x01000001;  // the first without checksums
constexpr uint32_t MAX_PAYLOAD = 1 << 20;
constexpr int KEY_BYTES = 256;

constexpr int CHUNK = 1 << 19;  // more than a whole frame: without delayed_ack each packet waits for the one before it
constexpr int IN_FLIGHT = 8;
constexpr int READS = 4;
constexpr int READ_SIZE = 16384;
constexpr uint32_t WINDOW = 1 << 20;
constexpr unsigned int SEND_TIMEOUT = 1000, DRAIN_TIMEOUT = 50;  // ms
constexpr double HANDSHAKE_TIMEOUT = 3.0, CONNECT_TIMEOUT = 2.0, STALL_TIMEOUT = 2.0;
constexpr int POLL_TIMEOUT = 250;  // ms

double now() { return nanos_since_boot() * 1e-9; }

struct Header {
  uint32_t command, arg0, arg1, size, checksum, magic;
};
static_assert(sizeof(Header) == 24);

// *** the key the phone trusts ***

using Key = std::unique_ptr<EVP_PKEY, decltype(&EVP_PKEY_free)>;

Key load_key() {
  const std::string path = Path::comma_home() + "/adbkey";
  Key key(nullptr, EVP_PKEY_free);
  if (FILE *f = fopen(path.c_str(), "re")) {
    key.reset(PEM_read_PrivateKey(f, nullptr, nullptr, nullptr));
    fclose(f);
  }
  if (key != nullptr && EVP_PKEY_get_size(key.get()) == KEY_BYTES) return key;

  key.reset(EVP_RSA_gen(KEY_BYTES * 8));
  const std::string fresh = path + ".new";
  const int fd = open(fresh.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0600);
  FILE *f = fd >= 0 ? fdopen(fd, "w") : nullptr;
  bool saved = f != nullptr && key != nullptr && PEM_write_PrivateKey(f, key.get(), nullptr, nullptr, 0, nullptr, nullptr) == 1;
  if (f != nullptr) {
    saved = fflush(f) == 0 && fsync(fd) == 0 && saved;
    saved = fclose(f) == 0 && saved;
  }
  if (!saved || rename(fresh.c_str(), path.c_str()) != 0) LOGE("android link: key not saved: %s", strerror(errno));
  return key;
}

std::string sign(EVP_PKEY *key, const std::string &token) {
  std::unique_ptr<EVP_PKEY_CTX, decltype(&EVP_PKEY_CTX_free)> ctx(EVP_PKEY_CTX_new(key, nullptr), EVP_PKEY_CTX_free);
  std::string out(KEY_BYTES, '\0');
  size_t size = out.size();
  const bool ok = ctx != nullptr && EVP_PKEY_sign_init(ctx.get()) == 1 &&
                  EVP_PKEY_CTX_set_rsa_padding(ctx.get(), RSA_PKCS1_PADDING) == 1 &&
                  EVP_PKEY_CTX_set_signature_md(ctx.get(), EVP_sha1()) == 1 &&
                  EVP_PKEY_sign(ctx.get(), (uint8_t *)out.data(), &size, (const uint8_t *)token.data(), token.size()) == 1;
  return ok ? out : "";
}

// Android's own format: the modulus with the numbers for Montgomery multiplication
std::string public_key(EVP_PKEY *key) {
  struct {
    uint32_t words = KEY_BYTES / 4, n0inv;
    uint8_t n[KEY_BYTES], rr[KEY_BYTES];
    uint32_t exponent = RSA_F4;
  } out;

  BIGNUM *n = nullptr;
  if (EVP_PKEY_get_bn_param(key, OSSL_PKEY_PARAM_RSA_N, &n) != 1) return "";
  BN_CTX *ctx = BN_CTX_new();
  BIGNUM *r = BN_new(), *t = BN_new();
  BN_set_bit(r, 32);
  BN_mod(t, n, r, ctx);
  BN_mod_inverse(t, t, r, ctx);
  BN_sub(t, r, t);
  out.n0inv = BN_get_word(t);
  BN_zero(r);
  BN_set_bit(r, KEY_BYTES * 8);
  BN_mod_sqr(t, r, n, ctx);
  const bool ok = BN_bn2lebinpad(n, out.n, KEY_BYTES) == KEY_BYTES && BN_bn2lebinpad(t, out.rr, KEY_BYTES) == KEY_BYTES;
  for (BIGNUM *b : {n, r, t}) BN_free(b);
  BN_CTX_free(ctx);
  if (!ok) return "";

  std::string text((sizeof(out) + 2) / 3 * 4 + 1, '\0');
  text.resize(EVP_EncodeBlock((uint8_t *)text.data(), (const uint8_t *)&out, sizeof(out)));
  return text + " npilot@npilot";
}

uint16_t app_port_from_params() {
  const std::string address = Params().get("JetlinkAddress");
  const size_t colon = address.find(':');
  const std::string port = colon == std::string::npos ? "" : address.substr(colon + 1);
  if (port.empty() || port.size() > 5 || !std::all_of(port.begin(), port.end(), ::isdigit)) return DEFAULT_APP_PORT;
  return std::stoi(port);
}

int listen_locally() {
  const int sock = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  const int on = 1;
  setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
  const sockaddr_in address = {.sin_family = AF_INET, .sin_port = htons(LOCAL_PORT), .sin_addr = {htonl(INADDR_LOOPBACK)}};
  if (bind(sock, (const sockaddr *)&address, sizeof(address)) == 0 && listen(sock, 8) == 0) return sock;
  const int err = errno;
  close(sock);
  errno = err;
  return -1;
}

// *** the phone ***

struct Stream {
  int sock = -1;
  uint32_t remote = 0;  // the phone's number for it, once open
  int64_t credit = 0;   // what the phone takes before its next OKAY
  uint32_t owed = 0;    // received, not acknowledged
  bool closed = false;
  double progress = 0;  // when it was last able to send, or for a new one when it was made
  std::string out;
};

struct Endpoints {
  int interface = 0;
  uint8_t out = 0, in = 0;
};

class Phone {
 public:
  Phone(libusb_context *context, libusb_device_handle *handle, const Endpoints &ep, EVP_PKEY *key, uint16_t app_port,
        const std::atomic<bool> &stop)
      : context(context), handle(handle), ep(ep), key(key), app_port(app_port), stop(stop) {}
  ~Phone();
  bool start();
  void run();

  std::string problem;

 private:
  struct Packet {
    Phone *phone;
    libusb_transfer *header_transfer, *data_transfer;
    Header header;
    std::unique_ptr<uint8_t[]> data;
    int pending = 0;
  };

  Packet *take();
  void submit(Packet *packet, uint32_t command, uint32_t arg0, uint32_t arg1, int size);
  void transmit(Packet *packet, libusb_transfer *transfer, uint8_t *data, int size);
  void send(uint32_t command, uint32_t arg0, uint32_t arg1, const std::string &data = "");
  void received(const uint8_t *data, int size);
  void receivedPacket(const Header &h, const char *data);
  void authenticate(const std::string &token);
  void step();
  void acceptClient();
  void pump(uint32_t id, Stream &s);
  void flush(uint32_t id, Stream &s);
  void lost(const std::string &reason);
  static void sent(libusb_transfer *transfer);
  static void read(libusb_transfer *transfer);

  libusb_context *context;
  libusb_device_handle *handle;
  Endpoints ep;
  EVP_PKEY *key;
  uint16_t app_port;
  const std::atomic<bool> &stop;
  bool online = false, signature_sent = false, key_sent = false, delayed_ack = false, gone = false;
  uint32_t version = 0, max_payload = 4096, next_id = 1;
  int server = -1, in_flight = 0, reading = 0;
  std::map<uint32_t, Stream> streams;
  std::vector<std::unique_ptr<Packet>> packets;
  std::vector<Packet *> idle;
  std::vector<libusb_transfer *> reads;
  std::vector<uint8_t> read_buffers = std::vector<uint8_t>(READS * READ_SIZE);
  std::vector<uint8_t> pending;
  std::vector<pollfd> usb_fds;
};

Phone::~Phone() {
  for (auto &[id, s] : streams) {
    if (!gone && s.remote != 0) send(CLSE, id, s.remote);
    close(s.sock);
  }
  streams.clear();
  if (server >= 0) close(server);

  const double end = now() + STALL_TIMEOUT;
  timeval tv = {.tv_sec = 0, .tv_usec = 50000};
  while (in_flight > 0 && !gone && now() < end) libusb_handle_events_timeout_completed(context, &tv, nullptr);
  gone = true;
  for (auto &p : packets) {
    libusb_cancel_transfer(p->header_transfer);
    libusb_cancel_transfer(p->data_transfer);
  }
  for (auto *t : reads) libusb_cancel_transfer(t);
  while (in_flight > 0 || reading > 0) libusb_handle_events_timeout_completed(context, &tv, nullptr);
  for (auto &p : packets) {
    libusb_free_transfer(p->header_transfer);
    libusb_free_transfer(p->data_transfer);
  }
  for (auto *t : reads) libusb_free_transfer(t);
  libusb_release_interface(handle, ep.interface);
}

void Phone::lost(const std::string &reason) {
  if (!gone) problem = reason;
  gone = true;
}

Phone::Packet *Phone::take() {
  if (idle.empty()) {
    auto packet = std::make_unique<Packet>();
    packet->phone = this;
    packet->header_transfer = libusb_alloc_transfer(0);
    packet->data_transfer = libusb_alloc_transfer(0);
    packet->data.reset(new uint8_t[CHUNK]);
    idle.push_back(packet.get());
    packets.push_back(std::move(packet));
  }
  Packet *packet = idle.back();
  idle.pop_back();
  return packet;
}

void Phone::transmit(Packet *packet, libusb_transfer *transfer, uint8_t *data, int size) {
  libusb_fill_bulk_transfer(transfer, handle, ep.out, data, size, sent, packet, SEND_TIMEOUT);
  transfer->flags = LIBUSB_TRANSFER_ADD_ZERO_PACKET;
  const int err = gone ? LIBUSB_ERROR_NO_DEVICE : libusb_submit_transfer(transfer);
  if (err != 0) {
    lost(std::string("send failed: ") + libusb_error_name(err));
    return;
  }
  packet->pending++;
  in_flight++;
}

void Phone::submit(Packet *packet, uint32_t command, uint32_t arg0, uint32_t arg1, int size) {
  Header &h = packet->header;
  h = {command, arg0, arg1, (uint32_t)size, 0, ~command};
  if (version < VERSION) {
    for (int i = 0; i < size; i++) h.checksum += packet->data[i];
  }
  transmit(packet, packet->header_transfer, (uint8_t *)&h, sizeof(h));
  if (size > 0) transmit(packet, packet->data_transfer, packet->data.get(), size);
  if (packet->pending == 0) idle.push_back(packet);
}

void Phone::send(uint32_t command, uint32_t arg0, uint32_t arg1, const std::string &data) {
  Packet *packet = take();
  memcpy(packet->data.get(), data.data(), data.size());
  submit(packet, command, arg0, arg1, data.size());
}

void Phone::sent(libusb_transfer *transfer) {
  Packet *packet = (Packet *)transfer->user_data;
  Phone *phone = packet->phone;
  phone->in_flight--;
  if (--packet->pending == 0) phone->idle.push_back(packet);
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
  while (pending.size() - at >= sizeof(Header)) {
    Header h;
    memcpy(&h, pending.data() + at, sizeof(h));
    if (h.magic != ~h.command || h.size > MAX_PAYLOAD) {
      lost("bad packet");
      return;
    }
    if (pending.size() - at - sizeof(h) < h.size) break;
    receivedPacket(h, (const char *)pending.data() + at + sizeof(h));
    at += sizeof(h) + h.size;
  }
  pending.erase(pending.begin(), pending.begin() + at);
}

void Phone::receivedPacket(const Header &h, const char *data) {
  if (h.command == AUTH && h.arg0 == AUTH_TOKEN) {
    authenticate(std::string(data, h.size));
    return;
  }
  if (h.command == CNXN) {
    if (online) {
      lost("the phone started over");
      return;
    }
    online = true;
    version = h.arg0;
    max_payload = std::min<uint32_t>(h.arg1, CHUNK);
    delayed_ack = std::string(data, h.size).find("delayed_ack") != std::string::npos;
    return;
  }

  if (!online) return;
  auto it = streams.find(h.arg1);
  if (it == streams.end()) {
    if (h.command == OKAY) send(CLSE, h.arg1, h.arg0);  // open only now, and nobody waits for it any more
    return;
  }
  auto &[id, s] = *it;
  if (h.command == OKAY) {
    s.remote = h.arg0;
    int32_t acked = 0;
    if (h.size == sizeof(acked)) memcpy(&acked, data, sizeof(acked));
    s.credit = delayed_ack ? s.credit + acked : max_payload;
  } else if (h.command == WRTE) {
    s.out.append(data, h.size);
    s.owed += h.size;
    flush(id, s);
  } else if (h.command == CLSE) {
    s.remote = 0;
    s.closed = true;
  }
}

// The phone sends a token again when it does not know the key that signed the last one. It then asks its user.
void Phone::authenticate(const std::string &token) {
  if (key_sent) return;
  const std::string answer = key == nullptr ? "" : signature_sent ? public_key(key) : sign(key, token);
  if (answer.empty()) {
    lost("no key");
  } else if (!signature_sent) {
    signature_sent = true;
    send(AUTH, AUTH_SIGNATURE, 0, answer);
  } else {
    key_sent = true;
    LOGW("android link: waiting for the phone to allow USB debugging");
    send(AUTH, AUTH_PUBLIC_KEY, 0, answer + '\0');
  }
}

void Phone::flush(uint32_t id, Stream &s) {
  while (!s.out.empty()) {
    ssize_t n = ::send(s.sock, s.out.data(), s.out.size(), MSG_DONTWAIT | MSG_NOSIGNAL);
    if (n < 0) {
      if (errno == EINTR) continue;
      if (errno != EAGAIN) s.closed = true;
      return;
    }
    s.out.erase(0, n);
  }
  if (s.owed > 0 && !s.closed) {
    send(OKAY, id, s.remote, delayed_ack ? std::string((const char *)&s.owed, sizeof(s.owed)) : "");
    s.owed = 0;
  }
}

void Phone::pump(uint32_t id, Stream &s) {
  while (!s.closed && !gone && in_flight < IN_FLIGHT && s.credit > 0) {
    Packet *packet = take();
    ssize_t n = recv(s.sock, packet->data.get(), std::min<int64_t>(max_payload, s.credit), MSG_DONTWAIT);
    if (n > 0) {
      s.credit = delayed_ack ? s.credit - n : 0;
      submit(packet, WRTE, id, s.remote, n);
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

  const uint32_t id = next_id++;
  Stream &s = streams[id];
  s.sock = sock;
  s.progress = now();
  send(OPEN, id, delayed_ack ? WINDOW : 0, "tcp:" + std::to_string(app_port) + '\0');
}

void Phone::step() {
  std::vector<pollfd> fds = usb_fds;
  if (server >= 0) fds.push_back({server, POLLIN, 0});
  const size_t first = fds.size();
  std::vector<uint32_t> ids;
  for (auto &[id, s] : streams) {
    const bool sending = in_flight < IN_FLIGHT && s.credit > 0;
    fds.push_back({s.sock, (short)((sending ? POLLIN : 0) | (s.out.empty() ? 0 : POLLOUT)), 0});
    ids.push_back(id);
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
  for (size_t i = 0; i < ids.size(); i++) {
    if (fds[first + i].revents & (POLLERR | POLLHUP | POLLNVAL)) streams[ids[i]].closed = true;
  }

  const double t = now();
  for (auto it = streams.begin(); it != streams.end();) {
    auto &[id, s] = *it;
    if (!s.closed || !s.out.empty()) flush(id, s);
    pump(id, s);
    if (s.credit > 0) s.progress = t;
    if (!s.closed && t - s.progress > (s.remote != 0 ? STALL_TIMEOUT : CONNECT_TIMEOUT)) s.closed = true;
    if (s.closed) {
      if (!gone && s.remote != 0) send(CLSE, id, s.remote);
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

  libusb_clear_halt(handle, ep.in);
  libusb_clear_halt(handle, ep.out);
  // What an earlier connection left unread goes first: the answer to an old token would be refused, and the user asked again.
  const double drained = now() + HANDSHAKE_TIMEOUT;
  int size = 0;
  while (!stop && now() < drained && libusb_bulk_transfer(handle, ep.in, read_buffers.data(), READ_SIZE, &size, DRAIN_TIMEOUT) == 0) {}
  for (int i = 0; i < READS; i++) {
    libusb_transfer *transfer = libusb_alloc_transfer(0);
    reads.push_back(transfer);
    libusb_fill_bulk_transfer(transfer, handle, ep.in, &read_buffers[i * READ_SIZE], READ_SIZE, read, this, 0);
    if (int err = libusb_submit_transfer(transfer); err != 0) {
      lost(std::string("read failed: ") + libusb_error_name(err));
      return false;
    }
    reading++;
  }

  send(CNXN, VERSION, MAX_PAYLOAD, "host::features=delayed_ack");
  const double end = now() + HANDSHAKE_TIMEOUT;
  while (!online && !gone && !stop && (key_sent || now() < end)) step();
  if (!online) {
    if (!stop) lost("no answer");
    return false;
  }

  server = listen_locally();
  if (server < 0) lost(std::string("listen failed: ") + strerror(errno));
  return !gone;
}

void Phone::run() {
  while (!gone && !stop) step();
}

bool find_adb(libusb_device *device, Endpoints &ep) {
  libusb_config_descriptor *config;
  if (libusb_get_active_config_descriptor(device, &config) != 0) return false;
  bool found = false;
  for (int i = 0; i < config->bNumInterfaces && !found; i++) {
    if (config->interface[i].num_altsetting < 1) continue;
    const auto &setting = config->interface[i].altsetting[0];
    if (setting.bInterfaceClass != 0xff || setting.bInterfaceSubClass != 0x42 || setting.bInterfaceProtocol != 1) continue;
    ep = {setting.bInterfaceNumber};
    for (int e = 0; e < setting.bNumEndpoints; e++) {
      if ((setting.endpoint[e].bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) != LIBUSB_TRANSFER_TYPE_BULK) continue;
      const uint8_t address = setting.endpoint[e].bEndpointAddress;
      (address & LIBUSB_ENDPOINT_IN ? ep.in : ep.out) = address;
    }
    found = ep.in != 0 && ep.out != 0;
  }
  libusb_free_config_descriptor(config);
  return found;
}

libusb_device_handle *open_android(libusb_context *context, Endpoints &ep, std::string &problem) {
  libusb_device **devices = nullptr;
  libusb_device_handle *handle = nullptr;
  const ssize_t count = libusb_get_device_list(context, &devices);
  for (ssize_t i = 0; i < count; i++) {
    if (!find_adb(devices[i], ep)) continue;
    int err = libusb_open(devices[i], &handle);
    if (err != 0) handle = nullptr;
    if (err == 0 && (err = libusb_claim_interface(handle, ep.interface)) != 0) {
      libusb_close(handle);
      handle = nullptr;
    }
    if (err != 0) problem = std::string("open failed: ") + libusb_error_name(err);
    break;
  }
  if (count >= 0) libusb_free_device_list(devices, 1);
  return handle;
}

}  // namespace

std::string android_link(const std::atomic<bool> &stop) {
  const Key key = load_key();  // the first time it is made, which takes too long for a realtime priority
  if (util::set_realtime_priority(51) != 0 || util::set_core_affinity({5}) != 0) {
    LOGE("android link: no realtime priority: %s", strerror(errno));
  }

  libusb_context *context = nullptr;
  if (int err = libusb_init(&context); err != 0) return std::string("libusb: ") + libusb_error_name(err);

  std::string problem;
  Endpoints ep;
  if (libusb_device_handle *handle = open_android(context, ep, problem); handle != nullptr) {
    {
      Phone phone(context, handle, ep, key.get(), app_port_from_params(), stop);
      if (phone.start()) {
        LOGW("android link: connected, usb speed %d", libusb_get_device_speed(libusb_get_device(handle)));
        phone.run();
      }
      problem = phone.problem;
    }
    libusb_close(handle);
  }
  libusb_exit(context);
  return problem;
}
