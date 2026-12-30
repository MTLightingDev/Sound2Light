#include "eossynckit/discovery.h"

#include "address_choice.h"
#include "slp_questions.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <tuple>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace eossynckit {
namespace {

void u16(std::string& s, size_t v) { s += char(v >> 8); s += char(v); }
void str(std::string& s, const std::string& t) { u16(s, t.size()); s += t; }

struct In
{
  const std::string& s;
  size_t at = 0;
  bool ok = true;
  size_t n(int bytes)
  {
    size_t v = 0;
    for (; bytes > 0; bytes--)
      v = v << 8 | (at < s.size() ? static_cast<unsigned char>(s[at]) : (ok = false, 0)), at++;
    return v;
  }
  std::string text(size_t len)
  {
    if (at + len > s.size())
      return ok = false, "";
    at += len;
    return s.substr(at - len, len);
  }
};

// Moves past the header; false if this is not the wanted answer.
bool header(In& in, int function, unsigned short xid)
{
  const bool v2 = in.n(1) == 2 && in.n(1) == size_t(function);
  in.n(3), in.n(2), in.n(3);
  const bool mine = in.n(2) == xid;
  in.text(in.n(2));
  return v2 && mine && in.ok && in.n(2) == 0;  // error code
}

// An address written the usual way: not "010.0.0.1", which some systems read as 8.0.0.1.
std::optional<uint32_t> parseAddress(const std::string& ip)
{
  in_addr a{};
  char text[INET_ADDRSTRLEN] = "";
  if (inet_pton(AF_INET, ip.c_str(), &a) != 1 || !inet_ntop(AF_INET, &a, text, sizeof text) || ip != text)
    return std::nullopt;
  return ntohl(a.s_addr);
}

// Whether a console can have this address.
bool isUsable(const std::string& ip, bool loopback)
{
  const auto a = parseAddress(ip);
  if (!a)
    return false;
  const uint32_t first = *a >> 24;
  return first != 0 && first < 224 && (first != 127 || loopback);  // from 224: multicast, reserved and broadcast
}

bool isIn(uint32_t a, const Network& network)
{
  const auto n = parseAddress(network.address);
  return n && network.prefix > 0 && network.prefix <= 32 && (a ^ *n) >> (32 - network.prefix) == 0;  // 0 would be the whole internet
}

}  // namespace

std::string slpRequest(int function, unsigned short xid, const std::string& what, bool multicast)
{
  std::string body;
  str(body, "");         // previous responders
  str(body, what);       // service type, or the service's address
  str(body, "ACN-DEFAULT");  // Eos registers in this scope only
  str(body, "");         // predicate, or the attributes wanted (all)
  str(body, "");         // security
  std::string s;
  s += char(2);
  s += char(function);
  const size_t len = 16 + body.size();
  s += char(len >> 16);
  u16(s, len);
  u16(s, multicast ? 0x2000 : 0);
  s += std::string(3, '\0');
  u16(s, xid);
  str(s, "en");
  return s + body;
}

std::vector<std::string> slpServices(const std::string& reply, unsigned short xid)
{
  In in{reply};
  std::vector<std::string> out;
  if (!header(in, 2, xid))
    return out;
  for (size_t left = in.n(2); left && in.ok; left--)
  {
    in.n(3);
    const std::string url = in.text(in.n(2));
    for (size_t auth = in.n(1); auth && in.ok; auth--)
    {
      in.n(2);
      const size_t len = in.n(2);
      in.text(len >= 4 ? len - 4 : 0);
    }
    if (in.ok)
      out.push_back(url);
  }
  return out;
}

std::string slpAttributes(const std::string& reply, unsigned short xid)
{
  In in{reply};
  if (!header(in, 7, xid))
    return "";
  const std::string a = in.text(in.n(2));
  return in.ok ? a : "";
}

std::string slpAttribute(const std::string& all, const std::string& name)
{
  const std::string key = "(" + name + "=";
  const size_t a = all.find(key);
  if (a == std::string::npos)
    return "";
  const size_t b = all.find(')', a);
  std::string out, in = all.substr(a + key.size(), b == std::string::npos ? b : b - a - key.size());
  for (size_t i = 0; i < in.size(); i++)  // "\2c" is a comma
    if (in[i] == '\\' && i + 2 < in.size() && isxdigit(static_cast<unsigned char>(in[i + 1])) && isxdigit(static_cast<unsigned char>(in[i + 2])))
      out += char(std::stoi(in.substr(i + 1, 2), nullptr, 16)), i += 2;
    else
      out += in[i];
  return out;
}

std::string cleanText(const std::string& text)
{
  std::string out;
  for (size_t i = 0; i < text.size();)
  {
    const auto byte = [&](size_t at) { return at < text.size() ? static_cast<unsigned char>(text[at]) : 0u; };
    const unsigned first = byte(i);
    const size_t length = first < 0x80 ? 1 : first >= 0xC2 && first < 0xE0 ? 2 : first >= 0xE0 && first < 0xF0 ? 3 : first >= 0xF0 && first < 0xF5 ? 4 : 0;
    // The second byte has a smaller range after some first ones: no needlessly long forms, surrogates, or past U+10FFFF
    const unsigned low = first == 0xE0 ? 0xA0 : first == 0xF0 ? 0x90 : 0x80, high = first == 0xED ? 0x9F : first == 0xF4 ? 0x8F : 0xBF;
    size_t good = 1;
    while (good < length && byte(i + good) >= (good == 1 ? low : 0x80) && byte(i + good) <= (good == 1 ? high : 0xBF))
      good++;
    if (good != length)
    {
      out += "\xEF\xBF\xBD";  // U+FFFD, once for what could have been one character
      i += good;
      continue;
    }
    uint32_t c = length == 1 ? first : first & (0x7F >> length);
    for (size_t k = 1; k < length; k++)
      c = c << 6 | (byte(i + k) & 0x3F);
    if (c < 0x20 || (c >= 0x7F && c < 0xA0) || c == 0x2028 || c == 0x2029)
      out += ' ';  // control characters, and line and paragraph separators
    else if (c != 0xFEFF && c != 0x061C && c != 0x200E && c != 0x200F && !(c >= 0x202A && c <= 0x202E) && !(c >= 0x2066 && c <= 0x2069))
      out.append(text, i, length);  // the rest are the byte order mark and all that control direction
    i += length;
  }
  return out;
}

std::vector<FoundConsole> consolesFrom(const std::vector<std::string>& replies, const std::vector<std::string>& sources, const std::vector<Network>& own,
                                       size_t maxAddresses)
{
  maxAddresses = std::max<size_t>(maxAddresses, 1);
  std::vector<FoundConsole> out;
  struct Show { std::string name, show; std::vector<std::string> ips, senders; };
  std::vector<Show> shows;
  // The same answer often comes from several consoles in a session, or from one on two networks
  std::vector<std::pair<std::string, std::vector<std::string>>> answers;  // attributes, senders
  std::map<std::string, size_t> places;
  for (size_t r = 0; r < replies.size(); r++)
  {
    const auto [place, isNew] = places.try_emplace(replies[r], answers.size());
    if (isNew)
      answers.push_back({replies[r], {}});
    auto& senders = answers[place->second].second;
    if (r < sources.size() && isUsable(sources[r], true) && std::find(senders.begin(), senders.end(), sources[r]) == senders.end())
      senders.push_back(sources[r]);
  }
  for (const auto& [a, senders] : answers)
  {
    const std::string kind = slpAttribute(a, "acn-fctn"), dmp = slpAttribute(a, "csl-esta.dmp"), name = slpAttribute(a, "acn-uacn");
    auto ends = [&](const std::string& e) { return kind.size() > e.size() && kind.compare(kind.size() - e.size(), e.size(), e) == 0; };
    if (kind.rfind("ETC - ", 0) != 0)
      continue;
    // Only this computer can mean itself by a loopback address
    const bool local = std::any_of(senders.begin(), senders.end(), [](const auto& s) { return s.rfind("127.", 0) == 0; });
    std::vector<std::string> ips;  // a console on two networks gives both, in no useful order
    std::set<std::string> seen;
    size_t at = dmp.find("esta.sdt/");
    const bool gave = at != std::string::npos;
    for (; at != std::string::npos; at = dmp.find("esta.sdt/", at + 9))
      if (const std::string x = dmp.substr(at + 9, dmp.find_first_of(":;,", at + 9) - at - 9); isUsable(x, local) && seen.insert(x).second)
        ips.push_back(x);
    if (ips.size() > maxAddresses)
    {
      const auto rank = [&](const std::string& ip) {
        const auto x = parseAddress(ip);
        return std::any_of(own.begin(), own.end(), [&](const Network& n) { return isIn(*x, n); }) ? 0 : isWorthTrying(ip, own) ? 1 : 2;
      };
      std::vector<std::pair<int, std::string>> ranked;
      for (const auto& ip : ips)
        ranked.push_back({rank(ip), ip});
      std::stable_sort(ranked.begin(), ranked.end(), [](const auto& x, const auto& y) { return x.first < y.first; });
      ips.clear();
      for (size_t i = 0; i < maxAddresses; i++)
        ips.push_back(ranked[i].second);
    }
    if (!gave || (ips.empty() && senders.empty()))
      continue;
    const std::string ip = ips.empty() ? "" : ips.front();
    if (ends(" Console"))
    {
      const std::string model = kind.size() > 14 ? kind.substr(6, kind.size() - 14) : "";  // "ETC - Console" has none
      FoundConsole c{cleanText(name), cleanText(model), ip, cleanText(slpAttribute(a, "version")), "", ips, senders.empty() ? "" : senders.front(), senders};
      const auto same = std::find_if(out.begin(), out.end(), [&](const auto& o) { return o.name == c.name && o.ip == c.ip && o.model == c.model; });
      if (same == out.end())
        out.push_back(c);
      else
        for (const auto& x : c.senders)
          if (std::find(same->senders.begin(), same->senders.end(), x) == same->senders.end())
            same->senders.push_back(x);
    }
    else if (ends(" Host"))  // "<name> _1 : <show>_"
      if (const size_t p = name.find(" _"), q = name.find(" : ", p == std::string::npos ? 0 : p); p != std::string::npos && q != std::string::npos)
      {
        std::string show = name.substr(q + 3);
        if (!show.empty() && show.back() == '_')
          show.pop_back();
        shows.push_back({cleanText(name.substr(0, p)), cleanText(show), ips, senders});
      }
  }
  const auto common = [](const std::vector<std::string>& a, const std::vector<std::string>& b) {
    return std::any_of(a.begin(), a.end(), [&](const auto& x) { return std::find(b.begin(), b.end(), x) != b.end(); });
  };
  for (auto& c : out)
    for (const auto& s : shows)  // the two entries can list the same addresses in another order
      if (s.name == c.name && (common(s.ips, c.ips) || (s.ips.empty() && c.ips.empty() && common(s.senders, c.senders))))
        c.show = s.show;
  std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return std::tie(a.name, a.ip) < std::tie(b.name, b.ip); });
  return out;
}

#ifdef _WIN32
struct OwnAddress { in_addr address; int prefix; };
using Sock = SOCKET;
using ssize_t = int;
constexpr Sock kNoSock = INVALID_SOCKET;
static void closeSock(Sock s) { closesocket(s); }
static int waitFor(std::vector<pollfd>& p, int ms) { return WSAPoll(p.data(), ULONG(p.size()), ms); }
// The addresses of this computer's network adapters that are up, without loopback.
static std::vector<OwnAddress> networkAddresses()
{
  std::vector<OwnAddress> out;
  ULONG size = 32 * 1024;
  std::vector<unsigned char> buf;
  ULONG rc = ERROR_BUFFER_OVERFLOW;
  for (int i = 0; i < 3 && rc == ERROR_BUFFER_OVERFLOW; i++)  // it says how much room it needs
  {
    buf.resize(size);
    rc = GetAdaptersAddresses(AF_INET, GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER, nullptr,
                              reinterpret_cast<IP_ADAPTER_ADDRESSES*>(buf.data()), &size);
  }
  if (rc != NO_ERROR)
    return out;
  for (auto* a = reinterpret_cast<IP_ADAPTER_ADDRESSES*>(buf.data()); a; a = a->Next)
    if (a->OperStatus == IfOperStatusUp && a->IfType != IF_TYPE_SOFTWARE_LOOPBACK && !(a->Flags & IP_ADAPTER_NO_MULTICAST))
      for (auto* u = a->FirstUnicastAddress; u; u = u->Next)
        if (u->Address.lpSockaddr->sa_family == AF_INET)
          out.push_back({reinterpret_cast<sockaddr_in*>(u->Address.lpSockaddr)->sin_addr, u->OnLinkPrefixLength});
  return out;
}
#else
struct OwnAddress { in_addr address; int prefix; };
using Sock = int;
constexpr Sock kNoSock = -1;
static void closeSock(Sock s) { close(s); }
static int waitFor(std::vector<pollfd>& p, int ms) { return poll(p.data(), nfds_t(p.size()), ms); }
static std::vector<OwnAddress> networkAddresses()
{
  std::vector<OwnAddress> out;
  ifaddrs* all = nullptr;
  getifaddrs(&all);
  for (ifaddrs* i = all; i; i = i->ifa_next)
    if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && (i->ifa_flags & IFF_UP) && (i->ifa_flags & IFF_MULTICAST) &&
        !(i->ifa_flags & IFF_LOOPBACK))  // a multicast on loopback stalls the Mac's own SLP service; it is asked directly below
    {
      int prefix = i->ifa_netmask ? 0 : 32;
      if (i->ifa_netmask)
        for (uint32_t mask = ntohl(reinterpret_cast<sockaddr_in*>(i->ifa_netmask)->sin_addr.s_addr); mask & 0x80000000; mask <<= 1)
          prefix++;
      out.push_back({reinterpret_cast<sockaddr_in*>(i->ifa_addr)->sin_addr, prefix});
    }
  freeifaddrs(all);
  return out;
}
#endif

std::string searchNote(bool onNetwork, bool sent, bool answered)
{
#ifdef _WIN32
  const std::string allow = "check that Windows Firewall allows this app";
#elif defined(__APPLE__)
  const std::string allow = "allow this app in System Settings > Privacy & Security > Local Network, and in Network > Firewall";
#else
  const std::string allow = "check that this computer's firewall lets the answers through (UDP, from port 427)";
#endif
  if (!onNetwork)
    return "This computer is not connected to a network, so only consoles on this computer can be found.";
  if (!sent)
    return "Could not search the network. To find consoles, " + allow + ".";
  if (!answered)
    return "No other computer on the network answered. If a console is missing, type its address, or " + allow + ".";
  return "";
}

bool isWorthTrying(const std::string& ip, const std::vector<Network>& own)
{
  const auto a = parseAddress(ip);
  if (!a || !isUsable(ip, true))
    return false;
  const auto in = [&](const std::string& network, int prefix) { return isIn(*a, {network, prefix}); };
  // All that IANA lists as not globally reachable, apart from those that isUsable leaves out:
  // https://www.iana.org/assignments/iana-ipv4-special-registry
  static const Network kNotPublic[] = {
    {"10.0.0.0", 8}, {"172.16.0.0", 12}, {"192.168.0.0", 16},  // private
    {"100.64.0.0", 10}, {"127.0.0.0", 8}, {"169.254.0.0", 16},  // shared, loopback, link-local
    {"192.0.2.0", 24}, {"198.51.100.0", 24}, {"203.0.113.0", 24},  // documentation
    {"192.0.0.0", 24}, {"192.88.99.2", 32}, {"198.18.0.0", 15}};  // protocols, 6a44, benchmarks
  const bool isPublic = in("192.0.0.9", 32) || in("192.0.0.10", 32) ||  // the exceptions in 192.0.0.0/24
                        std::none_of(std::begin(kNotPublic), std::end(kNotPublic), [&](const Network& n) { return in(n.address, n.prefix); });
  return !isPublic || std::any_of(own.begin(), own.end(), [&](const Network& n) { return in(n.address, n.prefix); });
}

static std::vector<Network> ownNetworks()
{
  std::vector<Network> out;
  for (OwnAddress& o : networkAddresses())
  {
    char text[INET_ADDRSTRLEN] = "";
    if (inet_ntop(AF_INET, &o.address, text, sizeof text))
      out.push_back({text, o.prefix});
  }
  return out;
}

bool isWorthTrying(const std::string& ip) { return isWorthTrying(ip, ownNetworks()); }

// A socket that has begun to connect, or kNoSock.
static Sock beginConnect(const sockaddr_in& to)
{
  const Sock s = socket(AF_INET, SOCK_STREAM, 0);
  if (s == kNoSock)
    return s;
  // If it can't be made nonblocking, connecting would hold up everything.
#ifdef _WIN32
  u_long on = 1;
  const bool ready = ioctlsocket(s, FIONBIO, &on) == 0;
#else
  const int flags = fcntl(s, F_GETFL);
  const bool ready = flags != -1 && fcntl(s, F_SETFL, flags | O_NONBLOCK) != -1;
#endif
  // The answer comes later. A failure at once must be noticed here: Linux forgets it, and the socket then looks connected.
  if (ready && (connect(s, reinterpret_cast<const sockaddr*>(&to), sizeof to) == 0 ||
#ifdef _WIN32
                WSAGetLastError() == WSAEWOULDBLOCK))
#else
                errno == EINPROGRESS))
#endif
    return s;
  closeSock(s);
  return kNoSock;
}

constexpr size_t kAtOnce = 8;         // connections being tried
constexpr size_t kSearchAtOnce = 32;  // the same, for a search or one console. A Mac app may have only 256 files open

// Waits until some of these have connected or failed, and says which in `revents`. False if it can't wait.
static bool waitToConnect(std::vector<pollfd>& p, int ms)
{
#ifdef _WIN32
  // select, not WSAPoll, which before Windows 10 2004 says nothing about a refused connection. It ignores sockets past FD_SETSIZE.
  static_assert(kAtOnce <= FD_SETSIZE && kSearchAtOnce <= FD_SETSIZE, "select can't wait for so many");
  fd_set ready, bad;
  FD_ZERO(&ready);
  FD_ZERO(&bad);
  for (const pollfd& f : p)
  {
    FD_SET(f.fd, &ready);
    FD_SET(f.fd, &bad);
  }
  timeval wait{ms / 1000, ms % 1000 * 1000};
  if (select(0, nullptr, &ready, &bad, &wait) < 0)
    return false;
  for (pollfd& f : p)
    f.revents = static_cast<SHORT>((FD_ISSET(f.fd, &ready) ? POLLOUT : 0) | (FD_ISSET(f.fd, &bad) ? POLLERR : 0));
  return true;
#else
  // poll, not select, which can't take a descriptor of FD_SETSIZE or higher.
  if (waitFor(p, ms) >= 0)
    return true;
  for (pollfd& f : p)
    f.revents = 0;
  return errno == EINTR;
#endif
}

// Those of the addresses that accept a connection, or only the first to do so. Tries `atOnce` at a time, for up to `groupMs`.
static std::vector<std::string> connectTo(const std::vector<std::string>& ips, unsigned short port, int ms, size_t atOnce, int groupMs, bool onlyFirst,
                                          const std::atomic<bool>* cancel)
{
  using Clock = std::chrono::steady_clock;
  std::vector<std::pair<sockaddr_in, std::string>> all;
  for (const auto& ip : ips)
  {
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &to.sin_addr) == 1)
      all.push_back({to, ip});
  }
  std::vector<std::string> found;
  const auto enough = [&] { return onlyFirst && !found.empty(); };
  const auto end = Clock::now() + std::chrono::milliseconds(ms);
  for (size_t first = 0; first < all.size() && !enough(); first += atOnce)
  {
    // What one group leaves of its time goes to the rest
    const auto groups = static_cast<Clock::rep>((all.size() - first + atOnce - 1) / atOnce);
    const auto began = Clock::now();
    const auto groupEnd = began + std::min<Clock::duration>((end - began) / groups, std::chrono::milliseconds(groupMs));
    auto going = [&] { return Clock::now() < groupEnd && !(cancel && *cancel); };
    if (!going())
      break;
    std::vector<pollfd> open;
    std::vector<std::string> names;  // of those in `open`
    for (size_t i = first; i < std::min(all.size(), first + atOnce); i++)
      if (const Sock s = beginConnect(all[i].first); s != kNoSock)
      {
        open.push_back({s, POLLOUT, 0});
        names.push_back(all[i].second);
      }
    while (!enough() && !open.empty() && going())
    {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(groupEnd - Clock::now()).count() + 1;
      if (!waitToConnect(open, static_cast<int>(std::clamp<long long>(left, 1, 50))))
        break;
      for (size_t i = 0; i < open.size() && !enough();)
      {
        if (!open[i].revents)
        {
          i++;
          continue;
        }
        int problem = 0;
        socklen_t size = sizeof problem;
        if (getsockopt(open[i].fd, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&problem), &size) == 0 && !problem && (open[i].revents & POLLOUT))
          found.push_back(names[i]);
        closeSock(open[i].fd);
        open.erase(open.begin() + static_cast<std::ptrdiff_t>(i));
        names.erase(names.begin() + static_cast<std::ptrdiff_t>(i));
      }
    }
    for (const pollfd& f : open)
      closeSock(f.fd);
  }
  return found;
}

std::string firstReachable(const std::vector<std::string>& ips, unsigned short port, int ms, const std::atomic<bool>* cancel)
{
  const auto found = connectTo(ips, port, ms, kAtOnce, ms, true, cancel);
  return found.empty() ? "" : found.front();
}

std::vector<std::string> allReachable(const std::vector<std::string>& ips, unsigned short port, int ms)
{
  return connectTo(ips, port, ms, kSearchAtOnce, 1000, false, nullptr);
}

std::string addressFor(const FoundConsole& c, unsigned short port, int ms, const std::atomic<bool>* cancel)
{
  const std::vector<Network> own = ownNetworks();
  std::vector<std::string> ips;
  if (isWorthTrying(c.ip, own))
    ips.push_back(c.ip);  // can be one that the console didn't give: see AddressCheck::Sender
  for (const auto& ip : c.ips)
    if (ip != c.ip && isWorthTrying(ip, own))
      ips.push_back(ip);
  const std::string otherwise = ips.empty() ? c.ip : ips.front();
  if (ips.size() < 2)
    return otherwise;  // nothing to choose from
  const auto found = connectTo(ips, port, ms, kSearchAtOnce, ms, true, cancel);
  return found.empty() ? otherwise : found.front();
}

bool isUncertain(const FoundConsole& c) { return c.check != AddressCheck::Answers && c.check != AddressCheck::Matches; }

std::vector<FoundConsole> findConsoles(int ms, std::string& note, size_t maxAddresses)
{
  using Clock = std::chrono::steady_clock;
#ifdef _WIN32
  WSADATA wsa;
  const bool started = WSAStartup(MAKEWORD(2, 2), &wsa) == 0;
#endif
  std::vector<Sock> socks;
  const std::vector<OwnAddress> own = networkAddresses();
  for (const OwnAddress& o : own)
  {
    const in_addr& addr = o.address;
    const Sock s = socket(AF_INET, SOCK_DGRAM, 0);
    const int ttl = 8, loop = 1;
    if (s == kNoSock)
      continue;
    auto option = [&](int name, const void* v, size_t size) { setsockopt(s, IPPROTO_IP, name, static_cast<const char*>(v), socklen_t(size)); };
    option(IP_MULTICAST_IF, &addr, sizeof addr);
    option(IP_MULTICAST_TTL, &ttl, sizeof ttl);
    option(IP_MULTICAST_LOOP, &loop, sizeof loop);
    socks.push_back(s);
  }
  if (const Sock s = socket(AF_INET, SOCK_DGRAM, 0); s != kNoSock)
    socks.push_back(s);  // last: for this computer itself, which works without a network
  const bool onNetwork = socks.size() > 1;

  sockaddr_in group{};
  group.sin_family = AF_INET;
  group.sin_port = htons(427);
  inet_pton(AF_INET, "239.255.255.253", &group.sin_addr);
  sockaddr_in local = group;
  local.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  auto send = [](Sock s, const std::string& p, const sockaddr_in& to) {
    return sendto(s, p.data(), int(p.size()), 0, reinterpret_cast<const sockaddr*>(&to), sizeof to) >= 0;
  };
  const unsigned short kFind = 0x4553;
  const std::string find = slpRequest(1, kFind, "service:acn.esta", true);
  SlpQuestions questions(static_cast<unsigned short>(std::random_device{}()));
  std::vector<std::string> replies, sources;
  const auto began = Clock::now();
  int round = 0;
  bool sent = false, answered = false;  // by another computer: this one answers itself even when the network is blocked
  for (;;)
  {
    const auto spent = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - began).count();
    if (spent > ms || socks.empty())
      break;
    if (spent >= round * 700)  // UDP can be lost: ask again
    {
      ++round;
      for (Sock s : socks)
        if (s == socks.back())
          send(s, find, local);
        else
          sent = send(s, find, group) || sent;
    }
    std::vector<pollfd> p;
    for (Sock s : socks)
      p.push_back({s, POLLIN, 0});
    if (waitFor(p, 50) <= 0)
      continue;
    for (const auto& f : p)
    {
      if (!(f.revents & POLLIN))
        continue;
      char buf[65536];
      sockaddr_in from{};
      socklen_t len = sizeof from;
      const ssize_t n = recvfrom(f.fd, buf, sizeof buf, 0, reinterpret_cast<sockaddr*>(&from), &len);
      if (n <= 0)
        continue;
      const std::string msg(buf, size_t(n));
      answered = answered || (f.fd != socks.back() && std::none_of(own.begin(), own.end(), [&](const OwnAddress& o) { return o.address.s_addr == from.sin_addr.s_addr; }));
      char ip[INET_ADDRSTRLEN] = "";
      if (!inet_ntop(AF_INET, &from.sin_addr, ip, sizeof ip))
        continue;
      for (const auto& url : slpServices(msg, kFind))
        if (const auto number = questions.ask(ip, url))
        {
          sockaddr_in service = from;
          service.sin_port = htons(427);  // the answer can come from any port
          send(f.fd, slpRequest(6, *number, url, false), service);
        }
      if (const std::string t = questions.answer(ip, msg); !t.empty())
      {
        replies.push_back(t);
        sources.push_back(ip);
      }
    }
  }
  for (Sock s : socks)
    closeSock(s);
  const std::vector<Network> networks = ownNetworks();
  auto out = consolesFrom(replies, sources, networks, maxAddresses);
  int left = 2000;  // for the addresses that consoles gave, and then half of it for senders
  chooseAddresses(out, networks, [&](const std::vector<std::string>& ips) {
    const int now = left;
    left = 1000;
    return allReachable(ips, 3037, now);
  });
#ifdef _WIN32
  if (started)
    WSACleanup();
#endif
  note = searchNote(onNetwork, sent, answered);
  return out;
}

}  // namespace eossynckit
