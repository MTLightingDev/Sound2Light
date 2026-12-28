#include "eossynckit/discovery.h"
#include <algorithm>
#include <chrono>
#include <cstring>
#include <future>
#include <map>
#include <set>
#include <tuple>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#include <iphlpapi.h>
#else
#include <arpa/inet.h>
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

std::vector<FoundConsole> consolesFrom(const std::vector<std::string>& replies, const std::vector<std::string>& sources)
{
  std::vector<FoundConsole> out;
  struct Show { std::string name, show; std::vector<std::string> ips; };
  std::vector<Show> shows;
  for (size_t r = 0; r < replies.size(); r++)
  {
    const std::string& a = replies[r];
    const std::string kind = slpAttribute(a, "acn-fctn"), dmp = slpAttribute(a, "csl-esta.dmp");
    std::string name = slpAttribute(a, "acn-uacn"), ip;
    std::vector<std::string> ips;  // a console on two networks gives both, in no useful order
    for (size_t p = dmp.find("esta.sdt/"); p != std::string::npos; p = dmp.find("esta.sdt/", p + 9))
      ips.push_back(dmp.substr(p + 9, dmp.find_first_of(":;,", p + 9) - p - 9));
    if (!ips.empty())
      ip = ips.front();
    auto ends = [&](const std::string& e) { return kind.size() > e.size() && kind.compare(kind.size() - e.size(), e.size(), e) == 0; };
    if (kind.rfind("ETC - ", 0) != 0 || ip.empty())
      continue;
    if (ends(" Console"))
    {
      FoundConsole c{name, kind.substr(6, kind.size() - 14), ip, slpAttribute(a, "version"), "", ips, r < sources.size() ? sources[r] : ""};
      if (std::none_of(out.begin(), out.end(), [&](const auto& o) { return o.name == c.name && o.ip == c.ip && o.model == c.model; }))
        out.push_back(c);
    }
    else if (ends(" Host"))  // "<name> _1 : <show>_"
      if (const size_t p = name.find(" _"), q = name.find(" : ", p == std::string::npos ? 0 : p); p != std::string::npos && q != std::string::npos)
      {
        std::string show = name.substr(q + 3);
        if (!show.empty() && show.back() == '_')
          show.pop_back();
        shows.push_back({name.substr(0, p), show, ips});
      }
  }
  for (auto& c : out)
    for (const auto& s : shows)  // the two entries can list the same addresses in another order
      if (s.name == c.name && std::any_of(s.ips.begin(), s.ips.end(), [&](const auto& ip) { return std::find(c.ips.begin(), c.ips.end(), ip) != c.ips.end(); }))
        c.show = s.show;
  std::sort(out.begin(), out.end(), [](const auto& a, const auto& b) { return std::tie(a.name, a.ip) < std::tie(b.name, b.ip); });
  return out;
}

#ifdef _WIN32
using Sock = SOCKET;
using ssize_t = int;
constexpr Sock kNoSock = INVALID_SOCKET;
static void closeSock(Sock s) { closesocket(s); }
static int waitFor(std::vector<pollfd>& p, int ms) { return WSAPoll(p.data(), ULONG(p.size()), ms); }
// The addresses of this computer's network adapters that are up, without loopback.
static std::vector<in_addr> networkAddresses()
{
  std::vector<in_addr> out;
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
          out.push_back(reinterpret_cast<sockaddr_in*>(u->Address.lpSockaddr)->sin_addr);
  return out;
}
#else
using Sock = int;
constexpr Sock kNoSock = -1;
static void closeSock(Sock s) { close(s); }
static int waitFor(std::vector<pollfd>& p, int ms) { return poll(p.data(), nfds_t(p.size()), ms); }
static std::vector<in_addr> networkAddresses()
{
  std::vector<in_addr> out;
  ifaddrs* all = nullptr;
  getifaddrs(&all);
  for (ifaddrs* i = all; i; i = i->ifa_next)
    if (i->ifa_addr && i->ifa_addr->sa_family == AF_INET && (i->ifa_flags & IFF_UP) && (i->ifa_flags & IFF_MULTICAST) &&
        !(i->ifa_flags & IFF_LOOPBACK))  // a multicast on loopback stalls the Mac's own SLP service; it is asked directly below
      out.push_back(reinterpret_cast<sockaddr_in*>(i->ifa_addr)->sin_addr);
  freeifaddrs(all);
  return out;
}
#endif

std::string searchNote(bool onNetwork, bool sent, bool answered)
{
#ifdef _WIN32
  const std::string allow = "check that Windows Firewall allows this app";
#else
  const std::string allow = "allow this app in System Settings > Privacy & Security > Local Network, and in Network > Firewall";
#endif
  if (!onNetwork)
    return "This computer is not connected to a network, so only consoles on this computer can be found.";
  if (!sent)
    return "Could not search the network. To find consoles, " + allow + ".";
  if (!answered)
    return "No other computer on the network answered. If a console is missing, type its address, or " + allow + ".";
  return "";
}

std::string firstReachable(const std::vector<std::string>& ips, unsigned short port, int ms)
{
  using Clock = std::chrono::steady_clock;
  std::vector<std::pair<Sock, std::string>> open;
  for (const auto& ip : ips)
  {
    sockaddr_in to{};
    to.sin_family = AF_INET;
    to.sin_port = htons(port);
    if (inet_pton(AF_INET, ip.c_str(), &to.sin_addr) != 1)
      continue;
    const Sock s = socket(AF_INET, SOCK_STREAM, 0);
    if (s == kNoSock)
      continue;
#ifdef _WIN32
    u_long on = 1;
    ioctlsocket(s, FIONBIO, &on);
#else
    fcntl(s, F_SETFL, O_NONBLOCK);
#endif
    connect(s, reinterpret_cast<const sockaddr*>(&to), sizeof to);  // the answer comes later
    open.push_back({s, ip});
  }
  std::string found;
  std::set<Sock> failed;
  for (const auto end = Clock::now() + std::chrono::milliseconds(ms); found.empty() && failed.size() < open.size() && Clock::now() < end;)
  {
    // select, not poll: before Windows 10 2004, WSAPoll says nothing about a refused connection.
    fd_set ready, bad;
    FD_ZERO(&ready);
    FD_ZERO(&bad);
    int top = 0;
    for (const auto& [s, ip] : open)
      if (!failed.count(s))
      {
        FD_SET(s, &ready);
        FD_SET(s, &bad);
        top = std::max(top, int(s));
      }
    timeval wait{0, 50000};
    if (select(top + 1, nullptr, &ready, &bad, &wait) <= 0)
      continue;
    for (const auto& [s, ip] : open)
      if (!failed.count(s) && (FD_ISSET(s, &ready) || FD_ISSET(s, &bad)))
      {
        int problem = 0;
        socklen_t size = sizeof problem;
        getsockopt(s, SOL_SOCKET, SO_ERROR, reinterpret_cast<char*>(&problem), &size);
        if (!problem && FD_ISSET(s, &ready))
        {
          found = ip;
          break;
        }
        failed.insert(s);
      }
  }
  for (const auto& [s, ip] : open)
    closeSock(s);
  return found;
}

std::string addressFor(const FoundConsole& c, unsigned short port, int ms)
{
  const bool moved = !c.from.empty() && std::find(c.ips.begin(), c.ips.end(), c.from) == c.ips.end();
  if (c.ips.size() < 2 && !moved)
    return c.ip;  // nothing to choose from
  std::string ip = firstReachable(c.ips, port, ms);
  if (ip.empty() && moved)
    ip = firstReachable({c.from}, port, ms);
  return ip.empty() ? c.ip : ip;
}

std::vector<FoundConsole> findConsoles(int ms, std::string& note)
{
  using Clock = std::chrono::steady_clock;
#ifdef _WIN32
  WSADATA wsa;
  const bool started = WSAStartup(MAKEWORD(2, 2), &wsa) == 0;
#endif
  std::vector<Sock> socks;
  const std::vector<in_addr> own = networkAddresses();
  for (const in_addr& addr : own)
  {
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
  std::map<std::string, std::pair<unsigned short, bool>> asked;  // service -> request number, answered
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
      answered = answered || (f.fd != socks.back() && std::none_of(own.begin(), own.end(), [&](const in_addr& a) { return a.s_addr == from.sin_addr.s_addr; }));
      for (const auto& url : slpServices(msg, kFind))
        if (auto a = asked.find(url); asked.size() < 500 && (a == asked.end() || !a->second.second))
        {
          const unsigned short xid = a == asked.end() ? static_cast<unsigned short>(0x5000 + asked.size()) : a->second.first;
          asked[url] = {xid, false};
          sockaddr_in service = from;
          service.sin_port = htons(427);  // the answer can come from any port
          send(f.fd, slpRequest(6, xid, url, false), service);
        }
      for (auto& [url, a] : asked)
        if (!a.second)
          if (std::string t = slpAttributes(msg, a.first); !t.empty())
          {
            a.second = true;
            replies.push_back(t);
            char ip[INET_ADDRSTRLEN] = "";
            inet_ntop(AF_INET, &from.sin_addr, ip, sizeof ip);
            sources.push_back(ip);
          }
    }
  }
  for (Sock s : socks)
    closeSock(s);
  auto out = consolesFrom(replies, sources);
  std::vector<std::future<std::string>> tried;
  for (const auto& c : out)
    tried.push_back(std::async(std::launch::async, [c] { return addressFor(c, 3037, 1000); }));
  for (size_t i = 0; i < out.size(); i++)
    out[i].ip = tried[i].get();
#ifdef _WIN32
  if (started)
    WSACleanup();
#endif
  note = searchNote(onNetwork, sent, answered);
  return out;
}

}  // namespace eossynckit
