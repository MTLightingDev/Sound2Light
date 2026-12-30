// Decides which address to use for each console that a search found, from which addresses accept a connection.
// Eos advertises every console in its session, on all of its network interfaces and sometimes at addresses it no longer has.
// So a listed address may not work from here, or belong to another console by now, and the sender of an answer is often not
// the console that the answer is about.
#pragma once
#include "eossynckit/discovery.h"

#include <algorithm>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

namespace eossynckit {

// Those of the addresses that accept a connection. Tries 32 at a time, for up to a second each time and `ms` in all.
std::vector<std::string> allReachable(const std::vector<std::string>& ips, unsigned short port, int ms);

// Sets `ip`, `reachable` and `check`. `reach` returns those of the addresses that accept a connection; it is called at most
// twice. Removes consoles that have no address at all.
inline void chooseAddresses(std::vector<FoundConsole>& consoles, const std::vector<Network>& own,
                            const std::function<std::vector<std::string>(const std::vector<std::string>&)>& reach)
{
  const auto has = [](const std::vector<std::string>& v, const std::string& s) { return std::find(v.begin(), v.end(), s) != v.end(); };
  const auto isLocal = [&](const std::string& ip) {
    return ip.rfind("127.", 0) == 0 || std::any_of(own.begin(), own.end(), [&](const Network& n) { return n.address == ip; });
  };

  std::map<std::string, int> listed;  // address -> how many consoles list it
  std::vector<std::string> wanted;    // every console's first address, then every second one: all get a turn
  size_t most = 0;
  for (const auto& c : consoles)
    most = std::max(most, c.ips.size());
  for (size_t k = 0; k < most; k++)
    for (const auto& c : consoles)
      if (k < c.ips.size() && ++listed[c.ips[k]] == 1 && isWorthTrying(c.ips[k], own))
        wanted.push_back(c.ips[k]);
  const std::vector<std::string> answered = wanted.empty() ? wanted : reach(wanted);
  const std::set<std::string> up(answered.begin(), answered.end());

  std::map<std::string, int> speaksFor;  // sender -> how many of the consoles it told of can't be reached
  for (auto& c : consoles)
  {
    c.reachable.clear();
    for (const auto& ip : c.ips)
      if (up.count(ip))
        c.reachable.push_back(ip);
    if (!c.reachable.empty())
    {
      const auto only = std::find_if(c.reachable.begin(), c.reachable.end(), [&](const auto& ip) { return listed[ip] == 1; });
      c.ip = only == c.reachable.end() ? c.reachable.front() : *only;
      c.check = AddressCheck::Answers;
      continue;
    }
    const auto tried = std::find_if(c.ips.begin(), c.ips.end(), [&](const auto& ip) { return isWorthTrying(ip, own); });
    c.ip = tried != c.ips.end() ? *tried : c.ips.empty() ? "" : c.ips.front();
    c.check = tried != c.ips.end() ? AddressCheck::NoAnswer : AddressCheck::NotTried;
    for (const auto& s : c.senders)
      speaksFor[s]++;
  }

  // A console that changed networks can still give only its old address. The sender may be that console, unless it could as
  // well be another: one that lists the address, or a second one that can't be reached.
  const bool localTaken = std::any_of(listed.begin(), listed.end(), [&](const auto& l) { return isLocal(l.first) && up.count(l.first); });
  std::vector<std::string> senders;
  for (const auto& [s, count] : speaksFor)
    if (count == 1 && !listed.count(s) && isWorthTrying(s, own) && !(localTaken && isLocal(s)))
      senders.push_back(s);
  if (!senders.empty())
    senders = reach(senders);
  for (auto& c : consoles)
    if (c.reachable.empty())
      if (const auto s = std::find_if(c.senders.begin(), c.senders.end(), [&](const auto& ip) { return has(senders, ip); }); s != c.senders.end())
      {
        c.ip = *s;
        c.check = AddressCheck::Sender;
      }

  consoles.erase(std::remove_if(consoles.begin(), consoles.end(), [](const FoundConsole& c) { return c.ip.empty(); }), consoles.end());
  std::map<std::string, int> chosen;
  for (const auto& c : consoles)
    chosen[c.ip] += c.check == AddressCheck::Answers;
  for (auto& c : consoles)
    if (c.check == AddressCheck::Answers && chosen[c.ip] > 1)
      c.check = AddressCheck::Shared;
}

}  // namespace eossynckit
