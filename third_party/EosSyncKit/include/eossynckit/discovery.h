// Finds Eos consoles with SLP (UDP 427), which is how Eos advertises itself. A console with several addresses is also
// tried on each one, to find one that works from here; nothing is sent to it.
#pragma once
#include <string>
#include <vector>

namespace eossynckit {

struct FoundConsole
{
  std::string name, model, ip, version, show;
  std::vector<std::string> ips;  // every address it gave; `ip` is the one to use
  std::string from;              // where its answer came from
};

// Pure parts, unit tested.
std::string slpRequest(int function, unsigned short xid, const std::string& what, bool multicast);  // 1 = services, 6 = attributes
std::vector<std::string> slpServices(const std::string& reply, unsigned short xid);
std::string slpAttributes(const std::string& reply, unsigned short xid);
std::string slpAttribute(const std::string& attributes, const std::string& name);
// Consoles among these attribute replies, each joined to the entry that carries its open show. `sources`: the address each
// reply came from.
std::vector<FoundConsole> consolesFrom(const std::vector<std::string>& attributeReplies, const std::vector<std::string>& sources = {});

// What to tell the user when the network could not be searched, or gave no answer at all; "" when all is well.
std::string searchNote(bool onNetwork, bool sent, bool answered);
// The first of these addresses to accept a TCP connection, or "" after `ms`.
std::string firstReachable(const std::vector<std::string>& ips, unsigned short port, int ms);
// The address to use for a console: one it gave, else where its answer came from. Nomad keeps giving its old address after
// its computer changes networks. If none works, the first it gave.
std::string addressFor(const FoundConsole& c, unsigned short port, int ms);

// Asks on every network this computer is on, for about `ms`. `note`: see searchNote; there can be consoles as well.
std::vector<FoundConsole> findConsoles(int ms, std::string& note);

}  // namespace eossynckit
