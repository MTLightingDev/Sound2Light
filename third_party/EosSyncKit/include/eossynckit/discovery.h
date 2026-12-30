// Finds Eos consoles with SLP (UDP 427), which is how Eos advertises itself. A console with several addresses is also
// tried on each one, to find one that works from here; nothing is sent to it.
#pragma once
#include <atomic>
#include <cstddef>
#include <string>
#include <vector>

namespace eossynckit {

// The most addresses kept for one console, unless findConsoles is told another number. There has to be a limit, because
// anything on the network can claim thousands.
constexpr size_t kMaxAddresses = 32;

// What is known about FoundConsole::ip. An open port doesn't show which console is there: checkConsoles in console_check.h
// asks. Even that can't tell two consoles with the same version and show apart.
enum class AddressCheck
{
  NotTried,   // it isn't worth trying: see isWorthTrying
  NoAnswer,   // no address accepted a connection. Old, isolated, switched off or blocked by a firewall all look the same
  Answers,    // it accepted a connection
  Shared,     // it did, but it is also the address of another console here. One of them may be out of date
  Sender,     // a guess: none that the console gave works, but this one, which told of it, does
  // Only after checkConsoles
  Matches,    // Eos there has the advertised version and show
  OtherShow,  // the version, but another show. It can have been changed since, or this is another console
  Differs     // another version, so another console: this entry is probably out of date
};

struct FoundConsole
{
  std::string name, model, ip, version, show;
  std::vector<std::string> ips;  // the usable addresses it gave, up to the limit; `ip` is the one to use
  std::string from;              // where its answer came from first. Often another console in its session
  std::vector<std::string> senders = {};    // everywhere it came from
  std::vector<std::string> reachable = {};  // those of `ips` that accepted a connection
  AddressCheck check = AddressCheck::NotTried;
};

// True if an app should warn before it uses `ip`: it may not work, or be another console's.
bool isUncertain(const FoundConsole& c);

struct Network
{
  std::string address;  // this computer's own
  int prefix = 32;      // bits that are the same for the whole network
};

// Pure parts, unit tested.
std::string slpRequest(int function, unsigned short xid, const std::string& what, bool multicast);  // 1 = services, 6 = attributes
std::vector<std::string> slpServices(const std::string& reply, unsigned short xid);
std::string slpAttributes(const std::string& reply, unsigned short xid);
std::string slpAttribute(const std::string& attributes, const std::string& name);
// Text from the network, made safe to show, compare and pass on: valid UTF-8, on one line, without NUL or characters that
// change the direction of the text around them. slpAttribute gives the text as it came; consolesFrom cleans what it returns.
std::string cleanText(const std::string& text);
// Consoles among these attribute replies, each joined to the entry that carries its open show. `sources`: the address each
// reply came from. `ip` is the first address given, or "" if none can be a console's. If there are more than
// `maxAddresses` (at least 1), those on the networks `own` are kept first, then others worth trying.
std::vector<FoundConsole> consolesFrom(const std::vector<std::string>& attributeReplies, const std::vector<std::string>& sources = {},
                                       const std::vector<Network>& own = {}, size_t maxAddresses = kMaxAddresses);

// What to tell the user when the network could not be searched, or gave no answer at all; "" when all is well.
std::string searchNote(bool onNetwork, bool sent, bool answered);
// Whether a console could be at this address: any that isn't public, as it can be reached through a router even if this
// computer is on another network, or a public one on one of these networks. Anything on the network can claim any address,
// and an app shouldn't connect to the internet because of it.
bool isWorthTrying(const std::string& ip, const std::vector<Network>& own);
bool isWorthTrying(const std::string& ip);  // with the networks this computer is on now
// The first of these addresses to accept a TCP connection, or "" after `ms`, or soon after `cancel` becomes true. It tries
// 8 at a time, so a longer list leaves less time for each address.
std::string firstReachable(const std::vector<std::string>& ips, unsigned short port, int ms, const std::atomic<bool>* cancel = nullptr);
// Tries a console's addresses on another port, or again later. Returns the first to accept a connection: `ip` or one of `ips`.
// If none does, `ip`, or the first one worth trying if `ip` isn't. With only one to choose from, returns it without trying.
// `cancel` ends the search early, as if none worked.
std::string addressFor(const FoundConsole& c, unsigned short port, int ms, const std::atomic<bool>* cancel = nullptr);

// Asks on every network this computer is on, for about `ms`, and then takes up to about 3 seconds to find out which
// addresses accept a connection: see FoundConsole::check. `note`: see searchNote; there can be consoles as well.
// `maxAddresses`: the most to keep and try for each console, at least 1. The time to try them stays the same, so with very
// many each gets less of it.
std::vector<FoundConsole> findConsoles(int ms, std::string& note, size_t maxAddresses = kMaxAddresses);

}  // namespace eossynckit
