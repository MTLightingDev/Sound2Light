// The questions that a console search has sent about services, and which replies answer them. Any computer can send a
// reply, so one counts only if it comes from the address that was asked.
#pragma once
#include "eossynckit/discovery.h"

#include <map>
#include <optional>
#include <string>
#include <utility>

namespace eossynckit {

class SlpQuestions
{
public:
  static constexpr size_t kMax = 500;

  explicit SlpQuestions(unsigned short firstNumber) : m_First(firstNumber) {}

  // The number to use for asking this address about a service, again if there was no answer yet. Nullopt if it has
  // answered, or there are too many questions. Each address that announces a service is asked, so none can hide another.
  std::optional<unsigned short> ask(const std::string& address, const std::string& service)
  {
    const auto q = m_Asked.find({address, service});
    if (q != m_Asked.end())
      return q->second.answered ? std::nullopt : std::optional<unsigned short>(q->second.number);
    if (m_Asked.size() >= kMax)
      return std::nullopt;
    const auto number = static_cast<unsigned short>(m_First + m_Asked.size());
    m_Asked[{address, service}] = {number, false};
    return number;
  }

  // The attributes in a reply from this address, or "" if it wasn't asked for them, or has given them already.
  std::string answer(const std::string& address, const std::string& reply)
  {
    for (auto q = m_Asked.lower_bound({address, ""}); q != m_Asked.end() && q->first.first == address; ++q)
      if (!q->second.answered)
        if (std::string t = slpAttributes(reply, q->second.number); !t.empty())
        {
          q->second.answered = true;
          return t;
        }
    return "";
  }

private:
  struct Question
  {
    unsigned short number = 0;
    bool answered = false;
  };
  unsigned short m_First;
  std::map<std::pair<std::string, std::string>, Question> m_Asked;  // by address, service
};

}  // namespace eossynckit
