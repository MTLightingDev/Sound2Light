// Copyright (c) 2026 Proactive LLC
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
// THE SOFTWARE.

#include "ConsoleFinder.h"

#include <eossynckit/discovery.h>

#include <atomic>
#include <thread>

// how long to wait for answers in ms, trying the addresses then takes up to 3 s more
static const int SEARCH_TIME = 3000;

struct ConsoleFinder::Result
{
	std::vector<eossynckit::FoundConsole> consoles;
	std::string note;
	std::atomic<bool> finished{false};
};

// what to show next to an address that may not work or may belong to another console, otherwise empty
static QString getWarning(const eossynckit::FoundConsole& console)
{
	if (!eossynckit::isUncertain(console)) return "";
	switch (console.check) {
	case eossynckit::AddressCheck::NoAnswer: return "may not answer";
	case eossynckit::AddressCheck::Shared: return "used by several consoles";
	default: return "address not confirmed";
	}
}

ConsoleFinder::ConsoleFinder(QObject* parent)
	: QObject(parent)
	, m_search([](int ms, std::string& note) { return eossynckit::findConsoles(ms, note); })
{
	m_timer.setInterval(100);
	connect(&m_timer, &QTimer::timeout, this, &ConsoleFinder::checkResult);
}

void ConsoleFinder::search()
{
	if (isSearching()) return;
	m_result = std::make_shared<Result>();
	// The thread only uses its own copies, so the tool can be closed without waiting for it.
	std::thread([result = m_result, search = m_search] {
		try {
			result->consoles = search(SEARCH_TIME, result->note);
		} catch (const std::exception&) {
			result->note = "The search failed. Please try again, or type the address.";
		}
		result->finished = true;
	}).detach();
	m_timer.start();
	emit searchingChanged();
}

void ConsoleFinder::checkResult()
{
	if (!m_result || !m_result->finished) return;
	m_timer.stop();
	const std::shared_ptr<Result> result = std::move(m_result);
	m_result = nullptr;

	m_consoles.clear();
	for (const eossynckit::FoundConsole& console : result->consoles) {
		m_consoles << QVariantMap{
			{"name", QString::fromStdString(console.name)},
			{"model", QString::fromStdString(console.model)},
			{"address", QString::fromStdString(console.ip)},
			{"version", QString::fromStdString(console.version)},
			{"show", QString::fromStdString(console.show)},
			{"warning", getWarning(console)}
		};
	}
	m_note = QString::fromStdString(result->note);
	emit consolesChanged();
	emit searchingChanged();
}
