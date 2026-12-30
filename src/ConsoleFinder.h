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

#ifndef CONSOLEFINDER_H
#define CONSOLEFINDER_H

#include <QObject>
#include <QTimer>
#include <QVariantList>

#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace eossynckit { struct FoundConsole; }

// Searches the network for lighting consoles of the Eos family, without blocking the user interface.
class ConsoleFinder : public QObject
{
	Q_OBJECT

	Q_PROPERTY(bool searching READ isSearching NOTIFY searchingChanged)
	// maps with name, model, address, version, show and warning (empty if the address works)
	Q_PROPERTY(QVariantList consoles READ getConsoles NOTIFY consolesChanged)
	// what the user should know if the search was limited, may be empty
	Q_PROPERTY(QString note READ getNote NOTIFY consolesChanged)

public:
	// blocks for at least the given time in ms, the string is set to the note
	using Search = std::function<std::vector<eossynckit::FoundConsole>(int, std::string&)>;

	explicit ConsoleFinder(QObject* parent = nullptr);

	bool isSearching() const { return m_result != nullptr; }
	QVariantList getConsoles() const { return m_consoles; }
	QString getNote() const { return m_note; }

	// replaces the search, for tests
	void setSearch(const Search& search) { m_search = search; }

public slots:
	// starts a search if none is running
	void search();

signals:
	void searchingChanged();
	void consolesChanged();

private:
	struct Result;

	// takes over the result if the search is finished
	void checkResult();

	Search					m_search;  // the function that searches, runs in another thread
	std::shared_ptr<Result>	m_result;  // shared with the thread, null if no search is running
	QTimer					m_timer;  // Timer to look for the result
	QVariantList			m_consoles;  // consoles found by the last search
	QString					m_note;  // note of the last search
};

#endif // CONSOLEFINDER_H
