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

#ifndef MESSAGELOG_H
#define MESSAGELOG_H

#include <QAbstractListModel>
#include <QElapsedTimer>
#include <QList>
#include <QStringList>
#include <QTime>
#include <QTimer>

// The messages that were sent and received, and the part of them that is shown in the monitor.
//
// A trigger in level mode sends up to 44 messages per second. So there are two lists: one with every message, and one
// in which the level messages to the same address are folded to a single entry. Without the second one, they would
// push everything else out of the log within seconds.
//
// As a model, it has the entries that match the filter, the newest one first. It is updated a few times per second and
// only while it is active, because this would be too much work for each message.
class MessageLog : public QAbstractListModel
{
	Q_OBJECT

	// true while the monitor is open
	Q_PROPERTY(bool active READ isActive WRITE setActive NOTIFY activeChanged)
	// new messages are not shown while it is paused, but they are still recorded
	Q_PROPERTY(bool paused READ isPaused WRITE setPaused NOTIFY pausedChanged)
	// number of new messages that match the filter since it was paused
	Q_PROPERTY(int waiting READ getWaiting NOTIFY waitingChanged)
	Q_PROPERTY(bool folded READ isFolded WRITE setFolded NOTIFY filterChanged)
	// one of getSources(), or empty for all
	Q_PROPERTY(QString source READ getSource WRITE setSource NOTIFY filterChanged)
	// only entries with all of these words are shown
	Q_PROPERTY(QString search READ getSearch WRITE setSearch NOTIFY filterChanged)
	Q_PROPERTY(int count READ getCount NOTIFY countChanged)

public:
	static const int MAX_ENTRIES = 1000;  // of each list

	explicit MessageLog(QObject* parent = nullptr);

	enum Role { TimeRole = Qt::UserRole + 1, SourceRole, TextRole, IncomingRole, RepeatsRole };

	// everything that is sent while it exists belongs to this source
	class Origin
	{
	public:
		Origin(MessageLog& log, const QString& source, bool isLevel = false)
			: m_log(log), m_source(log.m_origin), m_isLevel(log.m_isLevel) { log.m_origin = source; log.m_isLevel = isLevel; }
		~Origin() { m_log.m_origin = m_source; m_log.m_isLevel = m_isLevel; }
		Origin(const Origin&) = delete;
		Origin& operator=(const Origin&) = delete;
	private:
		MessageLog& m_log;
		const QString m_source;
		const bool m_isLevel;
	};

	void addOutgoing(const QString& message);
	void addIncoming(const QString& message);

	// all messages with their time, the newest one first
	QStringList getLines() const;
	// what is shown, the oldest one first
	QString getText() const;

	bool isActive() const { return m_active; }
	void setActive(bool value);
	bool isPaused() const { return m_paused; }
	void setPaused(bool value);
	int getWaiting() const { return m_waiting; }
	bool isFolded() const { return m_folded; }
	void setFolded(bool value);
	QString getSource() const { return m_source; }
	void setSource(const QString& value);
	QString getSearch() const { return m_words.join(' '); }
	void setSearch(const QString& value);
	int getCount() const { return m_visible.size(); }

	int rowCount(const QModelIndex& parent = QModelIndex()) const override { return parent.isValid() ? 0 : m_visible.size(); }
	QVariant data(const QModelIndex& index, int role) const override;
	QHash<int, QByteArray> roleNames() const override;

public slots:
	static QStringList getSources();
	void clear();
	// copies getText() to the clipboard
	void copy() const;
	// shows what has happened since the last call, called by a timer
	void refresh();

signals:
	void activeChanged();
	void pausedChanged();
	void waitingChanged();
	void filterChanged();
	void countChanged();

private:
	struct Entry
	{
		qint64 id;
		QTime time;  // of the first message, so that the times are in order
		QString source;
		QString text;  // the last message
		bool isIncoming;
		bool isLevel;
		int repeats;  // number of messages
		qint64 first, last;  // time of the first and last one in ms, to know when a new entry is needed
	};

	void add(Entry entry);
	bool matches(const Entry& entry) const;
	static QString getAddress(const QString& message) { return message.section('=', 0, 0); }
	static QString toLine(const Entry& entry);
	void applyFilter();  // shows everything again
	void showChanges();
	void updateWaiting();

	QList<Entry> m_all;  // the newest one is the last
	QList<Entry> m_foldedEntries;
	QList<Entry> m_pausedAll, m_pausedFolded;  // copies of both lists from the moment it was paused
	QList<Entry> m_visible;  // the newest one is the first
	QElapsedTimer m_clock;
	QTimer m_timer;
	qint64 m_nextId;
	qint64 m_pausedId;  // the first ID after it was paused
	bool m_changed;  // since the last refresh
	QString m_origin;
	bool m_isLevel;

	bool m_active;
	bool m_paused;
	int m_waiting;
	bool m_folded;
	QString m_source;
	QStringList m_words;
};

#endif // MESSAGELOG_H
