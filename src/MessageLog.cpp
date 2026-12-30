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

#include "MessageLog.h"

#include <QClipboard>
#include <QGuiApplication>
#include <QRegularExpression>

static const int REFRESH_INTERVAL = 100;  // ms
static const int FOLD_PAUSE = 2000;  // ms, after such a pause level messages start a new entry
static const int FOLD_TIME = 10000;  // ms, longest time of an entry, so that a steady level doesn't disappear in the past

MessageLog::MessageLog(QObject* parent)
	: QAbstractListModel(parent)
	, m_nextId(1)
	, m_pausedId(0)
	, m_changed(false)
	, m_isLevel(false)
	, m_active(false)
	, m_paused(false)
	, m_waiting(0)
	, m_folded(true)
{
	m_clock.start();
	m_timer.setInterval(REFRESH_INTERVAL);
	connect(&m_timer, &QTimer::timeout, this, &MessageLog::refresh);
}

QStringList MessageLog::getSources()
{
	return {"Bass", "LoMid", "HiMid", "High", "Level", "Silence", "Tempo", "Test", "Feedback", "Received"};
}

// ------------------------------ Recording ------------------------------

void MessageLog::addOutgoing(const QString& message)
{
	Entry entry{0, QTime(), m_origin, message, false, m_isLevel, 1, 0, 0};
	if (message.startsWith("/s2l/out/")) {
		static const QRegularExpression level("^/s2l/out/(bass|lo_mid|hi_mid|high|level|silence)=");
		entry.source = "Feedback";
		entry.isLevel = level.match(message).hasMatch();
	}
	add(entry);
}

void MessageLog::addIncoming(const QString& message)
{
	add(Entry{0, QTime(), "Received", message, true, false, 1, 0, 0});
}

void MessageLog::add(Entry entry)
{
	entry.id = m_nextId++;
	entry.time = QTime::currentTime();
	entry.first = entry.last = m_clock.elapsed();
	m_changed = true;

	m_all.append(entry);
	if (m_all.size() > MAX_ENTRIES) m_all.removeFirst();

	if (entry.isLevel) {
		const QString address = getAddress(entry.text);
		for (int i = m_foldedEntries.size() - 1; i >= 0; --i) {
			Entry& other = m_foldedEntries[i];
			if (entry.first - other.first > FOLD_TIME) break;  // (the entries are sorted by this)
			if (!other.isLevel || other.source != entry.source || getAddress(other.text) != address) continue;
			if (entry.first - other.last > FOLD_PAUSE) break;
			other.text = entry.text;
			other.last = entry.last;
			++other.repeats;
			return;
		}
	}
	m_foldedEntries.append(entry);
	if (m_foldedEntries.size() > MAX_ENTRIES) m_foldedEntries.removeFirst();
}

void MessageLog::clear()
{
	m_all.clear();
	m_foldedEntries.clear();
	m_pausedAll.clear();
	m_pausedFolded.clear();
	applyFilter();
}

QString MessageLog::toLine(const Entry& entry)
{
	return "[" + entry.time.toString() + "] " + (entry.isIncoming ? "[In] " : "[Out] ") + entry.text;
}

QStringList MessageLog::getLines() const
{
	QStringList result;
	for (int i = m_all.size() - 1; i >= 0; --i) result << toLine(m_all[i]);
	return result;
}

// ------------------------------ Filter ------------------------------

bool MessageLog::matches(const Entry& entry) const
{
	if (!m_source.isEmpty() && entry.source != m_source) return false;
	if (m_words.isEmpty()) return true;
	// the value of a level changes all the time, so searching for it would make the entry flicker:
	const QString text = entry.source + ' ' + (entry.isLevel ? getAddress(entry.text) : entry.text);
	for (const QString& word : m_words) {
		if (!text.contains(word, Qt::CaseInsensitive)) return false;
	}
	return true;
}

void MessageLog::setFolded(bool value)
{
	if (value == m_folded) return;
	m_folded = value;
	emit filterChanged();
	applyFilter();
}

void MessageLog::setSource(const QString& value)
{
	if (value == m_source) return;
	m_source = value;
	emit filterChanged();
	applyFilter();
}

void MessageLog::setSearch(const QString& value)
{
	const QStringList words = value.simplified().split(' ', Qt::SkipEmptyParts);
	if (words == m_words) return;
	m_words = words;
	emit filterChanged();
	applyFilter();
}

// ------------------------------ Display ------------------------------

void MessageLog::setActive(bool value)
{
	if (value == m_active) return;
	m_active = value;
	emit activeChanged();
	if (m_active) {
		m_timer.start();
		applyFilter();
	} else {
		m_timer.stop();
		setPaused(false);
	}
}

void MessageLog::setPaused(bool value)
{
	if (value == m_paused) return;
	if (value) {
		refresh();
		m_pausedAll = m_all;
		m_pausedFolded = m_foldedEntries;
		m_pausedId = m_nextId;
	} else {
		m_pausedAll.clear();
		m_pausedFolded.clear();
	}
	m_paused = value;
	emit pausedChanged();
	m_changed = true;
	refresh();
}

void MessageLog::refresh()
{
	if (!m_active || !m_changed) return;
	m_changed = false;
	updateWaiting();
	if (!m_paused) showChanges();
}

void MessageLog::updateWaiting()
{
	int waiting = 0;
	if (m_paused) {
		for (int i = m_all.size() - 1; i >= 0 && m_all[i].id >= m_pausedId; --i) if (matches(m_all[i])) ++waiting;
	}
	if (waiting == m_waiting) return;
	m_waiting = waiting;
	emit waitingChanged();
}

void MessageLog::applyFilter()
{
	const int oldCount = m_visible.size();
	beginResetModel();
	m_visible.clear();
	endResetModel();
	if (m_active) {
		updateWaiting();
		showChanges();
	}
	if (m_visible.isEmpty() && oldCount > 0) emit countChanged();
}

void MessageLog::showChanges()
{
	QList<Entry> now;
	const QList<Entry>& entries = m_paused ? (m_folded ? m_pausedFolded : m_pausedAll) : (m_folded ? m_foldedEntries : m_all);
	for (int i = entries.size() - 1; i >= 0; --i) if (matches(entries[i])) now << entries[i];

	// Only the differences are passed on, so that the list stays where it is while somebody reads older entries.
	const int oldCount = m_visible.size();
	const qint64 newest = m_visible.isEmpty() ? 0 : m_visible.first().id;
	int added = 0;
	while (added < now.size() && now[added].id > newest) ++added;
	const int kept = now.size() - added;
	if (kept < m_visible.size()) {
		beginRemoveRows(QModelIndex(), kept, m_visible.size() - 1);
		while (m_visible.size() > kept) m_visible.removeLast();
		endRemoveRows();
	}
	if (added > 0) {
		beginInsertRows(QModelIndex(), 0, added - 1);
		m_visible = now.mid(0, added) + m_visible;
		endInsertRows();
	}
	for (int i = added; i < now.size(); ++i) {
		if (m_visible[i].id == now[i].id && m_visible[i].repeats == now[i].repeats) continue;
		m_visible[i] = now[i];
		emit dataChanged(index(i), index(i));
	}
	if (m_visible.size() != oldCount) emit countChanged();
}

QVariant MessageLog::data(const QModelIndex& index, int role) const
{
	if (index.row() < 0 || index.row() >= m_visible.size()) return QVariant();
	const Entry& entry = m_visible[index.row()];
	switch (role) {
	case TimeRole: return entry.time.toString();
	case SourceRole: return entry.source;
	case TextRole: return entry.text;
	case IncomingRole: return entry.isIncoming;
	case RepeatsRole: return entry.repeats;
	default: return QVariant();
	}
}

QHash<int, QByteArray> MessageLog::roleNames() const
{
	return {{TimeRole, "time"}, {SourceRole, "source"}, {TextRole, "message"}, {IncomingRole, "incoming"}, {RepeatsRole, "repeats"}};
}

QString MessageLog::getText() const
{
	QStringList lines;
	for (int i = m_visible.size() - 1; i >= 0; --i) {
		const Entry& entry = m_visible[i];
		QString line = toLine(entry);
		if (!entry.source.isEmpty() && !entry.isIncoming) line += " (" + entry.source + ")";
		if (entry.repeats > 1) line += QString(" (%1 messages)").arg(entry.repeats);
		lines << line;
	}
	return lines.join('\n');
}

void MessageLog::copy() const
{
	QGuiApplication::clipboard()->setText(getText());
}
