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

#ifndef UNDOHISTORY_H
#define UNDOHISTORY_H

#include <QElapsedTimer>
#include <QObject>
#include <QSet>
#include <QStringList>
#include <QTimer>
#include <QVariantMap>
#include <QVector>

// The settings of a preset at one moment
struct PresetState
{
	QVariantMap	values;
	QString		fileName;  // the preset that was loaded, empty if there was none
};

// Remembers the states of the preset settings, so that changes can be undone.
// It only stores them, MainController reads and applies the settings.
class UndoHistory : public QObject
{
	Q_OBJECT

public:
	// changes of the same setting within this time in ms are a single step
	static const int MERGE_TIME = 700;

	// liveKeys: settings that are not undone, so a change is written to all states. Only undoing a whole preset
	// brings them back.
	explicit UndoHistory(const QStringList& liveKeys, QObject* parent = nullptr);

	// forgets everything and starts with this state
	void reset(const PresetState& state);

	// to be called after a change
	// - changes of the same setting that follow each other within mergeTime are a single step, except switches
	// - with a name, all changes with that name belong together instead, even if they are different settings
	void change(const QVariantMap& values, const QString& name = QString(), int mergeTime = MERGE_TIME);

	// adds a step for a whole preset
	void addStep(const PresetState& state, const QString& name);

	// while something is dragged all changes are a single step
	void setDragging(bool dragging);

	// a preset was saved with another name or deleted
	void renameFile(const QString& oldName, const QString& newName);

	// replaces the values of the current state, to be called after it was applied
	void setCurrentValues(const QVariantMap& values) { m_steps[m_index].state.values = values; }

	bool canUndo() const { return m_index > 0; }
	bool canRedo() const { return m_index < m_steps.size() - 1; }
	// what would be undone or done again, i.e. "Bass threshold"
	QString undoName() const { return canUndo() ? m_steps[m_index].name : QString(); }
	QString redoName() const { return canRedo() ? m_steps[m_index + 1].name : QString(); }

	// these go to another state and return it, only allowed if canUndo() or canRedo() is true
	PresetState undo() { return goTo(m_index - 1); }
	PresetState redo() { return goTo(m_index + 1); }

signals:
	void changed();

private:
	struct Step
	{
		PresetState	state;
		QString		name;  // the change that led to this state
	};

	PresetState goTo(int index);
	void append(const Step& step);
	static QString describe(const QSet<QString>& keys);

	const QStringList	m_liveKeys;
	QVector<Step>		m_steps;  // never empty after reset()
	int					m_index;  // the current state
	bool				m_isOpen;  // true if the next change can still belong to the current step
	bool				m_isDragging;
	QString				m_openName;  // name that was given to the current step, or empty
	QSet<QString>		m_openKeys;  // settings that were changed in the current step
	QElapsedTimer		m_lastChange;  // time since the last change
	QTimer				m_timer;  // Timer that closes the current step
};

#endif // UNDOHISTORY_H
