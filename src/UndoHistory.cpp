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

#include "UndoHistory.h"

static const int MAX_STEPS = 100;

UndoHistory::UndoHistory(const QStringList& liveKeys, QObject* parent)
	: QObject(parent)
	, m_liveKeys(liveKeys)
	, m_index(0)
	, m_isOpen(false)
	, m_isDragging(false)
{
	m_timer.setSingleShot(true);
	connect(&m_timer, &QTimer::timeout, this, [this] { m_isOpen = false; });
	reset(PresetState());
}

void UndoHistory::reset(const PresetState& state)
{
	m_steps = {Step{state, QString()}};
	m_index = 0;
	m_isOpen = false;
	emit changed();
}

void UndoHistory::change(const QVariantMap& values, const QString& name, int mergeTime)
{
	const QVariantMap current = m_steps[m_index].state.values;
	QSet<QString> keys;
	bool isSwitch = false;  // switching on and off again are two steps, one step would do nothing
	for (auto i = values.begin(); i != values.end(); ++i) {
		if (current.value(i.key()) == i.value()) continue;
		if (m_liveKeys.contains(i.key())) {
			for (Step& step : m_steps) step.state.values[i.key()] = i.value();
		} else {
			keys << i.key();
			if (i.value().type() == QVariant::Bool) isSwitch = true;
		}
	}
	if (keys.isEmpty()) return;

	const bool isSame = name.isEmpty() ? !isSwitch && m_openName.isEmpty() && m_openKeys.intersects(keys) : name == m_openName;
	if (m_isOpen && (m_isDragging || isSame)) {
		m_openKeys += keys;
		if (name != m_openName) m_openName.clear();
		m_steps[m_index].state.values = values;
		m_steps[m_index].name = m_openName.isEmpty() ? describe(m_openKeys) : m_openName;
	} else {
		m_openKeys = keys;
		m_openName = name;
		append(Step{PresetState{values, m_steps[m_index].state.fileName}, name.isEmpty() ? describe(keys) : name});
		m_isOpen = true;
	}
	m_lastChange.start();
	if (!m_isDragging) m_timer.start(mergeTime);
	emit changed();
}

void UndoHistory::addStep(const PresetState& state, const QString& name)
{
	m_isOpen = false;
	const PresetState& current = m_steps[m_index].state;
	if (state.values == current.values && state.fileName == current.fileName) return;
	append(Step{state, name});
	emit changed();
}

void UndoHistory::append(const Step& step)
{
	m_steps.resize(m_index + 1);  // what was undone can't be done again after another change
	m_steps.append(step);
	if (m_steps.size() > MAX_STEPS) m_steps.removeFirst();
	m_index = m_steps.size() - 1;
}

void UndoHistory::setDragging(bool dragging)
{
	m_isDragging = dragging;
	// a slider jumps to the mouse just before it reports that it is pressed, this belongs to the same step:
	m_isOpen = dragging && m_isOpen && m_lastChange.elapsed() < 50;
	m_timer.stop();
}

void UndoHistory::renameFile(const QString& oldName, const QString& newName)
{
	for (Step& step : m_steps) {
		if (step.state.fileName == oldName) step.state.fileName = newName;
	}
}

PresetState UndoHistory::goTo(int index)
{
	Q_ASSERT(index >= 0 && index < m_steps.size());
	m_isOpen = false;
	m_index = index;
	emit changed();
	return m_steps[m_index].state;
}

QString UndoHistory::describe(const QSet<QString>& keys)
{
	static const QMap<QString, QString> names{
		{"bass", "Bass"}, {"loMid", "LoMid"}, {"hiMid", "HiMid"}, {"high", "High"}, {"envelope", "Level"}, {"silence", "Silence"},
		{"threshold", "threshold"}, {"midFreq", "frequency"}, {"width", "width"}, {"onDelay", "on delay"},
		{"offDelay", "off delay"}, {"maxHold", "max on time"}, {"message", "message"}, {"mute", "mute"},
		{"fftGain", "Gain"}, {"fftCompression", "Compressor"}, {"agcEnabled", "Auto Gain"}, {"dbConversion", "Convert to dB"},
		{"lowSoloMode", "Lowest band wins"}, {"minBpm", "BPM range"}, {"bpmCommands", "BPM target"},
		{"autoBpm", "Auto BPM"}, {"tappedBpm", "tempo"}, {"bpmMute", "BPM mute"}, {"effectSync", "Effect sync"}};
	// these change another setting as well:
	if (keys.contains("agcEnabled")) return names["agcEnabled"];
	for (const char* key : {"autoBpm", "minBpm"}) {
		if (keys.contains(key) && (keys - QSet<QString>{key, "tappedBpm"}).isEmpty()) return names[key];
	}
	QSet<QString> objects, parameters;
	for (const QString& key : keys) {
		objects << names.value(key.section('/', 0, 0));
		parameters << names.value(key.section('/', 1, 1));
	}
	if (objects.size() != 1) return "changes";
	const QString parameter = parameters.size() == 1 ? *parameters.begin() : "band";
	return parameter.isEmpty() ? *objects.begin() : *objects.begin() + ' ' + parameter;
}
