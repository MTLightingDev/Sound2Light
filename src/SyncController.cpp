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

#include "SyncController.h"

#include <QElapsedTimer>
#include <QQmlEngine>
#include <QRegularExpression>

#include <cmath>

SyncController::SyncController(const EffectSync::Send& send, const Source& source, QObject* parent)
	: QObject(parent)
	, m_send(send)
	, m_source(source)
	, m_automatic(true)
	, m_renewMinutes(0)
	, m_leadTime(0)
	, m_tapMacro(0)
	, m_tapDelay(0)
	, m_firstBeat(0)
	, m_muted(false)
	, m_held(false)
{
	QElapsedTimer timer;
	timer.start();
	m_clock = [timer] { return timer.nsecsElapsed() / 1e9; };
	setState(QVariantMap());
}

void SyncController::setClock(const std::function<double()>& clock, const std::function<void(double)>& wait)
{
	m_clock = clock;
	m_wait = wait;
	for (EffectSync* effect : m_effects) effect->setClock(clock, wait);
}

// ------------------------------ Effects ------------------------------

QList<QObject*> SyncController::getEffectObjects() const
{
	QList<QObject*> result;
	for (EffectSync* effect : m_effects) result << effect;
	return result;
}

QList<double> SyncController::getActiveEffects() const
{
	QList<double> result;
	for (EffectSync* effect : m_effects) if (effect->isActive()) result << effect->getEffect();
	return result;
}

EffectSync* SyncController::createEffect()
{
	auto* effect = new EffectSync(m_send, [this] { return getTempo(); }, m_clock, this);
	QQmlEngine::setObjectOwnership(effect, QQmlEngine::CppOwnership);
	if (m_wait) effect->setClock(m_clock, m_wait);
	effect->setLeadTime(m_leadTime);
	effect->setRenewTime(m_renewMinutes * 60);
	effect->setMuted(m_muted);
	connect(effect, &EffectSync::settingsChanged, this, &SyncController::settingsChanged);
	connect(effect, &EffectSync::settingsChanged, this, &SyncController::stateChanged);
	connect(effect, &EffectSync::stateChanged, this, &SyncController::stateChanged);
	m_effects << effect;
	if (isTracking()) effect->setBeats(m_tracker.getBeats(m_clock()) - m_firstBeat);
	else if (m_effects.size() > 1) effect->setBeats(m_effects.first()->getBeats());
	return effect;
}

void SyncController::destroyEffect(int index)
{
	EffectSync* effect = m_effects[index];
	effect->stop();
	m_effects.removeAt(index);
	disconnect(effect, nullptr, this, nullptr);
	effect->deleteLater();  // it may still be shown
}

EffectSync* SyncController::addEffect(double number, const QString& speed)
{
	if (m_effects.size() >= MAX_EFFECTS) return nullptr;
	EffectSync* effect = createEffect();
	effect->setEffect(number);
	effect->setSpeed(speed);
	emit effectsChanged();
	emit settingsChanged();
	emit stateChanged();
	return effect;
}

void SyncController::removeEffect(int index)
{
	if (index < 0 || index >= m_effects.size()) return;
	destroyEffect(index);
	emit effectsChanged();
	emit settingsChanged();
	emit stateChanged();
}

int SyncController::addFromMessages(const QStringList& messages, bool onlyCount)
{
	static const QRegularExpression target("/newcmd/Effect/([0-9.]+)/BPM/<BPM(?:(\\d+)(?:-(\\d+))?)?>");
	QList<double> known;
	for (EffectSync* effect : m_effects) known << effect->getEffect();
	int count = 0;
	for (const QString& message : messages) {
		const QRegularExpressionMatch match = target.match(message);
		const double number = match.captured(1).toDouble();
		if (number <= 0 || known.contains(number)) continue;
		const QString factor = match.captured(2).isEmpty() ? "1" : match.captured(2);
		const QString speed = factor + '/' + (match.captured(3).isEmpty() ? "1" : match.captured(3));
		if (!EffectSync::getSpeeds().contains(speed)) continue;
		if (!onlyCount && !addEffect(number, speed)) break;
		known << number;
		++count;
	}
	return count;
}

// ------------------------------ Settings ------------------------------

template<typename T> bool SyncController::change(T& member, const T& value)
{
	if (member == value) return false;
	member = value;
	emit settingsChanged();
	emit stateChanged();
	return true;
}

void SyncController::setAutomatic(bool value)
{
	if (!change(m_automatic, value)) return;
	resetBeat();
}

void SyncController::setRenewMinutes(int value)
{
	value = qBound(0, value, 60);
	for (EffectSync* effect : m_effects) effect->setRenewTime(value * 60);
	change(m_renewMinutes, value);
}

void SyncController::setLeadTime(int value)
{
	value = qBound(0, value, 500);
	for (EffectSync* effect : m_effects) effect->setLeadTime(value);
	change(m_leadTime, value);
}

void SyncController::setTapMacro(int value) { change(m_tapMacro, qBound(0, value, 99999)); }
void SyncController::setTapDelay(int value) { change(m_tapDelay, qBound(0, value, 500)); }

QVariantMap SyncController::getState() const
{
	QVariantList effects;
	for (EffectSync* effect : m_effects) effects << effect->getState();
	return {{"automatic", m_automatic}, {"renewMinutes", m_renewMinutes}, {"leadTime", m_leadTime},
			{"tapMacro", m_tapMacro}, {"tapDelay", m_tapDelay}, {"effects", effects}};
}

void SyncController::setState(const QVariantMap& state)
{
	setAutomatic(state.value("automatic", true).toBool());
	setRenewMinutes(state.value("renewMinutes", 2).toInt());
	setLeadTime(state.value("leadTime", EffectSync::DEFAULT_LEAD_TIME).toInt());
	setTapMacro(state.value("tapMacro", 0).toInt());
	setTapDelay(state.value("tapDelay", 80).toInt());  // estimated

	// an effect that stays in the list goes on without an interruption:
	const QVariantList effects = state.value("effects").toList().mid(0, MAX_EFFECTS);
	const bool isNew = effects.size() != m_effects.size();
	while (m_effects.size() > effects.size()) destroyEffect(m_effects.size() - 1);
	while (m_effects.size() < effects.size()) createEffect();
	for (int i = 0; i < effects.size(); ++i) m_effects[i]->setState(effects[i].toMap());
	if (isNew) {
		emit effectsChanged();
		emit settingsChanged();
		emit stateChanged();
	}
}

void SyncController::restore(const QSettings& settings)
{
	QVariantMap state;
	for (const char* key : {"automatic", "renewMinutes", "leadTime", "tapMacro", "tapDelay"}) {
		if (settings.contains(QString("sync/") + key)) state[key] = settings.value(QString("sync/") + key);
	}
	const QStringList keys = EffectSync(nullptr, nullptr).getState().keys();
	QVariantList effects;
	auto add = [&](const QString& prefix) {
		QVariantMap effect;
		for (const QString& key : keys) if (settings.contains(prefix + key)) effect[key] = settings.value(prefix + key);
		effects << effect;
	};
	const int count = qBound(0, settings.value("sync/count", 0).toInt(), int(MAX_EFFECTS));
	for (int i = 0; i < count; ++i) add(QString("sync/%1/").arg(i));
	// (before there could be several of them)
	if (!settings.contains("sync/count") && settings.value("sync/effect").toDouble() > 0) add("sync/");
	state["effects"] = effects;
	setState(state);
}

void SyncController::save(QSettings& settings) const
{
	settings.remove("sync");
	QVariantMap state = getState();
	const QVariantList effects = state.take("effects").toList();
	for (auto i = state.begin(); i != state.end(); ++i) settings.setValue("sync/" + i.key(), i.value());
	settings.setValue("sync/count", effects.size());
	for (int index = 0; index < effects.size(); ++index) {
		const QVariantMap effect = effects[index].toMap();
		for (auto i = effect.begin(); i != effect.end(); ++i) settings.setValue(QString("sync/%1/").arg(index) + i.key(), i.value());
	}
}

// ------------------------------ State ------------------------------

bool SyncController::isActive() const
{
	for (EffectSync* effect : m_effects) if (effect->isActive()) return true;
	return false;
}

QString SyncController::getStatus() const
{
	if (m_effects.isEmpty()) return tr("Add an effect to begin");
	bool isReady = false;
	for (EffectSync* effect : m_effects) isReady = isReady || effect->isReady();
	if (!isReady) return tr("Finish the settings of the effect");
	if (!m_source.canSend()) return tr("The output is off, or not connected");
	if (m_muted) return tr("The tempo is muted");
	if (m_automatic && m_source.autoBpm()) {
		if (m_held) return tr("Stopped. Press Resync to go on");
		if (m_tracker.isLocked()) return tr("On the beat of the music");
		return m_source.tempo() > 0 ? tr("Looking for the beat...") : tr("Listening for the tempo...");
	}
	if (isActive()) return tr("Following the tempo");
	return m_source.tempo() > 0 ? tr("Press Resync on the first beat") : tr("Press Resync in time with the music");
}

void SyncController::updateStatus()
{
	const QString status = getStatus();
	if (status == m_lastStatus) return;
	m_lastStatus = status;
	emit stateChanged();
}

void SyncController::setMuted(bool value)
{
	m_muted = value;
	for (EffectSync* effect : m_effects) effect->setMuted(value);
	emit stateChanged();
}

void SyncController::stop()
{
	for (EffectSync* effect : m_effects) effect->stop();
	emit stateChanged();
}

void SyncController::hold()
{
	m_held = true;
	stop();
}

// ------------------------------ Beat ------------------------------

void SyncController::resetBeat()
{
	m_tracker.reset();
	m_held = false;
	emit stateChanged();
}

void SyncController::applyBeat()
{
	const double beats = m_tracker.getBeats(m_clock()) - m_firstBeat;
	for (EffectSync* effect : m_effects) effect->setBeats(beats);
}

void SyncController::addBeat(const BPMDetector::Beat& beat)
{
	if (!needsBeat()) return;
	const double now = m_clock();
	const BeatTracker::Change change = m_tracker.add(now, beat);
	updateStatus();
	if (!m_tracker.isLocked()) return;
	if (change == BeatTracker::Found) {
		// if the effects already follow a press, that one still says which beat is the first:
		m_firstBeat = isActive() ? std::round(m_tracker.getBeats(now) - m_effects.first()->getBeats()) : 0;
	}
	applyBeat();
	if (change != BeatTracker::Nothing) emit stateChanged();

	if (m_held || m_muted || !m_source.canSend()) return;
	// (also the ones that were added or finished since, or stopped with the output)
	for (EffectSync* effect : m_effects) if (change != BeatTracker::Nothing || !effect->isActive()) effect->start();
}

void SyncController::markFirstBeat(int delay)
{
	if (isTracking()) {
		// nobody presses as exactly as the music plays, so this only chooses one of its beats:
		double beats = m_tracker.getBeats(m_clock() - delay / 1000.0);
		if (qAbs(beats - std::round(beats)) > 0.25) {
			// the detection has found what is between the beats
			m_tracker.moveByHalf();
			beats += 0.5;
		}
		m_firstBeat = std::round(beats);
	}
	for (EffectSync* effect : m_effects) effect->markFirstBeat(delay);
	if (isTracking()) applyBeat();
}

void SyncController::markNextTap(int delay) { for (EffectSync* effect : m_effects) effect->markNextTap(delay); }
void SyncController::markBeat() { for (EffectSync* effect : m_effects) effect->markBeat(); }

void SyncController::start()
{
	m_held = false;
	if (m_source.canSend()) for (EffectSync* effect : m_effects) effect->start();
	emit stateChanged();
}

void SyncController::restart()
{
	m_held = false;
	if (m_source.canSend()) for (EffectSync* effect : m_effects) effect->restart();
	emit stateChanged();
}
