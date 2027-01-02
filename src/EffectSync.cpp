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

#include "EffectSync.h"

#include <QElapsedTimer>
#include <QRegularExpression>
#include <QThread>
#include <QtMath>

static const int UPDATE_INTERVAL = 10;  // ms
static const double PAUSE = 0.06;  // Eos ignores the start if it follows the stop immediately, 0.05 s were enough
static const double MAX_NUDGE = 0.2;  // part of a cycle, larger differences need a restart
static const double NUDGE_SPEED = 0.2;  // how much faster or slower the effect is while it is corrected
static const double MAX_NUDGE_TIME = 0.4;  // in s, the same for long cycles, because the correction takes 5 times as long
const int EffectSync::DEFAULT_LEAD_TIME = 27;  // measured from the message to the output of Eos
static const double MAX_WAIT = 4;  // in beats, slower effects start at once and catch up

EffectSync::EffectSync(const Send& send, const std::function<double()>& tempo, const std::function<double()>& clock,
					   QObject* parent)
	: QObject(parent)
	, m_send(send)
	, m_getTempo(tempo)
	, m_usesTimer(true)
	, m_effect(0)
	, m_rate(1)
	, m_leadTime(DEFAULT_LEAD_TIME)
	, m_renewTime(0)
	, m_state(Stopped)
	, m_muted(false)
	, m_time(0)
	, m_tempo(0)
	, m_beats(0)
	, m_beatTime(0)
	, m_shift(0)
	, m_startTime(0)
	, m_tapBeat(0)
	, m_tapTime(0)
	, m_startBeat(0)
	, m_position(0)
	, m_sentBpm(0)
	, m_isOff(false)
	, m_offTime(0)
	, m_direction(0)
	, m_isFast(false)
{
	QElapsedTimer timer;
	timer.start();
	m_clock = clock ? clock : [timer] { return timer.nsecsElapsed() / 1e9; };
	m_time = m_beatTime = m_clock();
	m_wait = [](double seconds) { QThread::usleep(ulong(seconds * 1e6)); };
	m_timer.setTimerType(Qt::PreciseTimer);
	m_timer.setInterval(UPDATE_INTERVAL);
	connect(&m_timer, &QTimer::timeout, this, &EffectSync::update);
	setState(QVariantMap());
}

QStringList EffectSync::getSpeeds()
{
	return {
		"1/4", "1/8", "1/16", "1/18", "1/36",
		"1/2", "1/1", "1/32", "1/3", "1/6", "1/12", "1/24",
		// rare:
		"1/5", "1/7", "1/9", "1/10", "1/64", "2/3", "3/4",
		// faster than the beat:
		"2/1", "3/1", "4/1"
	};
}

// ------------------------------ Settings ------------------------------

template<typename T> bool EffectSync::change(T& member, const T& value)
{
	if (member == value) return false;
	finishRestart();  // with the settings it was begun with
	member = value;
	emit settingsChanged();
	return true;
}

void EffectSync::setEffect(double value)
{
	value = qBound(0.0, value, 9999.0);
	if (value == m_effect) return;
	settle();  // this is still the old one
	m_sentBpm = 0;
	change(m_effect, value);
	stop();  // nothing is known about the other effect
}

void EffectSync::setSpeed(const QString& value)
{
	if (!getSpeeds().contains(value)) return;
	m_rate = value.section('/', 0, 0).toDouble() / value.section('/', 1, 1).toDouble();
	change(m_speed, value);
}

void EffectSync::setRestart(const QString& value)
{
	if (QStringList{"submaster", "channels", "messages", "none"}.contains(value)) change(m_restart, value);
}

void EffectSync::setSubmaster(int value) { change(m_submaster, qBound(0, value, 9999)); }

void EffectSync::setChannels(const QString& value)
{
	// this becomes part of a command line, so only what is needed for a selection is allowed:
	static const QRegularExpression forbidden("[^A-Za-z0-9 .+-]");
	change(m_channels, QString(value).remove(forbidden).simplified());
}

void EffectSync::setOffMessage(const QString& value) { change(m_offMessage, value.trimmed()); }
void EffectSync::setOnMessage(const QString& value) { change(m_onMessage, value.trimmed()); }
void EffectSync::setLeadTime(int value) { change(m_leadTime, qBound(0, value, 500)); }

bool EffectSync::isReady() const
{
	if (m_effect <= 0) return false;
	if (m_restart == "submaster") return m_submaster > 0;
	if (m_restart == "channels") return !m_channels.isEmpty();
	if (m_restart == "messages") return !m_offMessage.isEmpty() && !m_onMessage.isEmpty();
	return true;
}

QVariantMap EffectSync::getState() const
{
	return {{"effect", m_effect}, {"speed", m_speed}, {"restart", m_restart}, {"submaster", m_submaster},
			{"channels", m_channels}, {"offMessage", m_offMessage}, {"onMessage", m_onMessage}};
}

void EffectSync::setState(const QVariantMap& state)
{
	setEffect(state.value("effect", 0).toDouble());
	setSpeed("1/4");  // if the value is not valid
	setSpeed(state.value("speed").toString());
	setRestart("submaster");
	setRestart(state.value("restart").toString());
	setSubmaster(state.value("submaster", 0).toInt());
	setChannels(state.value("channels").toString());
	setOffMessage(state.value("offMessage").toString());
	setOnMessage(state.value("onMessage").toString());
}

// ------------------------------ State ------------------------------

void EffectSync::setRunning(State state)
{
	if (state == m_state) return;
	m_state = state;
	if (m_usesTimer) isActive() ? m_timer.start() : m_timer.stop();
	emit stateChanged();
}

QString EffectSync::getStatus() const
{
	if (m_effect <= 0) return tr("No effect chosen");
	if (!isReady()) return tr("Not set up");
	if (m_state == Stopped) return tr("Not following the beat");
	if (m_muted) return tr("Muted");
	if (m_state != Following) return tr("Waiting for the beat");
	return m_isFast ? tr("Correcting") : tr("Following the beat");
}

void EffectSync::setMuted(bool value)
{
	if (value == m_muted) return;
	if (value) settle();
	m_muted = value;
	emit stateChanged();
}

void EffectSync::stop()
{
	settle();
	m_sentBpm = 0;  // others may change it from now on
	setRunning(Stopped);
}

void EffectSync::finishRestart()
{
	if (!m_isOff) return;
	const double pause = PAUSE - (m_clock() - m_offTime);
	if (pause > 0) m_wait(pause);
	advance();
	switchEffect(true);
	m_position = 0;
	m_direction = 0;
	m_isFast = false;
	sendBpm(qMax(1, qRound(m_tempo * m_rate)));  // it starts with the speed stored in the console
	if (m_state == SwitchedOff) setRunning(Following);
}

void EffectSync::settle()
{
	if (m_state == Stopped || m_muted) return;
	finishRestart();
	advance();
	m_direction = 0;
	m_isFast = false;
	const double bpm = m_tempo * m_rate;
	// (less than 1 is only the missing decimals)
	if (m_sentBpm > 0 && qAbs(m_sentBpm - bpm) >= 1) sendBpm(qMax(1, qRound(bpm)));
}

// ------------------------------ Beat ------------------------------

void EffectSync::markFirstBeat(int delay)
{
	update();
	m_beats = m_tapBeat = m_shift = 0;
	m_beatTime = m_tapTime = m_clock() - delay / 1000.0;
}

void EffectSync::markNextTap(int delay)
{
	advance();
	if (m_tempo <= 0) return;
	const double time = m_clock() - delay / 1000.0;
	const double beats = (time - m_tapTime) * m_tempo / 60;
	if (beats <= 0) return;
	// usually one beat, but more if a tap was missing, or if the BPM range has doubled or halved the tempo:
	m_tapBeat += beats > 0.75 ? std::round(beats) : std::pow(2, std::round(std::log2(beats)));
	m_beats = m_tapBeat;
	m_beatTime = m_tapTime = time;
}

void EffectSync::setBeats(double beats)
{
	advance();
	m_beats = beats + m_shift;
	m_beatTime = m_time;
}

void EffectSync::markBeat()
{
	update();
	const double now = m_clock(), beats = getBeats(now), nearest = std::round(beats);
	// somebody may tap twice as fast as the tempo, if this is outside of the BPM range:
	if (qAbs(beats - nearest) > 0.25) return;
	m_beats = nearest;
	m_beatTime = now;
}

double EffectSync::getError() const
{
	const double difference = getBeats(m_time + m_leadTime / 1000.0) * m_rate - m_position;
	return difference - std::round(difference);
}

void EffectSync::start()
{
	advance();  // (update() would correct the speed, although the effect may be restarted)
	if (!isReady() || m_tempo <= 0 || m_muted) return;
	const bool canRestart = m_restart != "none";
	if (m_state == Following && (!canRestart || qAbs(getError()) <= qMin(MAX_NUDGE, MAX_NUDGE_TIME * m_tempo * m_rate / 60))) {
		m_direction = getError() > 0 ? 1 : -1;
	} else if (canRestart) {
		const double earliest = getBeats(m_time + PAUSE + m_leadTime / 1000.0);
		// short cycles start at the first one that is at least a beat away from the last:
		const double cycle = getBeatsPerCycle(), interval = std::ceil(1 / cycle - 1e-6) * cycle;
		m_startBeat = interval <= MAX_WAIT + 1e-6 ? std::ceil(earliest / interval) * interval : earliest;
		setRunning(Waiting);
	} else {
		// its position is not known, it can only be adjusted by eye:
		m_position = getBeats(m_time + m_leadTime / 1000.0) * m_rate;
		m_sentBpm = 0;
		m_direction = 0;
		setRunning(Following);
	}
	update();
}

void EffectSync::restart()
{
	if (m_restart == "none") { start(); return; }
	advance();
	if (!isReady() || m_tempo <= 0 || m_muted) return;
	const double earliest = getBeats(m_time + PAUSE + m_leadTime / 1000.0), cycle = getBeatsPerCycle();
	// Cycles of up to a beat start exactly on the next one. Longer ones don't wait for their next cycle, which may be some
	// bars away: they start at once and catch up, or on the first beat if the press was a little early.
	m_startBeat = cycle <= 1 + 1e-6 ? std::ceil(earliest - 1e-6) : qMax(0.0, earliest);
	setRunning(Waiting);
	update();
}

void EffectSync::shift(double beats)
{
	update();
	if (m_effect <= 0 || m_tempo <= 0 || m_muted) return;
	if (m_state == Stopped) {
		m_position = getBeats(m_time + m_leadTime / 1000.0) * m_rate;
		m_sentBpm = 0;
		setRunning(Following);
	}
	m_beats += beats;
	m_shift += beats;
	m_direction = beats > 0 ? 1 : -1;  // also if it is less than the usual tolerance
	update();
}

void EffectSync::advance()
{
	const double now = m_clock();
	m_position += (now - m_time) * m_sentBpm / 60;
	m_time = now;

	const double tempo = m_getTempo();
	if (tempo > 0 && tempo != m_tempo) {
		// the beats up to now had the old tempo:
		if (m_tempo <= 0) m_tempo = tempo;
		m_beats = getBeats(now);
		m_beatTime = now;
		m_tempo = tempo;
	}
}

void EffectSync::update()
{
	advance();
	if (m_muted) return;

	const double startTime = m_time + m_leadTime / 1000.0;
	if (m_state == Following && m_renewTime > 0 && m_restart != "none" && !m_isFast && m_time - m_startTime >= m_renewTime) {
		// just before the cycle begins, so that nobody sees it:
		const double cycle = getBeatsPerCycle(), now = getBeats(startTime + PAUSE), next = std::ceil(now / cycle) * cycle;
		if ((next - now) * 60 / m_tempo < 0.05) {
			m_startBeat = next;
			setRunning(Waiting);
		}
	}
	if (m_state == Waiting && getBeats(startTime + PAUSE) >= m_startBeat) {
		switchEffect(false);
		// (at least the pause has to follow, even if this was called late)
		m_startBeat = qMax(m_startBeat, getBeats(startTime + PAUSE));
		setRunning(SwitchedOff);
	} else if (m_state == SwitchedOff && getBeats(startTime) >= m_startBeat) {
		switchEffect(true);
		m_position = 0;
		m_direction = 0;
		m_isFast = false;
		setRunning(Following);
	}
	if (m_state == Following) follow();
}

void EffectSync::follow()
{
	const double bpm = m_tempo * m_rate, cycle = 60 / bpm;  // in s
	const double error = getError() * cycle;
	// in a chase each light has its own beat, so in long cycles the beat is what counts
	const double tolerance = qMin(qMax(0.015, qMin(0.01 * cycle, 0.05 * 60 / m_tempo)), 0.1 * cycle);
	const bool wasFast = m_isFast;

	if (error * m_direction <= 0) { m_direction = 0; m_isFast = false; }  // the beat is reached
	if (qAbs(error) > tolerance) m_direction = error > 0 ? 1 : -1;
	if (qAbs(error) > 3 * tolerance) m_isFast = true;

	int next = qRound(bpm);
	if (m_direction > 0) next = qFloor(bpm) + 1;
	if (m_direction < 0) next = qCeil(bpm) - 1;
	if (m_isFast && m_direction > 0) next = qMax(next, qRound(bpm * (1 + NUDGE_SPEED)));
	if (m_isFast && m_direction < 0) next = qMin(next, qRound(bpm * (1 - NUDGE_SPEED)));
	next = qMax(1, next);
	sendBpm(next);
	if (m_isFast != wasFast) emit stateChanged();
}

void EffectSync::sendBpm(int bpm)
{
	if (bpm == m_sentBpm) return;
	m_sentBpm = bpm;
	// Eos reads a single digit wrong without the zero, see BPMOscControler::transmitBPM()
	sendCommand("Effect " + QString::number(m_effect) + " BPM 0" + QString::number(bpm));
}

void EffectSync::switchEffect(bool on)
{
	m_isOff = !on;
	if (m_isOff) m_offTime = m_time;
	else { m_sentBpm = 0; m_startTime = m_time; }  // it begins with the speed stored in the console
	if (m_restart == "submaster") {
		if (m_submaster > 0) m_send("/eos/user/0/sub/" + QString::number(m_submaster), on ? "1" : "0");
	} else if (m_restart == "channels") {
		if (m_channels.isEmpty()) return;
		const QString selection = m_channels.at(0).isDigit() ? "Chan " + m_channels : m_channels;
		sendCommand(selection + " Effect" + (on ? ' ' + QString::number(m_effect) : QString()));
	} else if (m_restart == "messages") {
		const QString message = on ? m_onMessage : m_offMessage;
		if (!message.isEmpty()) m_send(message, QString());
	}
}
