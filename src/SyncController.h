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

#ifndef SYNCCONTROLLER_H
#define SYNCCONTROLLER_H

#include "BeatTracker.h"
#include "EffectSync.h"

#include <QList>
#include <QSettings>

// Keeps all chosen effects on the beat, and knows where the beat is. There are two ways:
//
// - Automatic: while Auto BPM is on, the beat is found in the music. The effects start by themselves as soon as it is
//   known, and are moved if there is another song. A press only says which of the beats is the first one.
// - By hand: a press says where the first beat is, and the tempo does the rest.
//
// The press comes from this computer, by OSC, or from a macro at the console (the tap button).
class SyncController : public QObject
{
	Q_OBJECT

	Q_PROPERTY(QList<QObject*> effects READ getEffectObjects NOTIFY effectsChanged)
	Q_PROPERTY(int count READ getCount NOTIFY effectsChanged)
	// true if the effects follow the beat that Auto BPM finds
	Q_PROPERTY(bool automatic READ isAutomatic WRITE setAutomatic NOTIFY settingsChanged)
	// the effects are restarted after this many minutes, because Eos doesn't keep every speed exactly (0 = never)
	Q_PROPERTY(int renewMinutes READ getRenewMinutes WRITE setRenewMinutes NOTIFY settingsChanged)
	// everything is sent this much earlier, because the console and the lights need some time (in ms)
	Q_PROPERTY(int leadTime READ getLeadTime WRITE setLeadTime NOTIFY settingsChanged)

	// a macro of this number is a tap button at the console, 0 if there is none
	Q_PROPERTY(int tapMacro READ getTapMacro WRITE setTapMacro NOTIFY settingsChanged)
	// time from the finger on the button at the console until the message arrives here (in ms)
	Q_PROPERTY(int tapDelay READ getTapDelay WRITE setTapDelay NOTIFY settingsChanged)

	// true if at least one effect follows the beat
	Q_PROPERTY(bool active READ isActive NOTIFY stateChanged)
	// true if the beat comes from the music at the moment
	Q_PROPERTY(bool tracking READ isTracking NOTIFY stateChanged)
	// what happens now, or what the user has to do
	Q_PROPERTY(QString status READ getStatus NOTIFY stateChanged)

public:
	static const int MAX_EFFECTS = 20;

	// what it has to know from the rest of the app
	struct Source
	{
		std::function<double()> tempo;  // 0 if there is none
		std::function<bool()> autoBpm;
		std::function<bool()> canSend;  // false if the output is off, or there is no connection
	};
	SyncController(const EffectSync::Send& send, const Source& source, QObject* parent = nullptr);

	QList<QObject*> getEffectObjects() const;
	const QList<EffectSync*>& getEffects() const { return m_effects; }
	int getCount() const { return m_effects.size(); }
	// numbers of the effects that follow the beat
	QList<double> getActiveEffects() const;

	bool isAutomatic() const { return m_automatic; }
	void setAutomatic(bool value);
	int getRenewMinutes() const { return m_renewMinutes; }
	void setRenewMinutes(int value);
	int getLeadTime() const { return m_leadTime; }
	void setLeadTime(int value);
	int getTapMacro() const { return m_tapMacro; }
	void setTapMacro(int value);
	int getTapDelay() const { return m_tapDelay; }
	void setTapDelay(int value);

	// all settings, for undo
	QVariantMap getState() const;
	void setState(const QVariantMap& state);
	void restore(const QSettings& settings);
	void save(QSettings& settings) const;

	bool isActive() const;
	bool isTracking() const { return m_automatic && m_tracker.isLocked() && m_source.autoBpm(); }
	QString getStatus() const;

	// to be called a few times per second while the beat is needed
	bool needsBeat() const { return m_automatic && !m_effects.isEmpty() && m_source.autoBpm(); }
	void addBeat(const BPMDetector::Beat& beat);
	// to be called when Auto BPM was switched on or off
	void resetBeat();

	// to be called when something of the source has changed
	void updateStatus();

	void setMuted(bool value);

	// this moment, or the one that many ms ago, is the first beat of a cycle
	void markFirstBeat(int delay = 0);
	// the same for each following tap, to be used while the tempo is tapped
	void markNextTap(int delay);
	// this moment is a beat, but it is not known which one
	void markBeat();
	// moves all effects to the beat, and starts the ones that don't follow yet
	void start();
	// the same, but all of them begin their cycle again. For a press that says where the first beat is.
	void restart();
	// stops all effects until they are started again. To be called while messages can still be sent.
	void stop();

	// replaces the clock and the function that waits (in seconds), for the tests
	void setClock(const std::function<double()>& clock, const std::function<void(double)>& wait);

	// returns the new effect, or null if there are too many
	EffectSync* addEffect(double number = 0, const QString& speed = QString());

public slots:
	// adds an effect that has to be set up, returns if there was space for it
	bool addNewEffect() { return addEffect() != nullptr; }
	void removeEffect(int index);
	// adds the effects of these tempo messages (BPM Target) that are not in the list yet, and returns their number.
	// With onlyCount, nothing is added.
	int addFromMessages(const QStringList& messages, bool onlyCount = false);

	// the same as stop(), but the automatic doesn't start them again until the user does
	void hold();

	// returns the current tempo, as exactly as it is known
	double getTempo() const { return isTracking() ? m_tracker.getBpm() : m_source.tempo(); }

signals:
	void effectsChanged();
	void settingsChanged();  // also of a single effect
	void stateChanged();

private:
	template<typename T> bool change(T& member, const T& value);
	EffectSync* createEffect();
	void destroyEffect(int index);
	void applyBeat();  // passes the detected beat on to the effects

	const EffectSync::Send m_send;
	const Source m_source;
	std::function<double()> m_clock;
	std::function<void(double)> m_wait;  // only set by the tests

	QList<EffectSync*> m_effects;
	bool m_automatic;
	int m_renewMinutes;
	int m_leadTime;
	int m_tapMacro;
	int m_tapDelay;

	BeatTracker m_tracker;
	double m_firstBeat;  // number of a beat of the tracker that is the first one of a cycle
	bool m_muted;
	bool m_held;  // true after hold()
	QString m_lastStatus;
};

#endif // SYNCCONTROLLER_H
