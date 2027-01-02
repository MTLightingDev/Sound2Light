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

#ifndef EFFECTSYNC_H
#define EFFECTSYNC_H

#include <QObject>
#include <QStringList>
#include <QTimer>
#include <QVariantMap>

#include <functional>

// Keeps one effect of an Eos console on the beat.
//
// Tested with Eos 3.3.11: the BPM of an effect are its cycles per minute, a new value changes the speed but not the
// position, and decimals are ignored. A restarted effect begins its cycle, with the speed stored in the console.
//
// So the position of the effect is known after a restart, by adding up the speeds that were sent. It is compared with
// the beat all the time, and corrected by sending a slightly different speed for a while. This can't be seen as a jump,
// and it also makes up for the missing decimals: 31.5 BPM are sent as 31 and 32 in turn.
// What it can't see is that Eos is up to 0.2 % off at some speeds. So the effect is restarted from time to time, at the
// moment its cycle begins anyway.
//
// SyncController has one of these for each effect.
class EffectSync : public QObject
{
	Q_OBJECT

	// number of the effect, 0 if none is chosen
	Q_PROPERTY(double effect READ getEffect WRITE setEffect NOTIFY settingsChanged)
	// part of the tempo, one of getSpeeds(), i.e. "1/8" for one cycle in eight beats
	Q_PROPERTY(QString speed READ getSpeed WRITE setSpeed NOTIFY settingsChanged)
	// how the effect is restarted: "submaster", "channels", "messages" or "none"
	Q_PROPERTY(QString restart READ getRestart WRITE setRestart NOTIFY settingsChanged)
	Q_PROPERTY(int submaster READ getSubmaster WRITE setSubmaster NOTIFY settingsChanged)
	Q_PROPERTY(QString channels READ getChannels WRITE setChannels NOTIFY settingsChanged)
	Q_PROPERTY(QString offMessage READ getOffMessage WRITE setOffMessage NOTIFY settingsChanged)
	Q_PROPERTY(QString onMessage READ getOnMessage WRITE setOnMessage NOTIFY settingsChanged)
	// false if something is missing, then it is not started
	Q_PROPERTY(bool ready READ isReady NOTIFY settingsChanged)

	Q_PROPERTY(bool active READ isActive NOTIFY stateChanged)
	Q_PROPERTY(QString status READ getStatus NOTIFY stateChanged)

public:
	static const int DEFAULT_LEAD_TIME;  // in ms

	using Send = std::function<void(const QString& path, const QString& argument)>;

	// tempo returns the current tempo, or 0 if there is none
	// - clock returns the time in s
	EffectSync(const Send& send, const std::function<double()>& tempo, const std::function<double()>& clock = nullptr,
			   QObject* parent = nullptr);

	double getEffect() const { return m_effect; }
	void setEffect(double value);
	QString getSpeed() const { return m_speed; }
	void setSpeed(const QString& value);
	QString getRestart() const { return m_restart; }
	void setRestart(const QString& value);
	int getSubmaster() const { return m_submaster; }
	void setSubmaster(int value);
	QString getChannels() const { return m_channels; }
	void setChannels(const QString& value);
	QString getOffMessage() const { return m_offMessage; }
	void setOffMessage(const QString& value);
	QString getOnMessage() const { return m_onMessage; }
	void setOnMessage(const QString& value);
	bool isReady() const;

	// these are the same for all effects, so they don't belong to the state:
	// everything is sent this much earlier, because the console and the lights need some time (in ms)
	int getLeadTime() const { return m_leadTime; }
	void setLeadTime(int value);
	// the effect is restarted after this time (in s, 0 = never)
	void setRenewTime(double value) { m_renewTime = value; }

	// all settings
	QVariantMap getState() const;
	void setState(const QVariantMap& state);

	// returns if the effect follows the beat, or is about to start
	bool isActive() const { return m_state != Stopped; }
	QString getStatus() const;

	// while it is muted nothing is sent, but the position is still known
	void setMuted(bool value);

	// this moment, or the one that many ms ago, is the first beat of a cycle
	void markFirstBeat(int delay = 0);
	// the same for each following tap. Counts from the first beat, so it also works if the tempo has just changed.
	void markNextTap(int delay);
	// this moment is a beat, but it is not known which one
	void markBeat();
	// sets the number of beats since the first one, i.e. from the detected beats. The effect moves there smoothly.
	void setBeats(double beats);
	// the same number, without what was moved by hand
	double getBeats() const { return getBeats(m_clock()) - m_shift; }
	// moves the effect to the beat: small differences are corrected smoothly, for others it is restarted
	void start();
	// begins the cycle of the effect again, to be called after markFirstBeat(). It doesn't matter where the effect seems
	// to be, because the user sees that it is wrong. An effect that can't be restarted is only moved, like with start().
	void restart();

	// replaces the clock and the function that waits (in seconds), for the tests
	void setClock(const std::function<double()>& clock, const std::function<void(double)>& wait)
	{
		m_clock = clock; m_wait = wait; m_timer.stop(); m_usesTimer = false;
	}

public slots:
	// all possible values, the most common ones first
	static QStringList getSpeeds();
	// returns the number of beats of a cycle
	double getBeatsPerCycle() const { return 1 / m_rate; }
	// returns the speed of the effect at the current tempo, or 0 if there is no tempo
	double getEffectBpm() const { return m_getTempo() * m_rate; }

	// moves the effect by a part of a beat, for adjusting it by eye. This works for an effect that was started at the
	// console as well.
	void shift(double beats);

	// stops following, the effect keeps running at the console with its normal speed
	// - to be called while messages can still be sent
	void stop();

	// sends what is due, called by a timer
	void update();

signals:
	void settingsChanged();
	void stateChanged();

private:
	enum State { Stopped, Waiting, SwitchedOff, Following };

	template<typename T> bool change(T& member, const T& value);
	void setRunning(State state);
	double getBeats(double time) const { return m_beats + (time - m_beatTime) * m_tempo / 60; }
	// returns how far the effect is behind the beat, in cycles from -0.5 to 0.5
	double getError() const;
	// brings the position and the beats up to the current time
	void advance();
	void follow();
	void sendCommand(const QString& command) { m_send("/eos/user/0/newcmd", command + " #"); }
	void sendBpm(int bpm);
	void switchEffect(bool on);
	// if the effect is just switched off for a restart, this switches it on again (may block for the length of the pause)
	void finishRestart();
	// leaves the effect at the console as it should go on without corrections: switched on and with its normal speed
	void settle();

	const Send m_send;
	const std::function<double()> m_getTempo;
	std::function<double()> m_clock;
	std::function<void(double)> m_wait;
	QTimer m_timer;
	bool m_usesTimer;

	// settings
	double m_effect;
	QString m_speed;
	double m_rate;  // m_speed as a number, cycles per beat
	QString m_restart;
	int m_submaster;
	QString m_channels;
	QString m_offMessage;
	QString m_onMessage;
	int m_leadTime;
	double m_renewTime;

	State m_state;
	bool m_muted;
	double m_time;  // of the last update
	double m_tempo;  // 0 if it was never known
	double m_beats, m_beatTime;  // number of beats at this time
	double m_shift;  // part of m_beats that was added by hand
	double m_startTime;  // when the effect was started the last time
	double m_tapBeat, m_tapTime;  // the same for the last tap that was counted
	double m_startBeat;  // the effect starts at this beat
	double m_position;  // of the effect, in cycles
	int m_sentBpm;  // 0 if unknown
	bool m_isOff;  // true between the two messages of a restart
	double m_offTime;  // time of the first one
	int m_direction;  // 1 while the effect has to catch up, -1 while it has to fall back
	bool m_isFast;  // true while a larger difference is corrected
};

#endif // EFFECTSYNC_H
