// Copyright (c) 2016 Electronic Theatre Controls, Inc., http://www.etcconnect.com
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

#include "TriggerGenerator.h"

#include "OSCNetworkManager.h"

#include <QSettings>
#include <QtMath>

// returns the name of a trigger as it is shown in the main window
static QString getLogName(const QString& name)
{
	if (name == "envelope") return "Level";
	return name.left(1).toUpper() + name.mid(1);
}

TriggerGenerator::TriggerGenerator(QString name, OSCNetworkManager* osc, bool isBandpass, bool invert, int midFreq)
    : TriggerGeneratorInterface(isBandpass)
	, m_name(name)
    , m_osc(osc)
	, m_invert(invert)
    , m_mute(false)
	, m_midFreq(midFreq)
	, m_defaultMidFreq(midFreq)
	, m_width(0.1)
	, m_threshold(0.5)
	, m_isActive(false)
	, m_lastValue(0)
	, m_resendLevel(false)
	, m_oscParameters()
    , m_filter(osc, m_oscParameters, m_mute, getLogName(name))
{
	resetParameters();
}

// toggles mute on and off
void TriggerGenerator::toggleMute()
{
    setMute(!m_mute);
}

// sets if this trigger is muted
void TriggerGenerator::setMute(bool mute)
{
    if (mute) releaseLevel();
    m_mute = mute;
    m_filter.setMute(m_mute);
    m_osc->sendMessage("/s2l/out/" + m_name + "/mute", (m_mute ? "1" : "0"), true);
}

void TriggerGenerator::releaseOutput()
{
	m_filter.releaseOutput();
	releaseLevel();
}

void TriggerGenerator::releaseForNewTarget()
{
	m_filter.releaseForNewTarget();
	releaseLevel();
}

void TriggerGenerator::releaseLevel()
{
	if (m_pendingLevelMessage.isEmpty()) return;
	const MessageLog::Origin origin(m_osc->getLog(), getLogName(m_name));
	m_osc->sendMessage(m_levelReleaseMessage);
	m_pendingLevelMessage.clear();
	// a steady level would otherwise not be sent again when the output is switched on:
	m_resendLevel = true;
}

bool TriggerGenerator::checkForTrigger(ScaledSpectrum &spectrum, bool forceRelease)
{
	qreal value;
	if (m_isBandpass) {
		value = spectrum.getMaxLevel(m_midFreq, m_width);
	} else {
		value = spectrum.getMaxLevel();
	}
	if (m_invert) value = 1 - value;

    // check for trigger:
    if ((!m_isActive && value >= m_threshold) && !forceRelease) {
		// activate trigger:
		m_isActive = true;
		m_filter.triggerOn();
    } else if ((m_isActive && value < m_threshold) || forceRelease) {
		// release trigger:
		m_isActive = false;
		m_filter.triggerOff();
    }

    // the target was changed (i.e. by another preset), don't leave the old one at its last value:
	if (m_pendingLevelMessage != m_oscParameters.getLevelMessage()) releaseLevel();

    // send level if levelMessage is set and band is not muted:
	// and if difference to last value is greater than 0.001, or if the level was released since:
    qreal diff = qAbs(m_lastValue - value);
    if ((diff > 0.001 || m_resendLevel) && !m_oscParameters.getLevelMessage().isEmpty() && m_threshold > 0 && !m_mute
			&& m_osc->getEnabled()) {
        qreal valueUnderThreshold = limit(0, (value / m_threshold), 1);
        qreal minValue = m_oscParameters.getMinLevelValue();
        qreal maxValue = m_oscParameters.getMaxLevelValue();
        qreal scaledValue = minValue + valueUnderThreshold * (maxValue - minValue);
        QString oscMessage = m_oscParameters.getLevelMessage() + QString::number(scaledValue, 'f', 3);
        const MessageLog::Origin origin(m_osc->getLog(), getLogName(m_name), true);
        m_osc->sendMessage(oscMessage);
        m_resendLevel = false;
        // remember how to release this target, the parameters may change until then:
        m_levelReleaseMessage = m_oscParameters.getLevelMessage() + QString::number(minValue, 'f', 3);
        m_pendingLevelMessage = (oscMessage == m_levelReleaseMessage) ? QString() : m_oscParameters.getLevelMessage();
    }

	m_lastValue = value;
    return m_isActive;
}

void TriggerGenerator::save(QSettings& settings) const
{
    settings.setValue(m_name + "/mute", m_mute);
    settings.setValue(m_name + "/threshold", m_threshold);
	settings.setValue(m_name + "/midFreq", m_midFreq);
	settings.setValue(m_name + "/width", m_width);
	m_filter.save(m_name, settings);
	m_oscParameters.save(m_name, settings);
}

void TriggerGenerator::restore(QSettings& settings)
{
    m_mute = settings.value(m_name + "/mute", false).toBool();
    if (m_mute) releaseLevel();
    m_filter.setMute(m_mute);
	setThreshold(settings.value(m_name + "/threshold").toReal());
	setMidFreq(settings.value(m_name + "/midFreq").toReal());
	setWidth(settings.value(m_name + "/width").toReal());
	m_filter.restore(m_name, settings);
    m_oscParameters.restore(m_name, settings);
}

TriggerGenerator::Defaults TriggerGenerator::getDefaults() const
{
	if (m_isBandpass) return {m_defaultMidFreq, 0.1, 0.5, 0.0, 0.0, 0.0};
	if (!m_invert) return {m_defaultMidFreq, 0.1, 0.1, 0.5, 2.0, 0.0};  // Level
	return {m_defaultMidFreq, 0.1, 0.9, 2.5, 1.0, 0.0};  // Silence
}

void TriggerGenerator::resetParameters()
{
	const Defaults defaults = getDefaults();
	setMidFreq(defaults.midFreq);
	setWidth(defaults.width);
	setThreshold(defaults.threshold);
	m_filter.setOnDelay(defaults.onDelay);
	m_filter.setOffDelay(defaults.offDelay);
	m_filter.setMaxHold(defaults.maxHold);
	m_mute = false;
	m_filter.setMute(m_mute);
	m_oscParameters.resetParameters();
}
