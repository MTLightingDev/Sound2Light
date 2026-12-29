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

#include "TriggerGuiController.h"

#include "FFTAnalyzer.h"
#include "ScaledSpectrum.h"

TriggerGuiController::TriggerGuiController(TriggerGenerator *trigger, QObject *parent)
    : QObject(parent)
    , m_trigger(trigger)
{
    // connect on and off signals of TriggerFilter with the signals of this controller:
    connect(&(trigger->getTriggerFilter()), SIGNAL(onSignalSent()), this, SIGNAL(triggerOn()));
	connect(&(trigger->getTriggerFilter()), SIGNAL(offSignalSent()), this, SIGNAL(triggerOff()));
	connect(&(trigger->getTriggerFilter()), SIGNAL(onSignalSent()), this, SIGNAL(activeChanged()));
	connect(&(trigger->getTriggerFilter()), SIGNAL(offSignalSent()), this, SIGNAL(activeChanged()));
}

QVariantMap TriggerGuiController::getDefaults() const
{
	const TriggerGenerator::Defaults defaults = m_trigger->getDefaults();
	return {{"midFreq", defaults.midFreq}, {"width", defaults.width}, {"threshold", defaults.threshold},
			{"onDelay", defaults.onDelay}, {"offDelay", defaults.offDelay}, {"maxHold", defaults.maxHold}};
}

QVariantMap TriggerGuiController::getState() const
{
	return {{"midFreq", getMidFreq()}, {"width", getWidth()}, {"threshold", getThreshold()},
			{"onDelay", getOnDelay()}, {"offDelay", getOffDelay()}, {"maxHold", getMaxHold()}, {"mute", getMute()},
			{"message", QVariantList{getOnMessage(), getOffMessage(), getLevelMessage(),
									 getMinLevelValue(), getMaxLevelValue(), getLabelText()}}};
}

void TriggerGuiController::setState(const QVariantMap& state)
{
	const QVariantMap current = getState();
	auto isNew = [&](const char* key) { return state[key] != current[key]; };
	if (isNew("midFreq")) setMidFreq(state["midFreq"].toInt());
	if (isNew("width")) setWidth(state["width"].toReal());
	if (isNew("threshold")) setThreshold(state["threshold"].toReal());
	if (isNew("onDelay")) setOnDelay(state["onDelay"].toReal());
	if (isNew("offDelay")) setOffDelay(state["offDelay"].toReal());
	if (isNew("maxHold")) setMaxHold(state["maxHold"].toReal());
	if (isNew("message")) {
		const QVariantList m = state["message"].toList();
		m_trigger->releaseForNewTarget();
		setOscMessages(m[0].toString(), m[1].toString(), m[2].toString(), m[3].toReal(), m[4].toReal(), m[5].toString());
	}
	if (isNew("mute")) setMute(state["mute"].toBool());
}

void TriggerGuiController::resetParameters()
{
	m_trigger->resetParameters();
	emit parameterChanged();
	emit oscLabelTextChanged();
	emit muteChanged();
}

qreal TriggerGuiController::getMidFreqNormalized() const
{
	// TODO: remove dependency from ScaledSpectrum constants
	ScaledSpectrum spectrum(SCALED_SPECTRUM_BASE_FREQ, SCALED_SPECTRUM_LENGTH);
	int index = spectrum.getIndexForFreq(m_trigger->getMidFreq());
	qreal normalized = index / qreal(SCALED_SPECTRUM_LENGTH);
	return normalized;
}

void TriggerGuiController::setMidFreqNormalized(const qreal &value)
{
	// TODO: remove dependency from ScaledSpectrum constants
	ScaledSpectrum spectrum(SCALED_SPECTRUM_BASE_FREQ, SCALED_SPECTRUM_LENGTH);
	double freq = spectrum.getFreqAtPosition(value);
	setMidFreq(freq);
}
