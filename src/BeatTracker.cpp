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

#include "BeatTracker.h"

#include <cmath>

static const double MIN_CLARITY = 2;  // music has 4 to 12
static const double MAX_ERROR = 0.15;  // in beats, more than this doesn't fit
static const double MAX_TEMPO_ERROR = 0.03;
static const double ADJUSTMENT = 0.25;  // part of a difference that is corrected by each result
static const int RESULTS_TO_FIND = 4, RESULTS_TO_MOVE = 10;  // four per second

// from -0.5 to 0.5
static double fromNearest(double beats) { return beats - std::round(beats); }

void BeatTracker::reset()
{
	m_bpm = m_beats = m_time = m_offset = 0;
	m_nextBpm = m_nextTime = 0;
	m_nextCount = 0;
}

BeatTracker::Change BeatTracker::add(double now, const BPMDetector::Beat& beat)
{
	if (beat.bpm <= 0 || beat.clarity < MIN_CLARITY) {
		m_nextCount = 0;
		return Nothing;
	}
	const double time = now - beat.age;
	if (isLocked()) {
		const double error = fromNearest(getBeats(time) + m_offset);
		if (qAbs(error) < MAX_ERROR && qAbs(beat.bpm / m_bpm - 1) < MAX_TEMPO_ERROR) {
			m_beats = getBeats(now) - error * ADJUSTMENT;
			m_time = now;
			m_bpm += (beat.bpm - m_bpm) * ADJUSTMENT;
			m_nextCount = 0;
			return Nothing;
		}
	}

	const bool fits = m_nextCount > 0 && qAbs(beat.bpm / m_nextBpm - 1) < MAX_TEMPO_ERROR
		&& qAbs(fromNearest((time - m_nextTime) * beat.bpm / 60)) < MAX_ERROR;
	m_nextCount = fits ? m_nextCount + 1 : 1;
	m_nextBpm = beat.bpm;
	m_nextTime = time;
	if (m_nextCount < (isLocked() ? RESULTS_TO_MOVE : RESULTS_TO_FIND)) return Nothing;

	const Change change = isLocked() ? Moved : Found;
	m_beats = std::round(getBeats(time));
	m_time = time;
	m_bpm = beat.bpm;
	m_offset = 0;
	m_nextCount = 0;
	return change;
}

void BeatTracker::moveByHalf()
{
	m_beats += 0.5;
	m_offset = m_offset > 0 ? 0 : 0.5;
}
