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

#ifndef BEATTRACKER_H
#define BEATTRACKER_H

#include "BPMDetector.h"

// Counts the beats of the music, from what BPMDetector::findBeat() returns a few times per second.
//
// It needs a few results that fit together before it trusts them. After that, small differences only move it a little,
// and it keeps counting if nothing is found, i.e. in a break. If the results fit together but not to the count for some
// time, there is another song, and it moves there at once.
// It doesn't know which beat is the first of a bar.
class BeatTracker
{
public:
	enum Change { Nothing, Found, Moved };

	BeatTracker() { reset(); }
	void reset();

	// all times in s
	Change add(double now, const BPMDetector::Beat& beat);

	bool isLocked() const { return m_bpm > 0; }
	double getBpm() const { return m_bpm; }
	// the number of beats, a whole one is on the beat
	double getBeats(double time) const { return m_beats + (time - m_time) * m_bpm / 60; }
	// if the beat was found between the real ones, this moves it by a half
	void moveByHalf();

private:
	double m_bpm;  // 0 if there is no beat
	double m_beats, m_time;  // number of beats at this time
	double m_offset;  // 0.5 after moveByHalf(), otherwise 0
	double m_nextBpm, m_nextTime;  // the last result that didn't fit, and the time of its beat
	int m_nextCount;  // number of results that fit to it
};

#endif // BEATTRACKER_H
