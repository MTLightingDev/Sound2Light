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

#include "TestSignal.h"

#include <QtMath>

static const int BEATS_PER_BAR = 4;

static double sine(double frequency, double t) { return qSin(2 * M_PI * frequency * t); }

// White noise that depends only on the index
static double noise(qint64 index)
{
	quint64 x = quint64(index) * Q_UINT64_C(0x9E3779B97F4A7C15);
	x = (x ^ (x >> 30)) * Q_UINT64_C(0xBF58476D1CE4E5B9);
	x = (x ^ (x >> 27)) * Q_UINT64_C(0x94D049BB133111EB);
	return double((x ^ (x >> 31)) >> 32) / 2147483648.0 - 1.0;
}

static double metronome(int beat, double t)
{
	const bool accent = (beat % BEATS_PER_BAR == 0);
	return 0.7 * qExp(-t * 60) * sine(accent ? 1500 : 1000, t);
}

static double music(int beat, double t, double beatLength, qint64 index)
{
	const int bar = beat / BEATS_PER_BAR;
	if (bar >= 16) return 0.0;

	double value = 0.5 * qExp(-t * 12) * sine(70, t);
	if (bar >= 4) {
		// one chord per bar, played on every beat. The first note is the loudest, it lies in the default low mid band.
		static const double chords[4][3] = {{392, 330, 494}, {392, 330, 440}, {440, 349, 523}, {370, 294, 440}};
		value += 0.28 * qExp(-t * 5) * sine(chords[bar % 4][0], t);
		value += 0.05 * qExp(-t * 5) * (sine(chords[bar % 4][1], t) + sine(chords[bar % 4][2], t));
	}
	if (bar >= 8) {
		// two notes per beat
		static const double melody[8] = {988, 1175, 988, 880, 1047, 988, 880, 1175};
		const int note = beat * 2 + (t >= beatLength / 2 ? 1 : 0);
		const double noteTime = fmod(t, beatLength / 2);
		value += 0.17 * qExp(-noteTime * 8) * sine(melody[note % 8], noteTime);
	}
	if (bar >= 12 && t >= beatLength / 2) {
		// between the beats, a metallic tone with some noise
		const double hatTime = t - beatLength / 2;
		value += qExp(-hatTime * 15) * (0.18 * sine(5000, hatTime) + 0.07 * sine(6700, hatTime) + 0.04 * noise(index));
	}
	return value;
}

QStringList TestSignal::names()
{
	return {QString("Test: Metronome %1 BPM").arg(METRONOME_BPM), QString("Test: Music %1 BPM").arg(MUSIC_BPM)};
}

TestSignal::Type TestSignal::fromName(const QString& name)
{
	switch (names().indexOf(name)) {
	case 0: return Metronome;
	case 1: return Music;
	default: return None;
	}
}

double TestSignal::sampleAt(Type type, qint64 index)
{
	if (type == None) return 0.0;
	const double beatLength = 60.0 / (type == Metronome ? METRONOME_BPM : MUSIC_BPM);
	const double time = double(index) / SAMPLE_RATE;
	const qint64 beat = qint64(time / beatLength);
	const double t = time - beat * beatLength;  // since the start of the beat
	const double value = (type == Metronome) ? metronome(int(beat % BEATS_PER_BAR), t)
											 : music(int(beat % (MUSIC_BARS * BEATS_PER_BAR)), t, beatLength, index);
	return qBound(-1.0, value, 1.0);
}
