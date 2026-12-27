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

#ifndef TESTSIGNAL_H
#define TESTSIGNAL_H

#include <QStringList>

// Generated audio with a known tempo and known frequencies, to try out triggers and tempo detection
// without a sound source. QAudioInputWrapper offers these signals like input devices.
//
// Metronome: a short click on every beat, higher on the first beat of each bar.
// Music: 18 bars that repeat. A kick drum plays on every beat, and every four bars one more band joins in,
// so that it can be seen which trigger reacts to what. The last two bars are silent.
//   bars  1 - 4   kick drum             (bass)
//   bars  5 - 8   + chords              (low mid)
//   bars  9 - 12  + melody              (high mid)
//   bars 13 - 16  + hi-hat              (high)
//   bars 17 - 18  nothing               (silence, which needs 2.5 seconds by default)
namespace TestSignal {

	enum Type { None, Metronome, Music };

	static const int SAMPLE_RATE = 44100;  // the analysis assumes this rate
	static const int METRONOME_BPM = 120;
	static const int MUSIC_BPM = 128;
	static const int MUSIC_BARS = 18;

	// names shown in the list of inputs
	QStringList names();
	// returns None if it is not the name of a test signal
	Type fromName(const QString& name);

	// returns the sample with this index in the range [-1...1], always the same for the same index
	double sampleAt(Type type, qint64 index);
}

#endif // TESTSIGNAL_H
