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

#ifndef QAUDIOINPUTWRAPPER_H
#define QAUDIOINPUTWRAPPER_H

#include "AudioInputInterface.h"
#include "MonoAudioBuffer.h"
#include "TestSignal.h"

#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <QStringList>
#include <QTimer>
#include <QtMultimedia/QAudioFormat>
#include <QtMultimedia/QAudioInput>
#include <QtMultimedia/QAudioDeviceInfo>


// An AudioInputInterface implementation with Qt Multimedia (QAudioInput)
// see AudioInputInterface.h for documentation of overridden functions
class QAudioInputWrapper : public QObject, public AudioInputInterface
{
	Q_OBJECT
	friend struct TestAccess;  // used by the automated tests, see tests/TestApp.h

public:
	explicit QAudioInputWrapper(MonoAudioBuffer* m_buffer);
	~QAudioInputWrapper() override;

	// the devices, followed by the test signals
	QStringList getAvailableInputs() const override;

	QString getDefaultInputName() const override;

	QString getActiveInputName() const override { return m_activeInputName; }
	void setInputByName(const QString& name) override;
	// the last device, because a forgotten test signal would send messages to the console at the next start
	QString getInputNameToSave() const override { return m_deviceName; }
	bool isOpen() const override { return m_audioIODevice != nullptr || m_testTimer.isActive(); }

	qreal getVolume() const override;
	void setVolume(const qreal& value) override;


private slots:
	// Converts the incoming QByteArray to QVector<qreal>
	// and scales down the values to [-1...1]
	// - called by Qt singal when audio data is ready
	void audioDataReady();

	// passes the part of the test signal to the buffer that is due since the last call
	void testSignalReady();

protected:
	QAudioFormat	m_desiredAudioFormat;  // the desired audio format, may not be available
	QAudioFormat	m_actualAudioFormat;  // the actual audio format used for recording
	QAudioInput*	m_audioInput;  // a pointer to the used audio input object
	QIODevice*		m_audioIODevice;  // a pointer to the stream like "device" used while recording
	QString			m_activeInputName;  // the name of the active audio input
	QString			m_deviceName;  // the name of the last used device, never a test signal

	TestSignal::Type	m_testSignal;  // the active test signal, or None
	QTimer			m_testTimer;  // calls testSignalReady() while a test signal is active
	QElapsedTimer	m_testClock;  // time since the test signal was started
	qint64			m_testSamples;  // number of samples of the test signal that are already used

private:
	// closes the device or stops the test signal
	void closeInput();
};

#endif // QAUDIOINPUTWRAPPER_H
