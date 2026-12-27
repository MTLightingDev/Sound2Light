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

#include "QAudioInputWrapper.h"

#include "utils.h"

#include <QList>
#include <QVector>
#include <QByteArray>
#include <QDebug>
#include <QtMultimedia/QAudioFormat>
#include <QtMultimedia/QAudioInput>
#include <QtMultimedia/QAudioDeviceInfo>

#include <QtEndian>
#include <cstring>

QAudioInputWrapper::QAudioInputWrapper(MonoAudioBuffer *buffer)
    : AudioInputInterface(buffer)
    , m_audioInput(nullptr)
    , m_audioIODevice(nullptr)
    , m_testSignal(TestSignal::None)
    , m_testSamples(0)
{
    // Set up the desired format for mono audio input (Qt5 API)
    m_desiredAudioFormat.setSampleRate(44100);
    m_desiredAudioFormat.setChannelCount(1);  // mono
    m_desiredAudioFormat.setSampleSize(16);
    m_desiredAudioFormat.setCodec("audio/pcm");  // required, a format without codec is never valid
    m_desiredAudioFormat.setSampleType(QAudioFormat::SignedInt);
    m_desiredAudioFormat.setByteOrder(QAudioFormat::LittleEndian);

    m_testTimer.setTimerType(Qt::PreciseTimer);
    connect(&m_testTimer, &QTimer::timeout, this, &QAudioInputWrapper::testSignalReady);
}

QAudioInputWrapper::~QAudioInputWrapper()
{
	closeInput();
}

void QAudioInputWrapper::closeInput()
{
	m_testTimer.stop();
	if (m_audioInput) {
		m_audioInput->stop();
	}
	if (m_audioIODevice && m_audioIODevice->isOpen()) {
		disconnect(m_audioIODevice, &QIODevice::readyRead, this, &QAudioInputWrapper::audioDataReady);
		m_audioIODevice->close();
	}
	delete m_audioInput;
	m_audioInput = nullptr;
	m_audioIODevice = nullptr;
}

QStringList QAudioInputWrapper::getAvailableInputs() const
{
    // get List of input device names from Qt5 API (QAudioDeviceInfo)
    QStringList deviceList;
    const QList<QAudioDeviceInfo> devices = QAudioDeviceInfo::availableDevices(QAudio::AudioInput);
    for (const QAudioDeviceInfo &device : devices) {
        deviceList.append(device.deviceName());
    }
    return deviceList + TestSignal::names();
}

QString QAudioInputWrapper::getDefaultInputName() const
{
    const QAudioDeviceInfo defaultDevice = QAudioDeviceInfo::defaultInputDevice();
    return defaultDevice.isNull() ? QString("") : defaultDevice.deviceName();
}

void QAudioInputWrapper::setInputByName(const QString &inputName)
{
    closeInput();

    m_testSignal = TestSignal::fromName(inputName);
    if (m_testSignal != TestSignal::None) {
        qInfo() << "Audio input:" << inputName;
        m_activeInputName = inputName;
        m_testSamples = 0;
        m_testClock.start();
        m_testTimer.start(10);
        return;
    }

    // Get device info of new input (Qt5 API):
    const QList<QAudioDeviceInfo> devices = QAudioDeviceInfo::availableDevices(QAudio::AudioInput);
    QAudioDeviceInfo selectedDevice = QAudioDeviceInfo::defaultInputDevice();
    for (const QAudioDeviceInfo &device : devices) {
        if (device.deviceName() == inputName) {
            selectedDevice = device;
            break;
        }
    }

    // check if desired format is supported:
    if (!selectedDevice.isFormatSupported(m_desiredAudioFormat)) {
        qWarning() << "Desired audio format not supported, using preferred format.";
        qWarning() << "Current device:" << selectedDevice.preferredFormat();
        m_actualAudioFormat = selectedDevice.preferredFormat();
        // the analysis assumes 44.1 kHz, so keep that sample rate if the device allows it:
        QAudioFormat formatWithDesiredRate = m_actualAudioFormat;
        formatWithDesiredRate.setSampleRate(m_desiredAudioFormat.sampleRate());
        if (selectedDevice.isFormatSupported(formatWithDesiredRate)) {
            m_actualAudioFormat = formatWithDesiredRate;
        } else {
            qWarning() << "Sample rate is not 44100 Hz, detected frequencies and BPM will be off.";
        }
    } else {
        m_actualAudioFormat = m_desiredAudioFormat;
    }

    // without the name of the device, it can contain the name of a person:
    qInfo() << "Audio input format:" << m_actualAudioFormat;

    // create new input:
    m_activeInputName = selectedDevice.deviceName();
    m_deviceName = m_activeInputName;
    m_audioInput = new QAudioInput(selectedDevice, m_actualAudioFormat, this);
    m_audioInput->setVolume(1.0);
    m_audioIODevice = m_audioInput->start();
    if (!m_audioIODevice) {
        // for example if the device was unplugged, or the system doesn't allow access to the microphone
        qWarning() << "The audio input could not be opened, error" << m_audioInput->error();
        return;
    }
    connect(m_audioIODevice, &QIODevice::readyRead, this, &QAudioInputWrapper::audioDataReady);
}

qreal QAudioInputWrapper::getVolume() const
{
	if (!m_audioInput) return 0.0;
	return m_audioInput->volume();
}

void QAudioInputWrapper::setVolume(const qreal &value)
{
	if (!m_audioInput) return;
	m_audioInput->setVolume(limit(0, value, 1));
}

void QAudioInputWrapper::audioDataReady()
{
	// read data from input as QByteArray:
    QByteArray data = m_audioIODevice->readAll();

    const int bytesPerSample = m_actualAudioFormat.sampleSize() / 8; // Qt5 API
    if (bytesPerSample <= 0) return;

    const std::size_t numSamples = std::size_t(data.size()) / std::size_t(bytesPerSample);
    QVector<qreal> realData(numSamples);

    const char *ptr = data.constData();
    const bool isLittleEndian = (m_actualAudioFormat.byteOrder() == QAudioFormat::LittleEndian);

    for (std::size_t i = 0; i < numSamples; ++i) {
        qreal scaled = 0.0;
        switch (m_actualAudioFormat.sampleType()) {
        case QAudioFormat::SignedInt:
            if (bytesPerSample == 2) {
                qint16 pcm = isLittleEndian
                    ? qFromLittleEndian<qint16>(reinterpret_cast<const uchar*>(ptr))
                    : qFromBigEndian<qint16>(reinterpret_cast<const uchar*>(ptr));
                scaled = qreal(pcm) / 32768.0;
            } else if (bytesPerSample == 4) {
                qint32 pcm = isLittleEndian
                    ? qFromLittleEndian<qint32>(reinterpret_cast<const uchar*>(ptr))
                    : qFromBigEndian<qint32>(reinterpret_cast<const uchar*>(ptr));
                scaled = qreal(pcm) / 2147483648.0; // 2^31
            } else if (bytesPerSample == 1) {
                // 8-bit signed PCM (rare)
                const qint8 pcm = *reinterpret_cast<const qint8*>(ptr);
                scaled = qreal(pcm) / 128.0;
            }
            break;
        case QAudioFormat::UnSignedInt:
            if (bytesPerSample == 1) {
                const quint8 pcm = *reinterpret_cast<const quint8*>(ptr);
                scaled = (qreal(int(pcm) - 128) / 128.0);
            } else if (bytesPerSample == 2) {
                quint16 pcm = isLittleEndian
                    ? qFromLittleEndian<quint16>(reinterpret_cast<const uchar*>(ptr))
                    : qFromBigEndian<quint16>(reinterpret_cast<const uchar*>(ptr));
                // center at 0 and scale
                scaled = (qreal(int(pcm) - 32768) / 32768.0);
            } else if (bytesPerSample == 4) {
                quint32 pcm = isLittleEndian
                    ? qFromLittleEndian<quint32>(reinterpret_cast<const uchar*>(ptr))
                    : qFromBigEndian<quint32>(reinterpret_cast<const uchar*>(ptr));
                scaled = (qreal(qint64(pcm) - 2147483648LL) / 2147483648.0);
            }
            break;
        case QAudioFormat::Float:
            if (bytesPerSample == 4) {
                quint32 raw = isLittleEndian
                    ? qFromLittleEndian<quint32>(reinterpret_cast<const uchar*>(ptr))
                    : qFromBigEndian<quint32>(reinterpret_cast<const uchar*>(ptr));
                float f;
                std::memcpy(&f, &raw, sizeof(float));
                scaled = qreal(f);
            }
            break;
        default:
            scaled = 0.0;
            break;
        }
        realData[i] = scaled;
        ptr += bytesPerSample;
    }

    // Call MonoAudioBuffer as next element in the processing chain:
	m_buffer->putSamples(realData, m_actualAudioFormat.channelCount());
}

void QAudioInputWrapper::testSignalReady()
{
	const qint64 due = m_testClock.nsecsElapsed() / 1000 * TestSignal::SAMPLE_RATE / 1000000;
	// after a long pause, for example if the computer was asleep, only the newest second is of interest:
	m_testSamples = qMax(m_testSamples, due - TestSignal::SAMPLE_RATE);

	QVector<qreal> samples(int(due - m_testSamples));
	for (qreal& sample : samples) sample = TestSignal::sampleAt(m_testSignal, m_testSamples++);
	m_buffer->putSamples(samples, 1);
}
