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

#include "MainController.h"

#include "DiagnosticLog.h"
#include "QAudioInputWrapper.h"
#include "TriggerGenerator.h"
#include "TriggerGuiController.h"
#include "OSCNetworkManager.h"
#include "PlotItem.h"

#include <QtMath>
#include <algorithm>
#include <QMouseEvent>
#include <QTouchEvent>
#include <QQmlContext>
#include <QSettings>
#include <QQuickItem>
#include <QQmlComponent>
#include <QStandardPaths>
#include <QDateTime>
#include <QScreen>
#include <QFileDialog>
#include <QSaveFile>
#include <QMessageBox>
#include <QRegularExpression>


// time between a change and the autosave in ms
static const int AUTOSAVE_DELAY = 3000;

// Settings that belong to a preset, but also to the console or the window. Undo leaves them as they are, unless a whole
// preset is undone.
static const QStringList LIVE_KEYS{"consoleType", "waveformVisible"};

MainController::MainController(QQmlApplicationEngine* qmlEngine, QObject *parent)
	: QObject(parent)
	, m_qmlEngine(qmlEngine)
    , m_buffer(NUM_SAMPLES*4) // more buffer so the bpm detector can get overlaping data
    , m_audioInput(nullptr)
	, m_fft(m_buffer, m_triggerContainer)
	, m_osc()
	, m_consoleType("Eos")
	, m_undoHistory(LIVE_KEYS)
	, m_groupingChanges(false)
	, m_replacingPreset(false)
	, m_moveToTrash([](const QString& fileName) { return QFile::moveToTrash(fileName); })
	, m_oscMapping(this)
    , m_lowSoloMode(false)
    , m_bpmOSC(m_osc)
    , m_bpm(m_buffer, &m_bpmOSC)
    , m_bpmTap(&m_bpmOSC)
    , m_bpmActive(false)
    , m_effectSync([this](const QString& path, const QString& argument) {
        const MessageLog::Origin origin(m_osc.getLog(), "Tempo");
        argument.isEmpty() ? m_osc.sendMessage(path) : m_osc.sendMessage(path, argument);
    }, {[this] { return double(getBPM()); }, [this] { return m_autoBpm; },
        [this] { return m_osc.getEnabled() && m_osc.isConnected(); }})
    , m_beatUpdates(0)
    , m_waveformVisible(true)
    , m_autoBpm(false)
    , m_triggerValuesVisible(false)
    , m_triggerAreaHeight(400)
    , m_liveView(true)
    , m_showView(false)
{
	PlotItem::registerType();
	qApp->installEventFilter(this);

	m_autosaveTimer.setSingleShot(true);
	m_autosaveTimer.setInterval(AUTOSAVE_DELAY);
	connect(&m_autosaveTimer, &QTimer::timeout, this, [this] { savePresetIndependentSettings(); autosave(); });

	m_audioInput = new QAudioInputWrapper(&m_buffer);

	initializeGenerators();
	connectGeneratorsWithGui();

	connect(&m_undoHistory, &UndoHistory::changed, this, &MainController::undoChanged);
	rememberSavedPreset();
	m_undoHistory.reset(PresetState{getUndoValues(), m_currentPresetFilename});

	connect(&m_displayTimer, &QTimer::timeout, this, &MainController::displayUpdate);

	m_qmlEngine->rootContext()->setContextProperty("messageLog", &m_osc.getLog());
	m_qmlEngine->rootContext()->setContextProperty("effectSync", &m_effectSync);
	connect(&m_effectSync, &SyncController::settingsChanged, this, &MainController::presetChanged);
	connect(&m_effectSync, &SyncController::stateChanged, this, [this] {
		m_bpmOSC.setSyncedEffects(m_effectSync.getActiveEffects());
	});
	connect(this, &MainController::settingsChanged, &m_effectSync, &SyncController::updateStatus);
	connect(&m_osc, &OSCNetworkManager::isConnectedChanged, &m_effectSync, &SyncController::updateStatus);
	connect(this, &MainController::bpmMuteChanged, this, [this] { m_effectSync.setMuted(getBPMMute()); });
	updateDisplayTimer();
}

MainController::~MainController()
{
	// closing the socket reports a lost connection, but m_effectSync is already destroyed then:
	disconnect(&m_osc, nullptr, this, nullptr);

	// delete all objects created on Heap:
    delete m_audioInput; m_audioInput = nullptr;

    delete m_bass; m_bass = nullptr;
    delete m_loMid; m_loMid = nullptr;
    delete m_hiMid; m_hiMid = nullptr;
    delete m_high; m_high = nullptr;
    delete m_envelope; m_envelope = nullptr;
    delete m_silence; m_silence = nullptr;

    delete m_bassController; m_bassController = nullptr;
    delete m_loMidController; m_loMidController = nullptr;
    delete m_hiMidController; m_hiMidController = nullptr;
    delete m_highController; m_highController = nullptr;
    delete m_envelopeController; m_envelopeController = nullptr;
    delete m_silenceController; m_silenceController = nullptr;
}

bool MainController::eventFilter(QObject* object, QEvent* event)
{
	if (event->type() == QEvent::MouseButtonPress || event->type() == QEvent::TouchBegin) {
		auto* window = qobject_cast<QQuickWindow*>(object);
		QQuickItem* editor = window ? window->activeFocusItem() : nullptr;
		if (editor && editor->property("isNumberEditor").toBool()) {
			const QPointF pos = event->type() == QEvent::MouseButtonPress ? static_cast<QMouseEvent*>(event)->localPos()
					: static_cast<QTouchEvent*>(event)->touchPoints().value(0).pos();
			QQuickItem* input = editor->parentItem();  // with the buttons beside the text
			if (!input->contains(input->mapFromScene(pos))) editor->setFocus(false);
		}
	}
	return QObject::eventFilter(object, event);
}

void MainController::initBeforeQmlIsLoaded()
{
	// init everything that can or must be done before QML file is loaded:
	connect(&m_osc, SIGNAL(messageReceived(OSCMessage)), this, SIGNAL(messageReceived(OSCMessage)));
	connect(&m_osc, SIGNAL(packetSent()), this, SIGNAL(packetSent()));
	connect(&m_osc, SIGNAL(useTcpChanged()), this, SIGNAL(useTcpChanged()));
	connect(&m_osc, SIGNAL(isConnectedChanged()), this, SIGNAL(isConnectedChanged()));
	connect(&m_osc, SIGNAL(isConnectedChanged()), this, SLOT(onConnectedChanged()));
	connect(&m_osc, SIGNAL(addressChanged()), this, SIGNAL(addressChanged()));
	connect(&m_osc, SIGNAL(messageReceived(OSCMessage)), &m_oscMapping, SLOT(handleMessage(OSCMessage)));
	connect(&m_oscUpdateTimer, SIGNAL(timeout()), &m_oscMapping, SLOT(sendLevelFeedback()));

	m_qmlEngine->rootContext()->setContextProperty("consoleFinder", &m_consoleFinder);
	m_qmlEngine->rootContext()->setContextProperty("connectionCheck", &m_connectionCheck);
	connect(&m_osc, SIGNAL(messageReceived(OSCMessage)), &m_connectionCheck, SLOT(handleMessage(OSCMessage)));
	connect(&m_connectionCheck, &ConnectionCheck::finished, this, [this] {
		const QVariantList connections = m_connectionCheck.getConnections();
		// the address may have been changed since the check was started:
		if (!connections.isEmpty() && m_connectionCheck.getAddress() == getOscIpAddress()) useConnection(connections.first().toMap());
	});

	QSettings settings;
	m_isFirstStart = !settingsFormatIsValid(settings);

	// load settings that may be used while QML file is loaded:
	loadPresetIndependentSettings();
	restorePreset();
	if (m_presetChangedButNotSaved) m_savedPresets.remove(m_currentPresetFilename);  // not known without the file
	else rememberSavedPreset();
	m_undoHistory.reset(PresetState{getUndoValues(), m_currentPresetFilename});
}

void MainController::initAfterQmlIsLoaded()
{
	// init things that depend on the loaded QML file:
	initAudioInput();
	restoreWindowGeometry();
	autosave();

	// create global QML property that points to the main Window:
	m_qmlEngine->rootContext()->setContextProperty("mainWindow", QVariant::fromValue<QQuickWindow*>(getMainWindow()));

	connect(this, SIGNAL(presetChanged()), this, SLOT(onPresetChanged()));
	for (auto signal : {&MainController::presetChanged, &MainController::presetNameChanged, &MainController::settingsChanged,
			&MainController::addressChanged, &MainController::useTcpChanged, &MainController::liveViewChanged,
			&MainController::windowLayoutChanged}) {
		connect(this, signal, this, &MainController::scheduleAutosave);
	}
	for (const auto& trigger : getNamedTriggers()) {
		connect(trigger.second, &TriggerGuiController::presetChanged, this, &MainController::scheduleAutosave);
	}
	connect(getMainWindow(), SIGNAL(visibilityChanged(QWindow::Visibility)), this, SLOT(onVisibilityChanged()));

	if (m_isFirstStart) openDialog("qrc:/qml/GetStartedDialog.qml");
}

void MainController::initializeGenerators()
{
	// create TriggerGenerator objects:
	m_bass = new TriggerGenerator("bass", &m_osc, true, false, 80);
	m_loMid = new TriggerGenerator("loMid", &m_osc, true, false, 400);
	m_hiMid = new TriggerGenerator("hiMid", &m_osc, true, false, 1000);
	m_high = new TriggerGenerator("high", &m_osc, true, false, 5000);
	m_envelope = new TriggerGenerator("envelope", &m_osc, false);
	m_silence = new TriggerGenerator("silence", &m_osc, false, true);

	// append triggerGenerators to triggerContainer:
	// (container is used to access all generators at once)
    // order is important because of lowSoloMode
	m_triggerContainer.append(m_bass);
	m_triggerContainer.append(m_loMid);
	m_triggerContainer.append(m_hiMid);
	m_triggerContainer.append(m_high);
	m_triggerContainer.append(m_envelope);
	m_triggerContainer.append(m_silence);
}

void MainController::connectGeneratorsWithGui()
{
	// create TriggerGuiController objects
	// and initialize them with the correct triggerGenerators:
	m_bassController = new TriggerGuiController(m_bass);
	m_loMidController = new TriggerGuiController(m_loMid);
	m_hiMidController = new TriggerGuiController(m_hiMid);
	m_highController = new TriggerGuiController(m_high);
	m_envelopeController = new TriggerGuiController(m_envelope);
	m_silenceController = new TriggerGuiController(m_silence);

	// set a QML context property for each
	// so that for example the m_bassController is accessible as "bassController" in QML:
	m_qmlEngine->rootContext()->setContextProperty("bassController", m_bassController);
	m_qmlEngine->rootContext()->setContextProperty("loMidController", m_loMidController);
	m_qmlEngine->rootContext()->setContextProperty("hiMidController", m_hiMidController);
	m_qmlEngine->rootContext()->setContextProperty("highController", m_highController);
	m_qmlEngine->rootContext()->setContextProperty("envelopeController", m_envelopeController);
	m_qmlEngine->rootContext()->setContextProperty("silenceController", m_silenceController);

	// connect the presetChanged signal to the onPresetChanged slot of this controller:
	connect(m_bassController, SIGNAL(presetChanged()), this, SLOT(onPresetChanged()));
	connect(m_loMidController, SIGNAL(presetChanged()), this, SLOT(onPresetChanged()));
	connect(m_hiMidController, SIGNAL(presetChanged()), this, SLOT(onPresetChanged()));
	connect(m_highController, SIGNAL(presetChanged()), this, SLOT(onPresetChanged()));
	connect(m_envelopeController, SIGNAL(presetChanged()), this, SLOT(onPresetChanged()));
	connect(m_silenceController, SIGNAL(presetChanged()), this, SLOT(onPresetChanged()));

}

QQuickWindow *MainController::getMainWindow() const
{
	QQuickWindow* window = qobject_cast<QQuickWindow*>(m_qmlEngine->rootObjects().value(0));
	return window;
}

bool MainController::settingsFormatIsValid(QSettings &settings) const
{
	// check format version:
	int formatVersion = settings.value("formatVersion").toInt();
	if (formatVersion == 0) {
		// this is the first start of the software, nothing to restore
		qDebug() << "this is the first start of the software, nothing to restore";
		return false;
	} else if (formatVersion < SETTINGS_FORMAT_VERSION) {
		// the format of the settings is too old, cannot restore
		qDebug() << "the format of the settings is too old, cannot restore";
		return false;
	}
	return true;
}

void MainController::onConnectedChanged()
{
	// send current state via OSC if a new connection was made:
	if (m_osc.isConnected()) {
		m_oscMapping.sendCurrentState();
	} else {
		m_effectSync.stop();  // it is not known anymore what the effect does
	}
}

void MainController::initAudioInput()
{
	QString inputDeviceName;
	// get input device name from settings:
	QSettings settings;
	if (settingsFormatIsValid(settings)) {
		inputDeviceName = settings.value("inputDeviceName").toString();
	}
	// if it is empty, set it to default input:
	if (inputDeviceName.isEmpty()) {
		inputDeviceName = m_audioInput->getDefaultInputName();
	}
	if (inputDeviceName.isEmpty()) {
		// if there is no default input, open NoInputDeviceDialog:
		// (at the first start, the Get Started window tells what to do)
		if (!m_isFirstStart) openDialog("qrc:/qml/NoInputDeviceDialog.qml");
	} else {
		// otherwise set the new input by its name:
		m_audioInput->setInputByName(inputDeviceName);
		emit inputChanged();
		if (!m_audioInput->isOpen() && !m_isFirstStart) {
			// the saved input may be unplugged, everything else still works without it:
			openDialog("qrc:/qml/InputNotOpenedDialog.qml");
		}
	}

	// start FFT update timer:
	// (this method is called again on retry, so make sure to connect only once)
	connect(&m_fftUpdateTimer, SIGNAL(timeout()), this, SLOT(updateFFT()), Qt::UniqueConnection);
	m_fftUpdateTimer.start(1000.0 / FFT_UPDATE_RATE);

    // set up the BPM timer and start it
    connect(&m_bpmUpdatetimer, SIGNAL(timeout()), this, SLOT(updateBPM()), Qt::UniqueConnection);
    setBPMActive(m_autoBpm || (m_waveformVisible && getGraphsVisible()));
}

qreal MainController::getInputLevel()
{
	const int64_t count = m_buffer.getNumPutSamples();
	const int newSamples = int(qMin<int64_t>(count - m_levelSamples, m_buffer.getCapacity()));
	m_levelSamples = count;
	qreal peak = 0;
	for (int i = m_buffer.getCapacity() - newSamples; i < m_buffer.getCapacity(); ++i) peak = qMax(peak, qAbs(m_buffer.at(i)));
	return peak;
}

void MainController::updateBPM()
{
    m_bpm.detectBPM();
    if (!m_effectSync.needsBeat() || ++m_beatUpdates < BPM_UPDATE_RATE / 4) return;
    m_beatUpdates = 0;
    m_effectSync.addBeat(m_bpm.findBeat());
}

void MainController::triggerBeat()
{
    // all taps of one measurement are a single step, a longer pause starts a new one:
    changeAsStep(tr("tap tempo"), 60000 / BpmConstants::MIN_BPM, [this] {
        setAutoBpm(false);
        m_bpmTap.triggerBeat();
    });
    if (m_effectSync.isActive()) m_effectSync.markBeat();
    m_effectSync.updateStatus();
}

void MainController::resync()
{
    if (m_effectSync.getCount() == 0) {
        openDialog("qrc:/qml/EffectSyncDialog.qml");
        return;
    }
    if (!getOscEnabled() || getBPMMute()) return;
    const bool isTapping = !m_autoBpm && m_resyncTaps.isValid() && m_resyncTaps.elapsed() < 60000 / BpmConstants::MIN_BPM;
    if (isTapping || (getBPM() <= 0 && !m_autoBpm)) {
        // the first one is the first beat, the others are only needed for the tempo:
        m_resyncTaps.start();
        if (!isTapping) m_effectSync.markFirstBeat();
        triggerBeat();
        if (!m_effectSync.isActive()) m_effectSync.start();
    } else {
        m_effectSync.markFirstBeat();
        m_effectSync.restart();
    }
}

void MainController::tapFromConsole()
{
    const qint64 pause = m_consoleTaps.isValid() ? m_consoleTaps.elapsed() : -1;
    if (pause >= 0 && pause < 100) return;  // the same press, nobody is that fast
    m_consoleTaps.start();
    const int delay = m_effectSync.getTapDelay();
    const bool isFirst = pause < 0 || pause >= 60000 / BpmConstants::MIN_BPM;
    if (isFirst) {
        // a single press doesn't change the tempo, so Auto BPM stays on:
        m_bpmTap.triggerBeat();
        m_effectSync.markFirstBeat(delay);
    } else {
        changeAsStep(tr("tap tempo"), 60000 / BpmConstants::MIN_BPM, [this] {
            setAutoBpm(false);
            m_bpmTap.triggerBeat();
        });
        m_effectSync.markNextTap(delay);
    }
    // (further taps only adjust the effects, they would begin again with each tap otherwise)
    if (getOscEnabled() && !getBPMMute()) isFirst ? m_effectSync.restart() : m_effectSync.start();
    emit consoleTapped();
}

void MainController::setBPM(float value)
{
    changeAsStep(tr("tempo"), 0, [&] {
        setAutoBpm(false);
        m_bpmTap.setBpm(value);
    });
    m_effectSync.updateStatus();
}

void MainController::activateBPM()
{
    m_bpm.resetCache();
    // the waveform needs the detection as well, but it doesn't replace a manual tempo:
    if (m_autoBpm) m_bpmTap.reset();
    m_bpmUpdatetimer.start(1000.0 / BPM_UPDATE_RATE);
}

void MainController::deactivateBPM()
{
    m_bpmUpdatetimer.stop();
}

void MainController::setConsoleType(QString value)
{
	if (value.isEmpty()) return;
	if (value == "EOS") value = "Eos";
	if (value == "Cobalt") value = "Cobalt 7.2";
	m_consoleType = value;
	emit settingsChanged();
	emit presetChanged();
}

void MainController::setOscEnabled(bool value) {
	if (!value) {
		// switch off everything that is still on, this is not possible anymore after disabling:
		for (int i=0; i<m_triggerContainer.size(); ++i) {
			m_triggerContainer[i]->releaseOutput();
		}
		m_effectSync.stop();
	}
	m_osc.setEnabled(value); emit settingsChanged();
	m_osc.sendMessage(QString("/s2l/out/enabled=").append(value ? "1" : "0"), true);
	// (this doesn't belong to the preset, so it isn't marked as changed)
	if (!m_replacingPreset) m_undoHistory.change(getUndoValues(), value ? tr("Output on") : tr("Output off"), 0);
}

void MainController::setAllMuted(bool mute)
{
	changeAsStep(mute ? tr("Mute all") : tr("Unmute all"), 0, [&] {
		for (const auto& trigger : getNamedTriggers()) trigger.second->setMute(mute);
	});
}

// enable or disables bpm detection
void MainController::setBPMActive(bool value) {
    if (value == m_bpmActive) return;
    m_bpmActive = value;
    if (m_bpmActive) {
        activateBPM();
    } else {
        deactivateBPM();
    }
    emit bpmActiveChanged();
    emit waveformVisibleChanged(); // because wavformvisible is only true if bpm is active
    // (presetChanged is emitted by the settings that lead here, because live view doesn't belong to the preset)
}

void MainController::setAutoBpm(bool value) {
    if (value == m_autoBpm) return;
    m_autoBpm = value;
    qDebug() << "Auto BPM:" << m_autoBpm;
    m_bpm.setTransmitBpm(m_autoBpm);
    m_effectSync.resetBeat();
    setBPMActive(m_autoBpm || (m_waveformVisible && getGraphsVisible()));
    emit autoBpmChanged();
    emit presetChanged();
    m_osc.sendMessage("/s2l/out/bpm/enabled", (value ? "1" : "0"), true);
}

// sets the minium bpm of the range
void MainController::setMinBPM(int value) {
    int oldMinBPM = m_bpm.getMinBPM();
    m_bpm.setMinBPM(value);
    m_bpmTap.setMinBPM(value);
    emit bpmRangeChanged();
    if (m_bpm.getMinBPM() != oldMinBPM) emit presetChanged();
    m_osc.sendMessage("/s2l/out/bpm/range", QString::number(value), true);
}

void MainController::setWaveformVisible(bool value) {
    bool changed = (value != m_waveformVisible);
    m_waveformVisible = value;
    setBPMActive(m_autoBpm || (m_waveformVisible && getGraphsVisible()));
    emit waveformVisibleChanged();
    if (changed) emit presetChanged();
}

void MainController::setLiveView(bool value) {
    if (value == m_liveView) return;
    m_liveView = value;
    updateGraphs();
    emit liveViewChanged();
}

void MainController::setShowView(bool value) {
    if (value == m_showView) return;
    m_showView = value;
    updateGraphs();
    emit liveViewChanged();
}

void MainController::updateGraphs() {
    // the waveform needs the bpm detection only while it is shown:
    setBPMActive(m_autoBpm || (m_waveformVisible && getGraphsVisible()));
    updateDisplayTimer();
}

bool MainController::getUseOpenGl() const {
    return QSettings().value("useOpenGl", false).toBool();
}

void MainController::setUseOpenGl(bool value) {
    QSettings().setValue("useOpenGl", value);
}

bool MainController::shouldUseDirect3D() {
    return qEnvironmentVariableIsEmpty("QT_OPENGL") && !QSettings().value("useOpenGl", false).toBool();
}

void MainController::updateDisplayTimer() {
    bool windowIsVisible = true;
    if (!m_qmlEngine->rootObjects().isEmpty()) {
        const QWindow::Visibility visibility = getMainWindow()->visibility();
        windowIsVisible = (visibility != QWindow::Minimized && visibility != QWindow::Hidden);
    }
    if (!getGraphsVisible() || !windowIsVisible) {
        m_displayTimer.stop();
    } else if (!m_displayTimer.isActive()) {
        m_displayTimer.start(1000 / DISPLAY_UPDATE_RATE);
    }
}

void MainController::onExit()
{
    m_autosaveTimer.stop();
    savePresetIndependentSettings();
    autosave();

    // don't leave anything switched on at the console:
    m_fftUpdateTimer.stop();
    for (TriggerGeneratorInterface* trigger : m_triggerContainer) trigger->releaseOutput();
    // (but an effect that is just being restarted has to go on)
    m_effectSync.stop();
    m_osc.flush(500);
}

void MainController::onVisibilityChanged()
{
	updateDisplayTimer();

	// if main Window is minimized:
	if (getMainWindow()->visibility() == QWindow::Minimized) {
		// iterate over all open dialogs:
		QMap<QString, QObject*>::iterator i = m_dialogs.begin();
		for (; i != m_dialogs.end(); ++i) {
			// check if dialog exists:
			if (!i.value()) continue;
			// check if it should be minimized or closed:
			if (i.value()->property("modality").toInt() == Qt::NonModal) {
				// a non modal dialog will be minimized together with the main window:
				// FIXME: is a QML Dialog minimizable?
				// it seems it is not, it will be closed instead:
				QMetaObject::invokeMethod(i.value(), "close");
			} else {
				// a modal dialog will be closed when the main window is minimized:
				QMetaObject::invokeMethod(i.value(), "close");
			}
		}
	}
}

void MainController::savePresetIndependentSettings() const
{
	QSettings independentSettings;
	// save preset independent settings:
	independentSettings.setValue("version", VERSION_STRING);
	independentSettings.setValue("formatVersion", SETTINGS_FORMAT_VERSION);
	independentSettings.setValue("changedAt", QDateTime::currentDateTime().toString());
	independentSettings.setValue("oscIpAddress", getOscIpAddress());
	independentSettings.setValue("oscTxPort", getOscUdpTxPort());
	independentSettings.setValue("oscRxPort", getOscUdpRxPort());
	independentSettings.setValue("oscTcpPort", getOscTcpPort());
	independentSettings.setValue("oscIsEnabled", getOscEnabled());
	independentSettings.setValue("oscUseTcp", getUseTcp());
	independentSettings.setValue("oscUse_1_1", getUseOsc_1_1());
    if (const QQuickWindow* window = getMainWindow()) {
        QRect windowGeometry = window->geometry();
        if (windowGeometry.width() < 300) {
            // -> minimal mode, save default geometry
            windowGeometry.setWidth(1200);
            windowGeometry.setHeight(800);
        }
        independentSettings.setValue("windowGeometry", windowGeometry);
        bool maximized = (window->width() == QGuiApplication::primaryScreen()->availableSize().width());
        independentSettings.setValue("maximized", maximized);
    }
	independentSettings.setValue("inputDeviceName", m_audioInput->getInputNameToSave());
	independentSettings.setValue("presetFileName", m_currentPresetFilename);
	independentSettings.setValue("presetChangedButNotSaved", m_presetChangedButNotSaved);
	independentSettings.setValue("oscLogSettingsValid", true);
	independentSettings.setValue("oscLogIncomingIsEnabled", getOscLogIncomingIsEnabled());
	independentSettings.setValue("oscLogOutgoingIsEnabled", getOscLogOutgoingIsEnabled());
	independentSettings.setValue("oscLogFolded", m_osc.getLog().isFolded());
	independentSettings.setValue("liveView", m_liveView);
	independentSettings.setValue("showView", m_showView);
	independentSettings.setValue("triggerValuesVisible", m_triggerValuesVisible);
	independentSettings.setValue("triggerAreaHeight", m_triggerAreaHeight);
	independentSettings.setValue("oscInputEnabledValid", true);
	independentSettings.setValue("oscInputEnabled", getOscInputEnabled());
}

void MainController::loadPresetIndependentSettings()
{
	QSettings independentSettings;
	// do not restore anything if the format is not valid (or the file is new):
	if (!settingsFormatIsValid(independentSettings)) return;

	// restore preset independent settings:
	setOscIpAddress(independentSettings.value("oscIpAddress").toString());
	setOscUdpTxPort(independentSettings.value("oscTxPort").toInt());
	setOscUdpRxPort(independentSettings.value("oscRxPort", 8000).toInt());
	setOscTcpPort(independentSettings.value("oscTcpPort", 3032).toInt());
	setOscEnabled(independentSettings.value("oscIsEnabled").toBool());
	setUseTcp(independentSettings.value("oscUseTcp").toBool());
	setUseOsc_1_1(independentSettings.value("oscUse_1_1").toBool());
	setLiveView(independentSettings.value("liveView", true).toBool());
	setShowView(independentSettings.value("showView", false).toBool());
	setTriggerValuesVisible(independentSettings.value("triggerValuesVisible", false).toBool());
	setTriggerAreaHeight(independentSettings.value("triggerAreaHeight", 400).toInt());
	if (independentSettings.value("oscLogSettingsValid").toBool()) {
		enableOscLogging(independentSettings.value("oscLogIncomingIsEnabled").toBool(), independentSettings.value("oscLogOutgoingIsEnabled").toBool());
	} else {
		enableOscLogging(true, true);
	}
	m_osc.getLog().setFolded(independentSettings.value("oscLogFolded", true).toBool());
	if (independentSettings.value("oscInputEnabledValid").toBool()) {
		setOscInputEnabled(independentSettings.value("oscInputEnabled").toBool());
	} else {
		setOscInputEnabled(true);
	}
}

void MainController::restoreWindowGeometry()
{
	QSettings independentSettings;
	// do not restore anything if the format is not valid (or the file is new):
	if (!settingsFormatIsValid(independentSettings)) return;

	QRect windowGeometry = independentSettings.value("windowGeometry").toRect();
	bool maximized = independentSettings.value("maximized").toBool();
	QQuickWindow* window = getMainWindow();
	if (!window) return;
	if (!windowGeometry.isNull()) window->setGeometry(windowGeometry);
	if (maximized) window->showMaximized();
	connect(window, SIGNAL(closing(QQuickCloseEvent*)), m_qmlEngine, SIGNAL(quit()));
}

void MainController::loadPreset(const QString &constFileName, bool createIfNotExistent)
{
	// prepare the filename:
	QString fileName(constFileName);
	// fileName returned from FileDialog starts with "file:///"
	// this has to be removed:
	if (fileName.startsWith("file:///")) {
		fileName = fileName.remove(0, 8);
	}

	// check if file exists:
	if (!createIfNotExistent && !QFile(fileName).exists()) {
		m_osc.sendMessage("/s2l/out/error", QString("Preset does not exist: ").append(fileName), true);
		return;
	}

	// loads the file or creates it if not existent:
	QSettings settings(fileName, QSettings::IniFormat);
	// do not restore anything if the format is not valid (or the file is new):
	if (!settingsFormatIsValid(settings)) return;

	m_undoHistory.change(getUndoValues());  // i.e. a tapped tempo
	m_replacingPreset = true;

	// restore all general, not independent settings from the preset file:
	setDecibelConversion(settings.value("dbConversion").toBool());
	setFftGain(settings.value("fftGain").toReal());
	setFftCompression(settings.value("fftCompression").toReal());
	setAgcEnabled(settings.value("agcEnabled").toBool());
	setConsoleType(settings.value("consoleType").toString());
    setLowSoloMode(settings.value("lowSoloMode").toBool());
    // (this also activates or deactivates the bpm detection)
    setAutoBpm(settings.value("autoBpm", false).toBool());
    setWaveformVisible(settings.value("waveformVisible", true).toBool());

	// restore the settings in all TriggerGenerators:
	for (int i=0; i<m_triggerContainer.size(); ++i) {
		m_triggerContainer[i]->restore(settings);
	}

    // Restore the settings in the BPMDetector (from here to keep BPM Detector modular)
    setMinBPM(settings.value("bpm/Min", 75).toInt());

    // Restore the settings in the BPMOscController
    m_bpmOSC.restore(settings);
    m_effectSync.restore(settings);

    // Restore the mute state before the manual BPM, because it decides if the BPM may be sent
    m_bpmOSC.setBPMMute(settings.value("bpm/mute", false).toBool());

    // Restore the manual BPM
    m_bpmTap.restoreBpm(settings.value("bpm/tapvalue", 60).toInt());
    // only send it if the preset contains a manual BPM and uses it (transmitBPM checks the mute state)
    if (settings.contains("bpm/tapvalue") && getBPMManual()) {
        m_bpmOSC.transmitBPM(m_bpmTap.getBpm());
    }


	// this is now the loaded preset, update the preset name:
	m_currentPresetFilename = fileName; emit presetNameChanged();
	m_presetChangedButNotSaved = false; emit presetChangedButNotSavedChanged();
	QString baseName = QFileInfo(m_currentPresetFilename).baseName();
	// give feedback over OSC:
	m_osc.sendMessage("/s2l/out/active_preset", baseName, true);
	m_osc.sendMessage("/s2l/out/error", "-", true);

	// notify the GUI of the changes:
	emit decibelConversionChanged();
	emit agcEnabledChanged();
	emit gainChanged();
	emit compressionChanged();
    emit bpmActiveChanged();
    emit bpmRangeChanged();
    emit waveformVisibleChanged();
    emit bpmMuteChanged();

	emit m_bassController->parameterChanged();
	emit m_loMidController->parameterChanged();
	emit m_hiMidController->parameterChanged();
	emit m_highController->parameterChanged();
	emit m_envelopeController->parameterChanged();
	emit m_silenceController->parameterChanged();

	emit m_bassController->oscLabelTextChanged();
	emit m_loMidController->oscLabelTextChanged();
	emit m_hiMidController->oscLabelTextChanged();
	emit m_highController->oscLabelTextChanged();
	emit m_envelopeController->oscLabelTextChanged();
	emit m_silenceController->oscLabelTextChanged();

    emit m_bassController->muteChanged();
    emit m_loMidController->muteChanged();
    emit m_hiMidController->muteChanged();
    emit m_highController->muteChanged();
    emit m_envelopeController->muteChanged();
    emit m_silenceController->muteChanged();

	m_replacingPreset = false;
	rememberSavedPreset();
	m_undoHistory.addStep(PresetState{getUndoValues(), m_currentPresetFilename}, tr("loading a preset"));
}

bool MainController::savePresetAs(const QString &constFileName, bool isAutosave)
{
	if (constFileName.isEmpty()) return false;
	// prepare the filename:
	QString fileName(constFileName);
	// fileName returned from FileDialog starts with "file:///"
	// this has to be removed:
	if (fileName.startsWith("file:///")) {
		fileName = fileName.remove(0, 8);
	}
	// all preset files have to end on ".s2l":
	if (!fileName.toLower().endsWith(".s2l") && !isAutosave) {
		fileName = fileName + ".s2l";
	}

	// save all general, not independent settings to the preset file:
	QSettings settings(fileName, QSettings::IniFormat);
	settings.setValue("version", VERSION_STRING);
	settings.setValue("formatVersion", SETTINGS_FORMAT_VERSION);
	settings.setValue("changedAt", QDateTime::currentDateTime().toString());
	settings.setValue("dbConversion", getDecibelConversion());
	settings.setValue("fftGain", getFftGain());
	settings.setValue("fftCompression", getFftCompression());
	settings.setValue("agcEnabled", getAgcEnabled());
	settings.setValue("consoleType", getConsoleType());
    settings.setValue("lowSoloMode", getLowSoloMode());
    settings.setValue("bpm/Active", getBPMActive());
    settings.setValue("autoBpm", getAutoBpm());
    settings.setValue("waveformVisible", m_waveformVisible); // store property because getter is for GUI, and only returns true if bpm is active

	// save the settings in all TriggerGenerators:
	for (int i=0; i<m_triggerContainer.size(); ++i) {
		m_triggerContainer[i]->save(settings);
	}

    // save the settings in the BPMDetector (from here to keep BPM Detector modular)
    settings.setValue("bpm/Min", m_bpm.getMinBPM());

    // save the settings in the BPMOscController
    m_bpmOSC.save(settings);
    m_effectSync.save(settings);

    // save the manual BPM
    settings.setValue("bpm/tapvalue", m_bpmTap.getBpm());

    // save bpm mute
    settings.setValue("bpm/mute", m_bpmOSC.getBPMMute());

	// write the file now to check if this is successful:
	settings.sync();
	if (settings.status() != QSettings::NoError) {
		// without the file name, because this ends up in the diagnostic report
		qWarning() << (isAutosave ? "Autosave" : "Preset") << "could not be saved, status" << settings.status();
		return false;
	}

	if (!isAutosave) {
		m_undoHistory.renameFile(m_currentPresetFilename, fileName);
		// this is now the loaded preset, update the preset name:
		m_currentPresetFilename = fileName; emit presetNameChanged();
		m_presetChangedButNotSaved = false; emit presetChangedButNotSavedChanged();
		rememberSavedPreset();
	}
	return true;
}

bool MainController::saveCurrentPreset()
{
	if (m_currentPresetFilename.isEmpty()) {
		return openSavePresetAsDialog();
	} else {
		return savePresetAs(m_currentPresetFilename);
	}
}

bool MainController::isIpAddress(const QString& text) const
{
	QHostAddress address;
	if (!address.setAddress(text)) return false;
	return address.protocol() == QAbstractSocket::IPv6Protocol || address.toString() == text;
}

void MainController::useConsole(const QString& address)
{
	if (!isIpAddress(address)) return;
	if (address != getOscIpAddress()) setOscIpAddress(address);
	// the type is part of the preset, so don't mark it as changed without need:
	if (m_consoleType != "Eos") setConsoleType("Eos");
	m_connectionCheck.start(QHostAddress(address), getOscTcpPort(), getOscUdpTxPort(), getOscUdpRxPort());
}

void MainController::useConnection(const QVariantMap& connection)
{
	if (isUsedConnection(connection)) return;
	const bool useTcp = connection["useTcp"].toBool();
	if (useTcp) {
		setUseOsc_1_1(connection["osc_1_1"].toBool());
		setOscTcpPort(quint16(connection["tcpPort"].toUInt()));
	} else {
		setOscUdpTxPort(quint16(connection["udpTxPort"].toUInt()));
		setOscUdpRxPort(quint16(connection["udpRxPort"].toUInt()));
	}
	if (useTcp != getUseTcp()) setUseTcp(useTcp);
	emit settingsChanged();
}

bool MainController::isUsedConnection(const QVariantMap& connection) const
{
	if (connection["useTcp"].toBool() != getUseTcp()) return false;
	if (getUseTcp()) return connection["osc_1_1"].toBool() == getUseOsc_1_1() && connection["tcpPort"].toUInt() == getOscTcpPort();
	return connection["udpTxPort"].toUInt() == getOscUdpTxPort() && connection["udpRxPort"].toUInt() == getOscUdpRxPort();
}

void MainController::autosave()
{
	savePresetAs(getPresetDirectory() + "/autosave.ats", true);
}

void MainController::restorePreset()
{
	loadPreset(getPresetDirectory() + "/autosave.ats");

	QSettings independentSettings;
	QString presetFileName = independentSettings.value("presetFileName").toString();

	if (presetFileName.isEmpty()) {
		// there wasn't a preset in last session
		m_currentPresetFilename = "";
		m_presetChangedButNotSaved = independentSettings.value("presetChangedButNotSaved").toBool();
	} else if (QFile(presetFileName).exists()) {
		// there was a preset and it does exist
		// this is now the loaded preset, update the preset name:
		m_currentPresetFilename = presetFileName;
		m_presetChangedButNotSaved = independentSettings.value("presetChangedButNotSaved").toBool();
	} else {
		// there was a preset but it doesn't anymore exist
		m_currentPresetFilename = "";
		m_presetChangedButNotSaved = true;
	}

	emit presetNameChanged();
	emit presetChangedButNotSavedChanged();
}

void MainController::resetPreset()
{
	m_undoHistory.change(getUndoValues());
	m_replacingPreset = true;

	// reset all values to default:
	setFftGain(1.0);
	setFftCompression(1.0);
	setAgcEnabled(true);
	setDecibelConversion(false);
    setLowSoloMode(false);
    setBPMActive(false);
    setAutoBpm(false);
    m_bpmOSC.setBPMMute(false);
    m_bpmTap.reset();
    setMinBPM(75);
    setBPMOscCommands(QStringList());
    m_effectSync.setState(QVariantMap());
    setWaveformVisible(true);

    emit bpmActiveChanged();
    emit bpmRangeChanged();
    emit waveformVisibleChanged();
    emit bpmMuteChanged();

	// reset values in all TriggerGuiControllers:
	m_bassController->resetParameters();
	m_loMidController->resetParameters();
	m_hiMidController->resetParameters();
	m_highController->resetParameters();
	m_envelopeController->resetParameters();
	m_silenceController->resetParameters();

	// clear currentPresetFilename:
	m_currentPresetFilename = ""; emit presetNameChanged();
	m_presetChangedButNotSaved = false; emit presetChangedButNotSavedChanged();

	m_replacingPreset = false;
	rememberSavedPreset();
	m_undoHistory.addStep(PresetState{getUndoValues(), m_currentPresetFilename}, tr("resetting"));
}

bool MainController::isLoadedPreset(const QString& fileName) const
{
	return !m_currentPresetFilename.isEmpty() && QFileInfo(fileName) == QFileInfo(m_currentPresetFilename);
}

QString MainController::checkPresetName(const QString& name, const QString& oldFileName) const
{
	if (name.isEmpty()) return tr("Enter a name");
	// (names end at the first dot when they are displayed, and Windows doesn't allow the others)
	static const QRegularExpression forbidden(R"([./\\:*?"<>|\x00-\x1f])");
	if (forbidden.match(name).hasMatch()) return tr("A name can't contain . / \\ : * ? \" < > |");
	const QFileInfo file(getPresetDirectory() + '/' + name + ".s2l");
	const bool isOldFile = !oldFileName.isEmpty() && file == QFileInfo(oldFileName);
	// ("autosave" is not shown in the list)
	if ((file.exists() && !isOldFile) || name.toLower() == "autosave") return tr("This name is already used");
	return QString();
}

QString MainController::saveNewPreset(const QString& name)
{
	const QString newName = name.trimmed();
	const QString error = checkPresetName(newName);
	if (!error.isEmpty()) return error;
	QDir().mkpath(getPresetDirectory());
	return savePresetAs(getPresetDirectory() + '/' + newName + ".s2l") ? QString() : tr("The preset could not be saved");
}

QString MainController::renamePreset(const QString& fileName, const QString& newName)
{
	const QString name = newName.trimmed();
	const QString error = checkPresetName(name, fileName);
	if (!error.isEmpty()) return error;
	const QString newFileName = getPresetDirectory() + '/' + name + ".s2l";
	if (newFileName == fileName) return QString();
	const bool isLoaded = isLoadedPreset(fileName);
	if (!QFile::rename(fileName, newFileName)) return tr("The preset could not be renamed");

	// the loaded file may be known with another spelling:
	for (const QString& oldName : {fileName, isLoaded ? m_currentPresetFilename : fileName}) {
		m_undoHistory.renameFile(oldName, newFileName);
		if (m_savedPresets.contains(oldName)) m_savedPresets[newFileName] = m_savedPresets.take(oldName);
	}
	if (isLoaded) { m_currentPresetFilename = newFileName; emit presetNameChanged(); }
	return QString();
}

QString MainController::duplicatePreset(const QString& fileName)
{
	const QString name = QFileInfo(fileName).baseName() + tr(" copy");
	QString newName = name;
	for (int i = 2; !checkPresetName(newName).isEmpty() && i < 1000; ++i) newName = name + ' ' + QString::number(i);
	// (this never replaces a file)
	const bool success = QFile::copy(fileName, getPresetDirectory() + '/' + newName + ".s2l");
	return success ? QString() : tr("The preset could not be duplicated");
}

QString MainController::deletePreset(const QString &fileName)
{
	const bool isLoaded = isLoadedPreset(fileName);
	// a file that is already gone only has to be forgotten:
	if (QFile::exists(fileName) && !m_moveToTrash(fileName)) return tr("The preset could not be deleted");

	for (const QString& oldName : {fileName, isLoaded ? m_currentPresetFilename : fileName}) {
		m_undoHistory.renameFile(oldName, "");
		m_savedPresets.remove(oldName);
	}
	// the triggers may be in use, so they stay as they are if this preset is loaded, but they are not saved anymore:
	if (isLoaded) {
		m_savedPresets.remove("");
		m_currentPresetFilename = ""; emit presetNameChanged();
		m_presetChangedButNotSaved = true; emit presetChangedButNotSavedChanged();
	}
	return QString();
}

QString MainController::getPresetDirectory() const
{
	return QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
}

QString MainController::getPresetName() const
{
	if (m_currentPresetFilename.isEmpty()) return "";
	return QFileInfo(m_currentPresetFilename).baseName();
}

QVector<QPair<QString, TriggerGuiController*>> MainController::getNamedTriggers() const
{
	return {{"bass", m_bassController}, {"loMid", m_loMidController}, {"hiMid", m_hiMidController},
			{"high", m_highController}, {"envelope", m_envelopeController}, {"silence", m_silenceController}};
}

QVariantMap MainController::getPresetValues() const
{
	QVariantMap values{
		{"dbConversion", getDecibelConversion()},
		{"agcEnabled", getAgcEnabled()},
		{"fftGain", getAgcEnabled() ? QVariant() : getFftGain()},  // Auto Gain changes it all the time
		{"fftCompression", getFftCompression()},
		{"consoleType", getConsoleType()},
		{"lowSoloMode", getLowSoloMode()},
		{"autoBpm", getAutoBpm()},
		{"waveformVisible", m_waveformVisible},
		{"tappedBpm", m_bpmTap.getBpm()},
		{"minBpm", m_bpm.getMinBPM()},
		{"bpmCommands", m_bpmOSC.getCommands()},
		{"bpmMute", m_bpmOSC.getBPMMute()},
		{"effectSync", m_effectSync.getState()}};
	for (const auto& trigger : getNamedTriggers()) {
		const QVariantMap state = trigger.second->getState();
		for (auto i = state.begin(); i != state.end(); ++i) values[trigger.first + '/' + i.key()] = i.value();
	}
	return values;
}

QVariantMap MainController::getUndoValues() const
{
	QVariantMap values = getPresetValues();
	values["outputEnabled"] = getOscEnabled();
	return values;
}

void MainController::changeAsStep(const QString& name, int mergeTime, const std::function<void()>& change)
{
	m_groupingChanges = true;
	change();
	m_groupingChanges = false;
	m_undoHistory.change(getUndoValues(), name, mergeTime);
}

void MainController::setPresetValues(const QVariantMap& values)
{
	const QVariantMap current = getPresetValues();
	auto isNew = [&](const char* key) { return values[key] != current[key]; };
	if (isNew("dbConversion")) setDecibelConversion(values["dbConversion"].toBool());
	if (isNew("agcEnabled")) setAgcEnabled(values["agcEnabled"].toBool());
	if (isNew("fftGain") && !values["fftGain"].isNull()) setFftGain(values["fftGain"].toReal());
	if (isNew("fftCompression")) setFftCompression(values["fftCompression"].toReal());
	if (isNew("consoleType")) setConsoleType(values["consoleType"].toString());
	if (isNew("lowSoloMode")) setLowSoloMode(values["lowSoloMode"].toBool());

	// the mute state comes first and the tempo is only stored, so nothing is sent:
	if (isNew("bpmMute")) { m_bpmOSC.setBPMMute(values["bpmMute"].toBool()); emit bpmMuteChanged(); }
	if (isNew("bpmCommands")) setBPMOscCommands(values["bpmCommands"].toStringList());
	if (isNew("effectSync")) m_effectSync.setState(values["effectSync"].toMap());
	if (isNew("autoBpm")) setAutoBpm(values["autoBpm"].toBool());
	if (isNew("waveformVisible")) setWaveformVisible(values["waveformVisible"].toBool());
	m_bpmTap.restoreBpm(values["tappedBpm"].toFloat());
	if (isNew("minBpm")) setMinBPM(values["minBpm"].toInt());  // this moves the tapped tempo into the range

	for (const auto& trigger : getNamedTriggers()) {
		QVariantMap state;
		for (auto i = values.begin(); i != values.end(); ++i) {
			if (i.key().startsWith(trigger.first + '/')) state[i.key().mid(trigger.first.size() + 1)] = i.value();
		}
		trigger.second->setState(state);
	}
}

void MainController::applyPresetState(const PresetState& state)
{
	const QVariantMap before = getUndoValues();
	const bool output = state.values["outputEnabled"].toBool();
	m_replacingPreset = true;
	// what is on has to be released with the current messages, and the output is only switched on if all is restored:
	if (!output && getOscEnabled()) setOscEnabled(false);
	setPresetValues(state.values);
	if (output && !getOscEnabled()) setOscEnabled(true);
	m_replacingPreset = false;
	m_undoHistory.setCurrentValues(getUndoValues());

	// a restored manual tempo is sent like a new one, otherwise the console would keep the tempo that was undone:
	QStringList changedKeys;
	for (auto i = before.begin(); i != before.end(); ++i) {
		if (state.values[i.key()] != i.value()) changedKeys << i.key();
	}
	const bool onlyTempo = !changedKeys.isEmpty() && std::all_of(changedKeys.begin(), changedKeys.end(),
			[](const QString& key) { return key == "autoBpm" || key == "tappedBpm"; });
	if (onlyTempo && getBPMManual()) m_bpmOSC.transmitBPM(m_bpmTap.getBpm());

	QVariantMap values = getPresetValues();

	if (m_currentPresetFilename != state.fileName) {
		m_currentPresetFilename = state.fileName; emit presetNameChanged();
		m_osc.sendMessage("/s2l/out/active_preset", getPresetName(), true);
	}
	// is this what the file contains?
	QVariantMap saved = m_savedPresets.value(state.fileName);
	saved.remove("tappedBpm");  // tapping isn't a change of the preset
	values.remove("tappedBpm");
	m_presetChangedButNotSaved = (saved != values); emit presetChangedButNotSavedChanged();
	scheduleAutosave();
}

// Lets a text field that is being edited undo its own changes. Returns false if there is none.
static bool forwardToTextField(const char* method)
{
	QObject* focus = QGuiApplication::focusObject();
	if (!focus || !focus->property("cursorPosition").isValid() || focus->property("readOnly").toBool()) return false;
	QMetaObject::invokeMethod(focus, method);
	return true;
}

void MainController::undo()
{
	if (forwardToTextField("undo")) return;
	m_undoHistory.change(getUndoValues());
	if (m_undoHistory.canUndo()) applyPresetState(m_undoHistory.undo());
}

void MainController::redo()
{
	if (forwardToTextField("redo")) return;
	m_undoHistory.change(getUndoValues());
	if (m_undoHistory.canRedo()) applyPresetState(m_undoHistory.redo());
}

void MainController::onPresetChanged()
{
	if (m_replacingPreset) return;
	if (!m_groupingChanges) m_undoHistory.change(getUndoValues());
	if (!m_presetChangedButNotSaved) {
		m_presetChangedButNotSaved = true;
		emit presetChangedButNotSavedChanged();
	}
}

void MainController::sendOscTestMessage(QString message)
{
	const MessageLog::Origin origin(m_osc.getLog(), "Test");
	m_osc.sendMessage(message, true);
}

void MainController::openDialog(const QString &qmlDialogFile, QString propertyName, QVariant propertyValue)
{
	// check if dialog is already opened:
	if (m_dialogs.find(qmlDialogFile) != m_dialogs.end()) {
		// dialog is open
		QObject* dialog = m_dialogs[qmlDialogFile];
		if (dialog && dialog->property("visible").toBool()) {
			if (dialog->metaObject()->indexOfMethod("request(QVariant)") >= 0) {
				// it can switch to something else by itself, and asks if there are changes:
				QMetaObject::invokeMethod(dialog, "request", Q_ARG(QVariant, propertyValue));
				return;
			}
			if (propertyName.isEmpty() || dialog->property(propertyName.toLatin1()) == propertyValue) {
				dialog->setProperty("visible", false);
				dialog->setProperty("visible", true);
				return;
			}
			// the open dialog belongs to something else (i.e. another trigger), replace it:
			dialog->setProperty("visible", false);
			dialogIsClosed(dialog);
		}
	}
	// create new dialog from QML file:
	QQmlComponent* component = new QQmlComponent(m_qmlEngine, QUrl(qmlDialogFile));
	QObject* dialog = component->beginCreate(m_qmlEngine->rootContext());
	if (!dialog) {
		// this happens i.e. if a QML module is missing in the installation:
		showLoadingError(component->errorString());
		delete component;
		return;
	}
	if (!propertyName.isEmpty()) {
		dialog->setProperty(propertyName.toLatin1(), propertyValue);
	}
	component->completeCreate();
	// keeps it in front of the main window:
	if (auto* window = qobject_cast<QQuickWindow*>(dialog)) window->setTransientParent(getMainWindow());
	QMetaObject::invokeMethod(dialog, "open");
	m_dialogs[qmlDialogFile] = dialog;
}

void MainController::showLoadingError(const QString& details)
{
	qWarning() << "Could not load part of the user interface:" << details;
	QMessageBox::critical(0, tr("Sound2Light"),
						  tr("This window could not be loaded. The installation may be incomplete.") + "\n\n" + details);
}

void MainController::saveOscLog()
{
	// (the text is taken now, because new messages arrive while the file dialog is open)
	const QString text = m_osc.getLog().getText();
	const QString fileName = QFileDialog::getSaveFileName(0, tr("Save Messages"),
		QDir::homePath() + "/Sound2Light-messages.txt", tr("Text Files (*.txt)"));
	if (!fileName.isEmpty()) saveOscLogAs(fileName, text);
}

void MainController::saveOscLogAs(const QString& fileName, const QString& text)
{
	QSaveFile file(fileName);
	const bool saved = file.open(QIODevice::WriteOnly | QIODevice::Text) && file.write(text.toUtf8() + '\n') >= 0 && file.commit();
	if (!saved) QMessageBox::warning(0, tr("Sound2Light"), tr("The messages could not be saved: %1").arg(file.errorString()));
}

void MainController::saveDiagnosticReport()
{
	QString fileName = QFileDialog::getSaveFileName(0, tr("Save Diagnostic Report"),
		QDir::homePath() + "/Sound2Light-diagnostics.txt", tr("Text Files (*.txt)"));
	if (!fileName.isEmpty()) saveDiagnosticReportAs(fileName);
}

void MainController::saveDiagnosticReportAs(const QString& fileName)
{
	// Current values, because the settings file is only written on exit.
	// The console address, preset path and input name are left out on purpose.
	QVariantMap state;
	state["Console type"] = getConsoleType();
	state["OSC output enabled"] = getOscEnabled();
	state["OSC input enabled"] = getOscInputEnabled();
	state["Protocol"] = getUseTcp() ? (getUseOsc_1_1() ? "TCP 1.1" : "TCP 1.0") : "UDP";
	state["UDP Tx port"] = getOscUdpTxPort();
	state["UDP Rx port"] = getOscUdpRxPort();
	state["TCP port"] = getOscTcpPort();
	state["Auto Gain"] = getAgcEnabled();
	state["Auto BPM"] = getAutoBpm();
	state["Low Solo Mode"] = getLowSoloMode();
	state["Live View"] = getLiveView();
	state["Show View"] = getShowView();
	#ifdef Q_OS_WIN
	state["Graphics setting"] = getUseOpenGl() ? "OpenGL" : "Direct3D";
	state["Direct3D requested at start"] = QCoreApplication::testAttribute(Qt::AA_UseOpenGLES);
	state["QT_OPENGL"] = qEnvironmentVariable("QT_OPENGL", "not set");
	#endif

	QString error;
	if (DiagnosticLog::saveReport(fileName, state, &error)) {
		QMessageBox::information(0, tr("Sound2Light"),
			tr("The report was saved. Nothing was sent.\n\nPlease read it before you attach it to an issue, because issues are public."));
	} else {
		QMessageBox::warning(0, tr("Sound2Light"), tr("The report could not be saved: %1").arg(error));
	}
}

void MainController::dialogIsClosed(QObject *dialog)
{
	if (!dialog) return;
	// remove dialog from open dialogs map:
	QString qmlDialogFile = m_dialogs.key(dialog);
	m_dialogs.remove(qmlDialogFile);
	// delete dialog object:
	// FIXME: assertion error when deleting dialog
	dialog->deleteLater();
}

QPoint MainController::getPositionBeside(QQuickItem* column, QQuickItem* row, int width, int height) const
{
	if (!column || !row || !column->window()) return QPoint();
	const int gap = 8;
	QQuickWindow* window = column->window();
	const QRect screen = window->screen()->availableGeometry();
	const QRect inside = QRect(window->mapToGlobal(QPoint(0, 0)), window->size()) & screen;
	const int left = window->mapToGlobal(column->mapToScene(QPointF(0, 0)).toPoint()).x();
	const int right = window->mapToGlobal(column->mapToScene(QPointF(column->width(), 0)).toPoint()).x();
	const int atRight = right + gap, atLeft = left - gap - width;
	// preferably over the main window, otherwise anywhere on the screen:
	int x = atRight;
	for (const QRect& area : {inside, screen}) {
		if (atRight + width <= area.right() + 1) { x = atRight; break; }
		if (atLeft >= area.left()) { x = atLeft; break; }
	}
	int y = window->mapToGlobal(row->mapToScene(QPointF(0, 0)).toPoint()).y() - gap - height;
	// the title bar has to be on the screen as well:
	const int titleBar = 30;
	x = qMax(screen.left(), qMin(x, screen.right() + 1 - width));
	y = qMax(screen.top() + titleBar, qMin(y, screen.bottom() + 1 - height));
	return QPoint(x, y);
}

void MainController::setPropertyWithoutChangingBindings(const QVariant &item, QString name, QVariant value)
{
	QQuickItem* qitem = item.value<QQuickItem*>();
	qitem->setProperty(name.toLatin1().data(), value);
}

bool MainController::oscLevelFeedbackIsEnabled()
{
	return m_oscUpdateTimer.isActive();
}

void MainController::enableOscLevelFeedback(bool value)
{
	if (value) {
		// start OSC level feedback timer:
		m_oscUpdateTimer.start(1000.0 / OSC_LEVEL_FEEDBACK_RATE);
	} else {
		// stop OSC level feedback timer:
		m_oscUpdateTimer.stop();
	}
	// give feedback about state via OSC:
	m_osc.sendMessage(QString("/s2l/out/level_feedback=").append(value ? "1" : "0"), true);
}

bool MainController::openSavePresetAsDialog()
{
	// open QWidget based dialog and wait for result (blocking):
	QString fileName = QFileDialog::getSaveFileName(0, tr("Save Preset As"),
							   getPresetDirectory(),
							   tr("Sound2Light Presets (*.s2l)"));
	return savePresetAs(fileName);
}

void MainController::openLoadPresetDialog()
{
	// open QWidget based dialog and wait for result (blocking):
	QString fileName = QFileDialog::getOpenFileName(0, tr("Open Preset"),
							   getPresetDirectory(),
							   tr("Sound2Light Presets (*.s2l)"));
	loadPreset(fileName);
}
