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

#ifndef MAINCONTROLLER_H
#define MAINCONTROLLER_H

#include "AboutInfo.h"
#include "FFTAnalyzer.h"
#include "BPMDetector.h"
#include "BPMTapDetector.h"
#include "MonoAudioBuffer.h"
#include "AudioInputInterface.h"
#include "OSCNetworkManager.h"
#include "ConsoleFinder.h"
#include "ConnectionCheck.h"
#include "OSCMapping.h"
#include "UndoHistory.h"
#include "SyncController.h"
#include "versionInfo.h"

#include <QObject>
#include <QDebug>
#include <QSettings>
#include <QQmlApplicationEngine>
#include <QQuickWindow>
#include <QFileInfo>
#include <QHash>
#include <QElapsedTimer>

#include <functional>
#include <QQmlComponent>
#include <QUrl>
#include <QGuiApplication>
#include <QQuickItem>

#include <iostream>

// Rate to calculate the FFT (and Trigger signals) in Hz / FPS
static const int FFT_UPDATE_RATE = 44; // Hz

// Rate to send OSC Level Feedback (if activated) in Hz / FPS
static const int OSC_LEVEL_FEEDBACK_RATE = 15; // Hz

// Rate to redraw the graphs and level indicators in Hz / FPS
static const int DISPLAY_UPDATE_RATE = 30; // Hz


// Forward declarations:
class TriggerGenerator;
class EnvelopeTriggerGenerator;
class TriggerGuiController;
class EnvelopeTriggerGuiController;


// Processing chains in this software:
// 1. Chain:  AudioInput (async) -> MonoAudioBuffer
// 2. Chain:  QTimer(44Hz) -> FFTAnalyzer -> TriggerGenerator -> TriggerFilter -> OSCNetworkManager


// This class coordinates the communication of Model and GUI,
// initializes the objects and manages presets and persistence.
class MainController : public QObject
{
	Q_OBJECT
	friend struct TestAccess;  // used by the automated tests, see tests/TestApp.h

	// this property is used to show and hide the dB label and to activate the dB checkbox:
	Q_PROPERTY(bool decibelConversion READ getDecibelConversion NOTIFY decibelConversionChanged)
	// this property is used by the AGC checkbox:
	Q_PROPERTY(bool agcEnabled READ getAgcEnabled NOTIFY agcEnabledChanged)
	// the base name of the preset file to be displayed in GUI:
	Q_PROPERTY(QString presetName READ getPresetName NOTIFY presetNameChanged)
	// this property indicates if the current preset has been changed but not stored yet:
	Q_PROPERTY(bool presetChangedButNotSaved READ getPresetChangedButNotSaved NOTIFY presetChangedButNotSavedChanged)
	// what can be undone or done again, i.e. "Bass threshold":
	Q_PROPERTY(bool canUndo READ getCanUndo NOTIFY undoChanged)
	Q_PROPERTY(bool canRedo READ getCanRedo NOTIFY undoChanged)
	Q_PROPERTY(QString undoName READ getUndoName NOTIFY undoChanged)
	Q_PROPERTY(QString redoName READ getRedoName NOTIFY undoChanged)
    // this property is used for the lowSoloMode checkbox:
    Q_PROPERTY(bool lowSoloMode READ getLowSoloMode WRITE setLowSoloMode NOTIFY lowSoloModeChanged)

    Q_PROPERTY(bool bpmMuted READ getBPMMute NOTIFY bpmMuteChanged)
    Q_PROPERTY(bool autoBpm READ getAutoBpm WRITE setAutoBpm NOTIFY autoBpmChanged)
    // if live view is off, the graphs and level indicators are hidden and only the active triggers are shown:
    // the values of the triggers below their sliders, and the height of this area (both are remembered)
    Q_PROPERTY(bool triggerValuesVisible READ getTriggerValuesVisible WRITE setTriggerValuesVisible NOTIFY windowLayoutChanged)
    Q_PROPERTY(int triggerAreaHeight READ getTriggerAreaHeight WRITE setTriggerAreaHeight NOTIFY windowLayoutChanged)
    Q_PROPERTY(bool liveView READ getLiveView WRITE setLiveView NOTIFY liveViewChanged)
    // the view for running a show, with large tiles instead of the graphs and settings:
    Q_PROPERTY(bool showView READ getShowView WRITE setShowView NOTIFY liveViewChanged)
    // only true with live view, and never in the show view:
    Q_PROPERTY(bool graphsVisible READ getGraphsVisible NOTIFY liveViewChanged)
    Q_PROPERTY(bool waveformVisible READ getWaveformVisible WRITE setWaveformVisible NOTIFY waveformVisibleChanged)

public:
    explicit MainController(QQmlApplicationEngine* m_qmlEngine, QObject* parent = nullptr);
	~MainController();

	// initializes everything that has to be done before QML is loaded
	void initBeforeQmlIsLoaded();

	// initializes everything that has to be done after QML is loaded
	void initAfterQmlIsLoaded();

	// ends editing a number when something else is clicked, because buttons don't take the focus
	bool eventFilter(QObject* object, QEvent* event) override;

	// sets what the About window shows
	void setBuildInfo(const BuildInfo& build) { m_buildInfo = build; }

signals:
	// emitted when the input device was changed
	void inputChanged();

	// emitted when settings were changed
	void settingsChanged();

	// emitted when the setting to convert to dB values is changed
	void decibelConversionChanged();

	// emitted when the AGC state is changed
	void agcEnabledChanged();

	// emitted when presetChangedButNotSaved state changed
	void presetChangedButNotSavedChanged();

	// emitted when there is something else to undo or to do again
	void undoChanged();

	// emitted when the preset name changed
	void presetNameChanged();

	// emitted when the gain has been changed by loading a preset file
	// (won't be emitted atm when gain is changed by agc)
	void gainChanged();

	// emitted when the compression has been changed by loading a preset file
	void compressionChanged();

	// emitted when a value of the preset changed
    void presetChanged();

    // emitted when lowSoloMode changed
    void lowSoloModeChanged();

    // emitted if the bpm activation changed
    void bpmActiveChanged();

    void autoBpmChanged();

    // emitted if the bpm range changed
    void bpmRangeChanged();

    // emitted if the waveform visiblity changed
    void waveformVisibleChanged();

    // emitted if live view or the show view was switched on or off
    void liveViewChanged();
    // emitted when the values of the triggers are shown or hidden, or if their area was resized
    void windowLayoutChanged();

    // emitted when the graphs and level indicators should show the current values
    // (a single signal for all of them, so that the window is drawn only once)
    void displayUpdate();

    // emitted if the bpm mute changed
    void bpmMuteChanged();

	// forwarded from OSCNetworkManager:
	void messageReceived(OSCMessage msg);

	// emitted when the tap button at the console was pressed
	void consoleTapped();
	void packetSent();
	void useTcpChanged();
	void isConnectedChanged();
	void addressChanged();


public slots:

	// initializes the audio input
	void initAudioInput();

    // activates or deactivates the bpm detectin
    void activateBPM();
    void deactivateBPM();

    // starts or stops the timer for the graphs, it only runs if they can be seen
    void updateDisplayTimer();

	// saves settings before application exits
	void onExit();

	// minimizes or restores the dialogs depending on visibility
	void onVisibilityChanged();

	// saves the current state shortly after a change, so that a crash doesn't lose it
	void scheduleAutosave() { if (!m_autosaveTimer.isActive()) m_autosaveTimer.start(); }

	// save all settings to QSettings
	void savePresetIndependentSettings() const;
	// load all settings from QSettings
	void loadPresetIndependentSettings();
	// restores the window size and position
	void restoreWindowGeometry();

    // update function passed to the FFTAnalyzer
    void updateFFT() { m_fft.calculateFFT(m_lowSoloMode); }

    // update function passed to the BPMDetector
    void updateBPM();

	// ------------------- Presets --------------------------------

	// load a preset file, creates a new file if it does not exist
	void loadPreset(const QString& fileName, bool createIfNotExistent = false);
	// saves state to a preset file
	// - returns if the file was successfully written
	bool savePresetAs(const QString& fileName, bool isAutosave = false);
	// saves state to currently loaded preset file
	// - returns false if it was not saved, i.e. because the user canceled the file dialog
	bool saveCurrentPreset();
	// save unsaved changes in an autosave file
	void autosave();
	// restores the preset saved in independent settings
	void restorePreset();

	// resets all values to their defaults
	void resetPreset();

	// These return why it was not possible, or an empty string. They never replace another preset.
	// - saves the current state as a new preset in the preset folder
	QString saveNewPreset(const QString& name);
	// - changes only the name of the file, the triggers and unsaved changes stay as they are
	QString renamePreset(const QString& fileName, const QString& newName);
	// - copies the file as it was saved last, the copy is not loaded
	QString duplicatePreset(const QString& fileName);
	// - moves the file to the Trash, the triggers stay as they are
	QString deletePreset(const QString& fileName);

	// returns if this is the file of the loaded preset
	bool isLoadedPreset(const QString& fileName) const;

	// returns the directory where the preset files are stored
	QString getPresetDirectory() const;

	// returns the base name of the preset file to be displayed in GUI
	QString getPresetName() const;

	// returns if the current preset has been changed but not stored yet
	bool getPresetChangedButNotSaved() const { return m_presetChangedButNotSaved; }

	// starts or stops what is only needed for the graphs
	void updateGraphs();

	// updates the presetChangedButNotSaved status
	void onPresetChanged();

	// opens a QFileDialog to choose the fileName for a preset and calls savePresetAs()
	// - returns false if it was not saved, i.e. because the user canceled the dialog
	bool openSavePresetAsDialog();

	// opens a QFileDialog to choose the fileName of a preset and calls loadPreset()
	void openLoadPresetDialog();


	// ------------------- Undo --------------------------------

	bool getCanUndo() const { return m_undoHistory.canUndo(); }
	bool getCanRedo() const { return m_undoHistory.canRedo(); }
	QString getUndoName() const { return m_undoHistory.undoName(); }
	QString getRedoName() const { return m_undoHistory.redoName(); }

	// undoes or repeats the last change of the preset settings, or of the text that is being edited
	// - never sends a cue or macro, only what is needed to release a target that is replaced, muted or switched off
	// - sends a tempo only if a tapped or typed one is restored by undoing just the tempo
	void undo();
	void redo();

	// all changes between true and false are a single step for undo
	void setDragging(bool dragging) { m_undoHistory.setDragging(dragging); }


	// ------------------- Functions used by GUI -----------------------------

	// returns the chosen consoleType as a string
	QString getConsoleType() const { return m_consoleType; }
	// sets the used console type (either "EOS" or "Cobalt")
	void setConsoleType(QString value);

    // returns if low solo mode is active
    bool getLowSoloMode() const { return m_lowSoloMode; }
    // enables or disables low solo mode
    void setLowSoloMode(bool value)
    {
        bool changed = (value != m_lowSoloMode);
        m_lowSoloMode = value;
        emit lowSoloModeChanged();
        if (changed) emit presetChanged();
    }

	// the texts of the About and Licenses windows, see AboutInfo.h
	QString getVersionLine() const { return AboutInfo::versionLine(m_buildInfo); }
	QString getBuildLines() const { return AboutInfo::buildLines(m_buildInfo); }
	QString getOwnCopyright() const { return AboutInfo::ownCopyright(); }
	QString getOwnLicense() const { return AboutInfo::ownLicense(); }
	QString getThirdPartyLicenses() const { return AboutInfo::thirdPartyLicenses(); }

    // Triggers a BPM Tap
    void triggerBeat();

    // this moment is the first beat of the synchronized effects, they are moved there
    // - without a tempo, it has to be called in time with the music and taps the tempo as well
    void resync();

    // Called when the tap button at the console was pressed. The first press is the first beat of the synchronized
    // effects, further ones in time with the music also tap the tempo.
    void tapFromConsole();
    // Returns the number of the macro that is this button, or 0 if there is none
    int getTapMacro() const { return m_effectSync.getTapMacro(); }

    // Sets a manual BPM
    void setBPM(float value);

    // returns if the bpm detection is currently active
    bool getBPMActive() { return m_bpmActive; }
    bool getBPMManual() { return m_bpmTap.hasBpm() && !m_autoBpm; }
    // enable or disables bpm detection
    // - only to be used internally, detection is active if Auto BPM or the waveform is enabled
    void setBPMActive(bool value);

    bool getAutoBpm() const { return m_autoBpm; }
    void setAutoBpm(bool value);

    // forward calls to BPMDetector
    // returns the current bpm
    float getBPM() { return getBPMManual() || m_bpm.getBPM() == 0.0f ? m_bpmTap.getBpm() : m_bpm.getBPM(); }
    // returns if the detected bpm is old and should be marked as such in the gui
    bool bpmIsOld() { return m_bpm.bpmIsOld(); }
    // sets the minium bpm of the range
    void setMinBPM(int value);
    // gets the minium bpm of the range
    int getMinBPM() { return m_bpm.getMinBPM(); }

    // set/get bpm mute
    bool getBPMMute() { return m_bpmOSC.getBPMMute(); }
    // mutes or unmutes the six triggers, as a single step for undo
    void setAllMuted(bool mute);
    void toggleBPMMute() { m_bpmOSC.toggleBPMMute(); emit bpmMuteChanged(); emit presetChanged(); }

    // set/get the waveform visibility
    bool getWaveformVisible() { return m_waveformVisible; }
    void setWaveformVisible(bool value);

    // Windows only: set/get if the window is drawn with OpenGL instead of Direct3D
    // - Direct3D is the default, because some OpenGL drivers keep a processor core busy
    // - is saved immediately, but only used at the next start
    // - belongs to the computer and not to the preset
    bool getUseOpenGl() const;
    void setUseOpenGl(bool value);

    // set/get if the graphs and level indicators are shown
    // - belongs to the computer and not to the preset
    bool getLiveView() const { return m_liveView; }
    bool getTriggerValuesVisible() const { return m_triggerValuesVisible; }
    void setTriggerValuesVisible(bool value) { if (value != m_triggerValuesVisible) { m_triggerValuesVisible = value; emit windowLayoutChanged(); } }
    int getTriggerAreaHeight() const { return m_triggerAreaHeight; }
    void setTriggerAreaHeight(int value) { if (value > 0 && value != m_triggerAreaHeight) { m_triggerAreaHeight = value; emit windowLayoutChanged(); } }
    void setLiveView(bool value);
    // set/get if the show view is used, also belongs to the computer
    bool getShowView() const { return m_showView; }
    void setShowView(bool value);
    bool getGraphsVisible() const { return m_liveView && !m_showView; }

    // Gets or sets the osc commands sent by the bpm detector
    QStringList getBPMOscCommands() { return m_bpmOSC.getCommands(); }
    void setBPMOscCommands(const QStringList commands)
    {
        bool changed = (commands != m_bpmOSC.getCommands());
        m_bpmOSC.setCommands(commands);
        if (changed) emit presetChanged();
    }

	// forward calls to AudioInputInterface
	// see AudioInputInterface.h for documentation
	QStringList getAvailableInputs() const { return m_audioInput->getAvailableInputs(); }
	QString getActiveInputName() const { return m_audioInput->getActiveInputName(); }
	void setInputByName(const QString& name) { m_audioInput->setInputByName(name); emit inputChanged(); emit presetChanged(); }
	bool isInputOpen() const { return m_audioInput->isOpen(); }
	// returns the peak of the sound that arrived last (0 to 1), or 0 if there was nothing new since the last call
	// - without Gain and Auto Gain, which make silence look loud
	qreal getInputLevel();
	qreal getVolume() const { return m_audioInput->getVolume(); }
	void setVolume(const qreal& value) { m_audioInput->setVolume(value); emit presetChanged(); }

	// forward calls to ScaledSpectrum of FFTAnalyzer
	// see ScaledSpectrum.h for documentation
	qreal getFftGain() const { return m_fft.getScaledSpectrum().getGain(); }
	void setFftGain(const qreal& value) { m_fft.getScaledSpectrum().setGain(value); emit gainChanged(); emit presetChanged(); }
	qreal getFftCompression() const { return m_fft.getScaledSpectrum().getCompression(); }
	void setFftCompression(const qreal& value) { m_fft.getScaledSpectrum().setCompression(value); emit compressionChanged(); emit presetChanged(); }
	bool getDecibelConversion() const { return m_fft.getScaledSpectrum().getDecibelConversion(); }
	void setDecibelConversion(bool value) { m_fft.getScaledSpectrum().setDecibelConversion(value); emit decibelConversionChanged(); emit presetChanged(); }
	bool getAgcEnabled() const { return m_fft.getScaledSpectrum().getAgcEnabled(); }
	void setAgcEnabled(bool value) { m_fft.getScaledSpectrum().setAgcEnabled(value); emit agcEnabledChanged(); emit presetChanged(); }

	// returns if the text is a complete IP address ("10.1" is not, although Qt accepts it)
	bool isIpAddress(const QString& text) const;
	// sends to this console of the Eos family from now on, called when it was chosen from the list of found consoles
	// - checks which protocols and ports work, and uses the best one
	void useConsole(const QString& address);
	// applies protocol and ports of a connection found by ConnectionCheck
	void useConnection(const QVariantMap& connection);
	// returns if this connection is the one in use
	bool isUsedConnection(const QVariantMap& connection) const;

	// forward calls to OSCNetworkManager
	// see OSCNetworkManager.h for documentation
	QString getOscIpAddress() const { return m_osc.getIpAddress().toString(); }
	void setOscIpAddress(const QString& value) { m_osc.setIpAddress(QHostAddress(value)); emit settingsChanged(); }
	quint16 getOscUdpTxPort() const { return m_osc.getUdpTxPort(); }
	void setOscUdpTxPort(const quint16& value) { m_osc.setUdpTxPort(value); emit settingsChanged(); }
	quint16 getOscUdpRxPort() const { return m_osc.getUdpRxPort(); }
	void setOscUdpRxPort(const quint16& value) { m_osc.setUdpRxPort(value); emit settingsChanged(); }
	quint16 getOscTcpPort() const { return m_osc.getTcpPort(); }
	void setOscTcpPort(const quint16& value) { m_osc.setTcpPort(value); emit settingsChanged(); }
	bool getOscEnabled() const { return m_osc.getEnabled(); }
	void setOscEnabled(bool value);
	bool getUseTcp() const { return m_osc.getUseTcp(); }
	void setUseTcp(bool value) { m_osc.setUseTcp(value); }
	bool getUseOsc_1_1() const { return m_osc.getUseOsc_1_1(); }
	void setUseOsc_1_1(bool value) { m_osc.setUseOsc_1_1(value); }
	bool isConnected() const { return m_osc.isConnected(); }
	QStringList getOscLog() const { return m_osc.getLog().getLines(); }
	bool getOscLogIncomingIsEnabled() const { return m_osc.getLogIncomingIsEnabled(); }
	bool getOscLogOutgoingIsEnabled() const { return m_osc.getLogOutgoingIsEnabled(); }
	void enableOscLogging(bool incoming, bool outgoing) { m_osc.enableLogging(incoming, outgoing); }
	void sendOscMessage(QString message, bool forced) { m_osc.sendMessage(message, forced); }
	void sendOscMessage(QString path, QString argument, bool forced) { m_osc.sendMessage(path, argument, forced); }
	void clearOscLog() const { m_osc.getLog().clear(); }

	// forward calls to OSCMapping
	// see OSCMapping.h for documentation
	bool getOscInputEnabled() const { return m_oscMapping.getInputEnabled(); }
	void setOscInputEnabled(bool value) { m_oscMapping.setInputEnabled(value); }

	// sends an OSC test message
	void sendOscTestMessage(QString message);

	// opens a dialog from a QML file
	void openDialog(const QString& qmlDialogFile, QString propertyName = "", QVariant propertyValue = QVariant());

	// shows an error message if a part of the GUI could not be loaded
	void showLoadingError(const QString& details);

	// opens a QFileDialog to choose the fileName and saves what the OSC monitor shows
	void saveOscLog();
	void saveOscLogAs(const QString& fileName, const QString& text);

	// opens a QFileDialog to choose the fileName and calls saveDiagnosticReportAs()
	void saveDiagnosticReport();
	// saves a report that users can attach to an issue, nothing is sent
	void saveDiagnosticReportAs(const QString& fileName);

	// removes dialog from openend dialogs list
	void dialogIsClosed(QObject* object);

	// returns the position on the screen for a window of this size beside a column of the main window, and above a row
	// in it, so that the column and the whole row stay visible
	QPoint getPositionBeside(QQuickItem* column, QQuickItem* row, int width, int height) const;

	// returns if the CTRL key is pressed
	bool controlIsPressed() const { return QGuiApplication::keyboardModifiers() & Qt::ControlModifier; }

	// returns the geometry of the main window
	QRect getWindowGeometry() const { return getMainWindow()->geometry(); }

	// returns the geometry of the window that contains the item
	QRect getWindowGeometryOfItem(const QVariant& item) const { return item.value<QQuickItem*>()->window()->geometry(); }

	// sets a property of a QQuickItem to a value without changing its bindings (in opposite to setting it from QML directly)
	void setPropertyWithoutChangingBindings(const QVariant& item, QString name, QVariant value);

	// returns if level feedback via OSC is enabled
	bool oscLevelFeedbackIsEnabled();
	// enables or disables the transmission of level feedback via OSC
	void enableOscLevelFeedback(bool value);

private:
	// ------------- used by undo and redo -------------
	// returns the triggers with the names used in the preset file
	QVector<QPair<QString, TriggerGuiController*>> getNamedTriggers() const;
	// returns all settings that belong to a preset
	QVariantMap getPresetValues() const;
	// returns everything that can be undone: the settings of the preset, and if the output is on
	QVariantMap getUndoValues() const;
	// makes all changes done by the function a single step for undo, together with other changes of that name that
	// follow within mergeTime in ms
	void changeAsStep(const QString& name, int mergeTime, const std::function<void()>& change);
	// applies the settings, but only the ones that are different
	void setPresetValues(const QVariantMap& values);
	void applyPresetState(const PresetState& state);
	// returns why the file "<name>.s2l" can't be created, or an empty string. The file oldFileName may be replaced.
	QString checkPresetName(const QString& name, const QString& oldFileName = QString()) const;
	// remembers the current settings as the content of the preset file, to know if it was changed
	void rememberSavedPreset() { m_savedPresets[m_currentPresetFilename] = getPresetValues(); }

	// instantiates the trigger generators
	void initializeGenerators();

	// connects the trigger generators with the GUI by creating GuiControllers and setting context properties
	void connectGeneratorsWithGui();

	// returns the main window
	QQuickWindow* getMainWindow() const;

	// checks if settings format is valid
	bool settingsFormatIsValid(QSettings& settings) const;

public:
	// Windows only: returns if this start should use Direct3D (Qt translates OpenGL to it with ANGLE)
	// - the environment variable QT_OPENGL of Qt has priority over the setting
	static bool shouldUseDirect3D();

private slots:
	// sends current state via OSC if connection changed
	void onConnectedChanged();

public:
	// returns the current spectrum outline with values in the range 0...1, used by PlotItem
	const QVector<float>& getSpectrum() const { return m_fft.getNormalizedSpectrum(); }
	// returns the BPMDetector, which has the data of the waveform, used by PlotItem
	const BPMDetector& getBPMDetector() const { return m_bpm; }

 // to allow access from OSCMapping class without getters
	TriggerGuiController* m_bassController;  // GUI Controller for Bass TriggerGenerator
	TriggerGuiController* m_loMidController;  // GUI Controller for LoMid TriggerGenerator
	TriggerGuiController* m_hiMidController;  // GUI Controller for HiMid TriggerGenerator
	TriggerGuiController* m_highController;  // GUI Controller for High TriggerGenerator
    TriggerGuiController* m_envelopeController;  // GUI Controller for Level TriggerGenerator
	TriggerGuiController* m_silenceController;  // GUI Controller for Silence TriggerGenerator

protected:
	QQmlApplicationEngine*		m_qmlEngine;  // pointer to QmlEngine (created in main.cpp)
	QVector<TriggerGeneratorInterface*> m_triggerContainer;  // list of all TriggerGenerators
	MonoAudioBuffer				m_buffer;  // MonoAudioBuffer instance
	AudioInputInterface*		m_audioInput;  // pointer to AudioInputInterface implementation
	FFTAnalyzer					m_fft;  // FFTAnalyzer instance
	OSCNetworkManager			m_osc;  // OSCNetworkManager instance
	QString						m_consoleType;  // console type as string
	QTimer						m_fftUpdateTimer;  // Timer used to trigger FFT update
	QString						m_currentPresetFilename;  // file path and name of active preset
	QTimer						m_autosaveTimer;  // Timer used to save the current state after a change
	bool						m_presetChangedButNotSaved = false;  // true, if the preset has been changed but not saved yet
	UndoHistory					m_undoHistory;  // previous states of the preset settings
	bool						m_groupingChanges;  // true while changeAsStep() is running
	bool						m_replacingPreset;  // true while many settings are replaced at once, these are not single changes
	std::function<bool(const QString&)> m_moveToTrash;  // the tests replace it, to keep the Trash of the user clean
	QHash<QString, QVariantMap>	m_savedPresets;  // settings that were saved in or loaded from a file (file name -> settings)
	BuildInfo					m_buildInfo{VERSION_STRING, "dev", QString(), QString()};  // for the About window
	bool						m_isFirstStart = false;  // true if there were no settings when the app was started
	int64_t						m_levelSamples = 0;  // number of samples at the last call of getInputLevel()
	QMap<QString, QObject*>		m_dialogs;  // list of all open dialogs (QML-filename -> GUI element instance)
	ConsoleFinder				m_consoleFinder;  // finds consoles on the network
	ConnectionCheck				m_connectionCheck;  // finds the ports a console answers on
	OSCMapping					m_oscMapping;  // OSCMapping instance
	QTimer						m_oscUpdateTimer;  // Timer used to trigger OSC level feedback
    bool                        m_lowSoloMode;  // true if low solo mode is active
    BPMOscControler             m_bpmOSC; // Manages transmiting the bpm via osc
    BPMDetector                 m_bpm; // BPMDetector instance
    BPMTapDetector              m_bpmTap; // BPMTapDetector instance
    bool                        m_bpmActive; // true if the bpm detection is active
    SyncController              m_effectSync; // keeps effects on the beat
    int                         m_beatUpdates; // calls of updateBPM() since the last search for the beat
    QElapsedTimer               m_consoleTaps; // time since the last call of tapFromConsole()
    QElapsedTimer               m_resyncTaps; // time since the last call of resync() that tapped the tempo
    QTimer                      m_bpmUpdatetimer; // Timer to trigger bpm update
    bool                        m_waveformVisible; // true if the waveform is visible
    bool                        m_autoBpm; // true if BPM should be set automatically
    bool                        m_triggerValuesVisible; // true if frequency, width and times of the triggers are shown
    int                         m_triggerAreaHeight; // height of the area with the triggers in the main window
    bool                        m_liveView; // true if graphs and level indicators are shown
    bool                        m_showView; // true if the main window has the view for running a show
    QTimer                      m_displayTimer; // Timer to redraw graphs and level indicators

	TriggerGenerator* m_bass;  // pointer to Bass TriggerGenerator instance
	TriggerGenerator* m_loMid;  // pointer to LoMid TriggerGenerator instance
	TriggerGenerator* m_hiMid;  // pointer to HiMid TriggerGenerator instance
	TriggerGenerator* m_high;  // pointer to High TriggerGenerator instance
	TriggerGenerator* m_envelope;  // pointer to Level TriggerGenerator instance
	TriggerGenerator* m_silence;  // pointer to Silence TriggerGenerator instance

};

#endif // MAINCONTROLLER_H
