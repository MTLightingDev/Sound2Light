TARGET = s2l
LANGUAGE = C++

TEMPLATE = app

QT += qml quick multimedia quickwidgets network widgets

CONFIG += c++17 thread

QMAKE_CXXFLAGS += -Wall

SOURCES += main.cpp \
    FFTAnalyzer.cpp \
    MainController.cpp \
    MonoAudioBuffer.cpp \
    QAudioInputWrapper.cpp \
    ScaledSpectrum.cpp \
    TestSignal.cpp \
    TriggerFilter.cpp \
    OSCParser.cpp \
    TriggerGenerator.cpp \
    TriggerGuiController.cpp \
    TriggerOscParameters.cpp \
    OSCMessage.cpp \
    OSCMapping.cpp \
    OSCNetworkManager.cpp \
    PlotItem.cpp \
    BPMDetector.cpp \
    BPMOscControler.cpp \
    BPMTapDetector.cpp \
    DiagnosticLog.cpp \
    ConsoleFinder.cpp \
    ConnectionCheck.cpp \
    UndoHistory.cpp \
    EffectSync.cpp \
    SyncController.cpp \
    BeatTracker.cpp \
    MessageLog.cpp \
    AboutInfo.cpp \
    ../third_party/EosSyncKit/src/discovery.cpp

INCLUDEPATH += ../third_party/EosSyncKit/include
win32: LIBS += -lws2_32 -liphlpapi
# (WSAPoll and inet_pton/inet_ntop need Windows Vista or later, older MinGW defaults to Windows XP)
win32: DEFINES += NOMINMAX _WIN32_WINNT=0x0601

RESOURCES += qml.qrc \
    images.qrc \
    licenses.qrc
macos: RESOURCES += licenses-macos.qrc

# only CMake makes build numbers
DEFINES += NO_BUILD_NUMBER

# Additional import path used to resolve QML modules in Qt Creator's code model
QML_IMPORT_PATH =

# Default rules for deployment.
# include(deployment.pri)

HEADERS += \
    ffft/Array.h \
    ffft/Array.hpp \
    ffft/def.h \
    ffft/DynArray.h \
    ffft/DynArray.hpp \
    ffft/FFTReal.h \
    ffft/FFTReal.hpp \
    ffft/FFTRealFixLen.h \
    ffft/FFTRealFixLen.hpp \
    ffft/FFTRealFixLenParam.h \
    ffft/FFTRealPassDirect.h \
    ffft/FFTRealPassDirect.hpp \
    ffft/FFTRealPassInverse.h \
    ffft/FFTRealPassInverse.hpp \
    ffft/FFTRealSelect.h \
    ffft/FFTRealSelect.hpp \
    ffft/FFTRealUseTrigo.h \
    ffft/FFTRealUseTrigo.hpp \
    ffft/OscSinCos.h \
    ffft/OscSinCos.hpp \
    AudioInputInterface.h \
    BasicFFTInterface.h \
    FFTAnalyzer.h \
    FFTRealWrapper.h \
    MainController.h \
    MonoAudioBuffer.h \
    QAudioInputWrapper.h \
    ScaledSpectrum.h \
    TestSignal.h \
    TriggerGeneratorInterface.h \
    TriggerFilter.h \
    OSCParser.h \
    utils.h \
    TriggerGenerator.h \
    TriggerGuiController.h \
    TriggerOscParameters.h \
    versionInfo.h \
    OSCMessage.h \
    OSCMapping.h \
    OSCNetworkManager.h \
    PlotItem.h \
    QCircularBuffer.h \
    BPMDetector.h \
    BPMOscControler.h \
    BPMTapDetector.h \
    DiagnosticLog.h \
    ConsoleFinder.h \
    ConnectionCheck.h \
    UndoHistory.h \
    EffectSync.h \
    SyncController.h \
    BeatTracker.h \
    MessageLog.h \
    AboutInfo.h \
    ../third_party/EosSyncKit/include/eossynckit/discovery.h \
    ../third_party/EosSyncKit/src/address_choice.h \
    ../third_party/EosSyncKit/src/slp_questions.h

DISTFILES += \
    LICENSE.txt \
    README.md
