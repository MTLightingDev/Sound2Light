find_package(Qt5 REQUIRED COMPONENTS Test)

# Each suite is a separate program, so that a crash doesn't hide the results of the others.
foreach(SUITE osc triggers presets dialogs audio diagnostics sync)
    add_executable(tst_${SUITE} tst_${SUITE}.cpp TestApp.h)
    target_link_libraries(tst_${SUITE} PRIVATE Sound2LightCore Qt5::Test)
    add_test(NAME ${SUITE} COMMAND tst_${SUITE})
    set_tests_properties(${SUITE} PROPERTIES
        TIMEOUT 180
        # no screen or graphics card required:
        # and on Windows, Qt only prints the results if it is told to, otherwise they are sent to the debugger:
        ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_QUICK_BACKEND=software;QT_FORCE_STDERR_LOGGING=1"
    )
endforeach()

# On Windows, Qt 5.15 crashes when it shows a message box without a screen (QMessageBox::showEvent uses
# the native interface, which "offscreen" doesn't have). So this suite opens real windows there, like the app.
if(WIN32)
    set_tests_properties(dialogs PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=windows;QT_QUICK_BACKEND=software;QT_FORCE_STDERR_LOGGING=1")
endif()

# Takes the screenshots for the Microsoft Store, not part of a normal build
add_executable(screenshots EXCLUDE_FROM_ALL screenshots.cpp TestApp.h)
target_link_libraries(screenshots PRIVATE Sound2LightCore Qt5::Test)
