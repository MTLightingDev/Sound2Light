find_package(Qt5 REQUIRED COMPONENTS Test)

# Each suite is a separate program, so that a crash doesn't hide the results of the others.
foreach(SUITE osc triggers presets dialogs audio)
    add_executable(tst_${SUITE} tst_${SUITE}.cpp TestApp.h)
    target_link_libraries(tst_${SUITE} PRIVATE Sound2LightCore Qt5::Test)
    add_test(NAME ${SUITE} COMMAND tst_${SUITE})
    set_tests_properties(${SUITE} PROPERTIES
        TIMEOUT 180
        # no screen or graphics card required:
        ENVIRONMENT "QT_QPA_PLATFORM=offscreen;QT_QUICK_BACKEND=software"
    )
endforeach()

# Takes the screenshots for the Microsoft Store, not part of a normal build
add_executable(screenshots EXCLUDE_FROM_ALL screenshots.cpp TestApp.h)
target_link_libraries(screenshots PRIVATE Sound2LightCore Qt5::Test)
