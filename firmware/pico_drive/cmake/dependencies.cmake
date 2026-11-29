# Audited upstream references; no SDK or wireless-stack download at configure.
set(R2B4_PICO_SDK_REVISION 079c6f39023649b154152db30f1d781e884879bc)
set(R2B4_TINYUSB_REVISION 86ad6e56c1700e85f1c5678607a762cfe3aa2f47)
set(PICOTOOL_GIT_BRANCH 2041936441b48a3cc53ae3da9e805229fe8f4e18)
foreach(component IN ITEMS SDK TINYUSB)
    if(component STREQUAL "SDK")
        set(component_path "$ENV{PICO_SDK_PATH}")
        set(expected_revision "${R2B4_PICO_SDK_REVISION}")
    else()
        set(component_path "$ENV{PICO_SDK_PATH}/lib/tinyusb")
        set(expected_revision "${R2B4_TINYUSB_REVISION}")
    endif()
    execute_process(COMMAND git -C "${component_path}" rev-parse HEAD
        OUTPUT_VARIABLE actual_revision OUTPUT_STRIP_TRAILING_WHITESPACE
        RESULT_VARIABLE revision_result ERROR_QUIET)
    if(NOT revision_result EQUAL 0 OR NOT actual_revision STREQUAL expected_revision)
        message(FATAL_ERROR "${component}: use audited revision ${expected_revision}; got ${actual_revision}")
    endif()
endforeach()
