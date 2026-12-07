string(RANDOM LENGTH 10 ALPHABET 0123456789abcdef unique)
set(example "${CMAKE_CURRENT_BINARY_DIR}/control-replay-${unique}")
execute_process(COMMAND "${PROGRAM}" --write-example "${example}" RESULT_VARIABLE result OUTPUT_QUIET)
if(NOT result EQUAL 0)
    message(FATAL_ERROR "Cannot generate replay fixture")
endif()
execute_process(COMMAND "${PROGRAM}" --replay "${example}/frames.csv" --output "${example}/output.csv"
    --actions "${example}/actions.csv" RESULT_VARIABLE result OUTPUT_VARIABLE report)
# Full board behavior includes 49 initial samples of public support confirmation.
if(NOT result EQUAL 0 OR NOT report MATCHES "replay_rows=400 valid_candidates=301 policy_requests=24")
    message(FATAL_ERROR "Replay failed: ${report}")
endif()
file(SHA256 "${example}/output.csv" before)
execute_process(COMMAND "${PROGRAM}" --replay "${example}/frames.csv" --output "${example}/output.csv"
    RESULT_VARIABLE result OUTPUT_QUIET ERROR_QUIET)
file(SHA256 "${example}/output.csv" after)
if(result EQUAL 0 OR NOT before STREQUAL after)
    message(FATAL_ERROR "Existing control log must not be overwritten")
endif()
execute_process(COMMAND "${PROGRAM}" --replay "${example}/frames.csv" --output "${example}/missing-policy.csv"
    RESULT_VARIABLE result OUTPUT_VARIABLE report)
if(NOT result EQUAL 0 OR NOT report MATCHES "valid_candidates=151")
    message(FATAL_ERROR "Missing inference must expire instead of reusing actions indefinitely")
endif()
