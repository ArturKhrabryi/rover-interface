if(NOT EXISTS "${OUTPUT}")
    file(COPY_FILE "${INPUT}" "${OUTPUT}")
endif()
