add_subdirectory(submodules)

if (DISCORD_ENABLED AND WIN32)
    add_subdirectory(discord)
endif ()
