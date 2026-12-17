# Template version: 0.0.1
# Sets the version of CMakeLists.txt file.
# Never, under any circumstances, change this line. It is used by
# the module generation script to identify the template version.

#======================== Library configuration ===============================#
# Publicly included directories to provide headers include
set( Ucpd_PublicIncludeDirs

)


# Privately included directories to provide headers include
set( Ucpd_PrivateIncludeDirs
    ${CMAKE_CURRENT_SOURCE_DIR}
)


# Source files list for current library generation
set( Ucpd_SourceFiles
    Ucpd.c
    Ucpd_Reg.c
)


# List of public header files provided by the current library
set( Ucpd_PublicHeaders
    Ucpd_Types.h
    Ucpd_Pins.h
    Ucpd_Port.h
)


# List of dependent libraries that are publicly used by the current library
set( Ucpd_PublicDependentLibs
    Ral_Lib
)


# List of dependent libraries that are privately used by the current library
set( Ucpd_PrivateDependentLibs
    Rcc_Lib
    Nvic_Lib
    Gpio_Lib
    Gpdma_Lib
    Cache_Lib
)


#========================== Library generation ================================#
# Create library
add_library(Ucpd_Lib STATIC ${Ucpd_SourceFiles})


# Include necessary libraries to the target
target_link_libraries( Ucpd_Lib
    PUBLIC
        ${Ucpd_PublicDependentLibs}
    PRIVATE
        ${Ucpd_PrivateDependentLibs}
)


# Set public headers directory path in build folder
set(PUBLIC_HEADERS_DIR ${CMAKE_CURRENT_BINARY_DIR}/PublicHeaders)

# Generates the public headers directory in build folder
file(MAKE_DIRECTORY ${PUBLIC_HEADERS_DIR})

# Process all public headers
foreach(PublicHeader IN LISTS Ucpd_PublicHeaders)

    # Copy (or configure) only the public header there
    configure_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/${PublicHeader}
        ${PUBLIC_HEADERS_DIR}/${PublicHeader}
        COPYONLY
    )

endforeach()


# Set include directories for the created target
target_include_directories( Ucpd_Lib
    PUBLIC
        $<BUILD_INTERFACE:${PUBLIC_HEADERS_DIR}>
        $<INSTALL_INTERFACE:include>
        ${Ucpd_PublicIncludeDirs}
    PRIVATE
        ${Ucpd_PrivateIncludeDirs}
)


# Print status message
message(STATUS "Ucpd_Lib library created")

#========================= Documentation configuration ========================#
if(DOXYGEN_AVAILABLE STREQUAL "ON")
    Doxygen_AddPath("${CMAKE_CURRENT_SOURCE_DIR}/")
endif()

#========================= Unit tests configuration ===========================#
if(UNIT_TESTING_AVAILABLE STREQUAL "ON")
    UnitTesting_AddPath("${CMAKE_CURRENT_SOURCE_DIR}/Tests/UnitTests")
endif()

#===================== Integration tests configuration ========================#
if(INTEGRATION_TESTING_AVAILABLE STREQUAL "ON")
    IntegrationTesting_AddPath("${CMAKE_CURRENT_SOURCE_DIR}/Tests/IntegrationTests")
endif()
