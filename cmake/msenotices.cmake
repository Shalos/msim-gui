# Script mode (cmake -P): writes the notices of the third-party code that is in the exported program.
# Variables: TABLE (docs/third-party.md), SOURCE_DIR (the repository), MSIM_CORE_DIR and MATHLIB_DIR (the directories
# msim-core and mathlib were fetched into), OUTPUT (the text file to write).
#
# The tables of TABLE whose header starts with "| Library |" are read. Of every row whose column "In the exported
# program" is "yes" the output gets a section: the library's name, its version, license and address as the row gives
# them, then the full text of every file its column "License file" names, in the order of the rows. A license file is
# a path relative to SOURCE_DIR, written in backquotes; "${msim_core_SOURCE_DIR}" and "${mathlib_SOURCE_DIR}" at its
# start stand for MSIM_CORE_DIR and MATHLIB_DIR; several files are separated by commas; "none" says that the library
# carries no license file. The script fails if such a row names no license file or one that does not exist, if a row
# says neither "yes" nor "no", or if no table is found.
#
# The output depends on nothing but the table and the license files: no time, no path of this machine.

cmake_policy(VERSION 3.28)

foreach(required TABLE SOURCE_DIR MSIM_CORE_DIR MATHLIB_DIR OUTPUT)
    if(NOT DEFINED ${required} OR "${${required}}" STREQUAL "")
        message(FATAL_ERROR "msenotices: ${required} is not set")
    endif()
endforeach()

# Text with ";", "[" and "]" taken out, so that it can be handled as CMake lists.
function(notices_encode text result)
    string(REPLACE ";" "<SEMICOLON>" text "${text}")
    string(REPLACE "[" "<OPEN>" text "${text}")
    string(REPLACE "]" "<CLOSE>" text "${text}")
    set(${result} "${text}" PARENT_SCOPE)
endfunction()

function(notices_decode text result)
    string(REPLACE "<SEMICOLON>" ";" text "${text}")
    string(REPLACE "<OPEN>" "[" text "${text}")
    string(REPLACE "<CLOSE>" "]" text "${text}")
    set(${result} "${text}" PARENT_SCOPE)
endfunction()

file(READ "${TABLE}" tableText)
notices_encode("${tableText}" tableText)
string(REPLACE "\r" "" tableText "${tableText}")
string(REPLACE "\n" ";" tableLines "${tableText}")

set(rule "--------------------------------------------------------------------------------")
set(output "Third-party notices\n===================\n\nThis program contains the software listed below. Each part is used under its own license, which follows its\nname.\n")
set(columnLibrary -1)
set(sections 0)
set(tables 0)

foreach(line IN LISTS tableLines)
    if(NOT line MATCHES "^\\|.*\\|[ \t]*$")
        # the table has ended
        set(columnLibrary -1)
        continue()
    endif()
    # the cells: what stands between the bars
    string(REGEX REPLACE "^\\|" "" cells "${line}")
    string(REGEX REPLACE "\\|[ \t]*$" "" cells "${cells}")
    string(REPLACE "|" ";" cells "${cells}")
    set(stripped "")
    foreach(cell IN LISTS cells)
        string(STRIP "${cell}" cell)
        # an empty cell must stay an element of the list
        list(APPEND stripped "${cell}<END>")
    endforeach()
    list(LENGTH stripped cellCount)

    if(line MATCHES "^\\|[ \t]*Library[ \t]*\\|")
        list(FIND stripped "Library<END>" columnLibrary)
        list(FIND stripped "Version<END>" columnVersion)
        list(FIND stripped "License<END>" columnLicense)
        list(FIND stripped "License file<END>" columnFile)
        list(FIND stripped "In the exported program<END>" columnShipped)
        if(columnVersion LESS 0 OR columnLicense LESS 0 OR columnFile LESS 0 OR columnShipped LESS 0)
            message(FATAL_ERROR "msenotices: a table of ${TABLE} lacks one of the columns Version, License, License file, In the exported program")
        endif()
        set(columnCount ${cellCount})
        math(EXPR tables "${tables} + 1")
        continue()
    endif()
    if(columnLibrary LESS 0 OR line MATCHES "^\\|[ \t]*-")
        continue()
    endif()
    if(NOT cellCount EQUAL columnCount)
        message(FATAL_ERROR "msenotices: a row of ${TABLE} has ${cellCount} cells where its table has ${columnCount}: ${line}")
    endif()

    foreach(column Library Version License File Shipped)
        list(GET stripped ${column${column}} value)
        string(REPLACE "<END>" "" value "${value}")
        set(cell${column} "${value}")
    endforeach()

    # "[Name](address)" or a plain name
    set(name "${cellLibrary}")
    set(address "")
    if(cellLibrary MATCHES "^<OPEN>(.*)<CLOSE>\\((.*)\\)$")
        set(name "${CMAKE_MATCH_1}")
        set(address "${CMAKE_MATCH_2}")
    endif()
    if(cellShipped STREQUAL "no")
        continue()
    endif()
    if(NOT cellShipped STREQUAL "yes")
        message(FATAL_ERROR "msenotices: the row of ${name} in ${TABLE} says '${cellShipped}' under 'In the exported program'; it must be yes or no")
    endif()

    string(REPLACE "`" "" version "${cellVersion}")
    string(REPLACE "`" "" license "${cellLicense}")
    notices_decode("${name}" name)
    notices_decode("${version}" version)
    notices_decode("${license}" license)
    string(APPEND output "\n${rule}\n${name}\nVersion: ${version}\nLicense: ${license}\n")
    if(NOT address STREQUAL "")
        string(APPEND output "${address}\n")
    endif()
    string(APPEND output "${rule}\n")

    if(cellFile STREQUAL "")
        message(FATAL_ERROR "msenotices: ${name} is in the exported program and its row in ${TABLE} names no license file")
    endif()
    if(cellFile STREQUAL "none")
        string(APPEND output "\nThe sources of ${name} carry no license file.\n")
    else()
        string(REPLACE "`" "" files "${cellFile}")
        string(REPLACE "," ";" files "${files}")
        foreach(file IN LISTS files)
            string(STRIP "${file}" file)
            set(shown "${file}")
            string(REPLACE "\${msim_core_SOURCE_DIR}" "${MSIM_CORE_DIR}" file "${file}")
            string(REPLACE "\${mathlib_SOURCE_DIR}" "${MATHLIB_DIR}" file "${file}")
            if(NOT IS_ABSOLUTE "${file}")
                set(file "${SOURCE_DIR}/${file}")
            endif()
            if(NOT EXISTS "${file}" OR IS_DIRECTORY "${file}")
                message(FATAL_ERROR "msenotices: the license file '${shown}' of ${name} (${TABLE}) does not exist")
            endif()
            file(READ "${file}" licenseText)
            string(REPLACE "\r" "" licenseText "${licenseText}")
            string(STRIP "${licenseText}" licenseText)
            if(licenseText STREQUAL "")
                message(FATAL_ERROR "msenotices: the license file '${shown}' of ${name} (${TABLE}) is empty")
            endif()
            string(APPEND output "\n${licenseText}\n")
        endforeach()
    endif()
    math(EXPR sections "${sections} + 1")
endforeach()

if(tables EQUAL 0 OR sections EQUAL 0)
    message(FATAL_ERROR "msenotices: ${TABLE} has no table of libraries that are in the exported program")
endif()

file(CONFIGURE OUTPUT "${OUTPUT}" CONTENT "@output@" @ONLY NEWLINE_STYLE LF)
