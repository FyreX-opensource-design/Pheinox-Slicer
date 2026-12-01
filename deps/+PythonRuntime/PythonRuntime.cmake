#/|/ Copyright (c) preFlight 2025+ oozeBot, LLC
#/|/
#/|/ Released under AGPLv3 or higher
#/|/
# Downloads the Python embeddable runtime for bundling with preFlight.
# End users don't need Python installed - the runtime ships with the app.
#
# Windows: official "embeddable package" from python.org + pip bootstrap
# Linux:   built from source with --enable-shared for relocatable libpython
# macOS:   built from source with --enable-shared for relocatable libpython
#
# The runtime is installed to ${DESTDIR}/python-runtime/ and the main build
# copies it alongside the binary during the build step.
#
# IMPORTANT: The version here MUST match the Python version used to build
# preFlight (found by find_package(Python3) in the root CMakeLists.txt).
# The root CMakeLists.txt enforces this with a version check.

set(_py_version "3.14.4")
set(_py_ver_nodot "314")
set(_py_destdir "${${PROJECT_NAME}_DEP_INSTALL_PREFIX}/python-runtime")

if (MSVC)
    # Detect target architecture from the compiler
    if (CMAKE_GENERATOR_PLATFORM STREQUAL "ARM64" OR CMAKE_SYSTEM_PROCESSOR STREQUAL "ARM64")
        set(_py_arch "arm64")
        set(_py_hash "55bc0d232f16a8450e6c37c774e4cf397f5212d5e4603e5b92bd1fe85451eead")
    else ()
        set(_py_arch "amd64")
        set(_py_hash "cda80a9b1e75c0f1b4f9872ca1b417f0d19bce32facc811aea9180e70fad5fb9")
    endif ()

    set(_py_filename "python-${_py_version}-embed-${_py_arch}.zip")
    set(_py_url "https://www.python.org/ftp/python/${_py_version}/${_py_filename}")

    ExternalProject_Add(dep_PythonRuntime
        URL             "${_py_url}"
        URL_HASH        SHA256=${_py_hash}
        DOWNLOAD_DIR    ${${PROJECT_NAME}_DEP_DOWNLOAD_DIR}/PythonRuntime
        DOWNLOAD_NO_EXTRACT OFF
        SOURCE_DIR      "${_py_destdir}"
        CONFIGURE_COMMAND ""
        BUILD_COMMAND     ""
        # Enable site imports so standalone python.exe can find site-packages.
        # pip is NOT pre-installed; users bootstrap it themselves via the
        # Python Console in Preferences (instructions provided in the UI).
        INSTALL_COMMAND ${CMAKE_COMMAND}
            -DPTH_FILE=${_py_destdir}/python${_py_ver_nodot}._pth
            -P ${CMAKE_CURRENT_LIST_DIR}/enable_site_imports.cmake
    )

elseif (APPLE)
    # macOS: build Python from source with --enable-shared for embedding.
    # ensurepip included so pip is available out of the box.
    set(_py_hash "d923c51303e38e249136fc1bdf3568d56ecb03214efdef48516176d3d7faaef8")
    set(_py_url "https://www.python.org/ftp/python/${_py_version}/Python-${_py_version}.tar.xz")

    include(ProcessorCount)
    ProcessorCount(_nproc)
    if (_nproc EQUAL 0)
        set(_nproc 4)
    endif ()

    ExternalProject_Add(dep_PythonRuntime
        URL             "${_py_url}"
        URL_HASH        SHA256=${_py_hash}
        DOWNLOAD_DIR    ${${PROJECT_NAME}_DEP_DOWNLOAD_DIR}/PythonRuntime
        BUILD_IN_SOURCE ON
        CONFIGURE_COMMAND ./configure
            --prefix=${_py_destdir}
            --enable-shared
            --disable-test-modules
            "CFLAGS=-mmacosx-version-min=${DEP_OSX_TARGET}"
            "LDFLAGS=-mmacosx-version-min=${DEP_OSX_TARGET} -Wl,-rpath,@loader_path"
        BUILD_COMMAND make -j${_nproc}
        INSTALL_COMMAND make install
    )

else ()
    # Linux: build Python from source with --enable-shared for embedding.
    # RPATH is set to $ORIGIN so libpython can be found relative to the binary.
    # ensurepip included so pip is available out of the box.
    set(_py_hash "d923c51303e38e249136fc1bdf3568d56ecb03214efdef48516176d3d7faaef8")
    set(_py_url "https://www.python.org/ftp/python/${_py_version}/Python-${_py_version}.tar.xz")

    include(ProcessorCount)
    ProcessorCount(_nproc)
    if (_nproc EQUAL 0)
        set(_nproc 4)
    endif ()

    # Python 3.14 cannot build _ssl against OpenSSL 4 (SSLv3/TLSv1 methods removed;
    # CPython only added OpenSSL 4 support in 3.15). Distros such as Arch/CachyOS
    # already ship a side-by-side OpenSSL 3 for this reason. Prefer that when the
    # default libssl is 4.x, otherwise `make install` fails looking for
    # Modules/_ssl.cpython-*.so after the module is renamed _ssl_failed.*.so.
    set(_py_pkg_config_path "$ENV{PKG_CONFIG_PATH}")
    set(_py_openssl_ver "")
    find_program(_py_pkg_config NAMES pkg-config pkgconf)
    if (_py_pkg_config)
        execute_process(
            COMMAND ${_py_pkg_config} --modversion openssl
            OUTPUT_VARIABLE _py_openssl_ver
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET
        )
    endif ()
    if (NOT _py_openssl_ver AND EXISTS "/usr/include/openssl/opensslv.h")
        file(STRINGS "/usr/include/openssl/opensslv.h" _py_openssl_major_line
             REGEX "^[ \t]*#[ \t]*define[ \t]+OPENSSL_VERSION_MAJOR[ \t]+")
        if (_py_openssl_major_line)
            string(REGEX REPLACE ".*OPENSSL_VERSION_MAJOR[ \t]+([0-9]+).*" "\\1"
                   _py_openssl_ver "${_py_openssl_major_line}")
            set(_py_openssl_ver "${_py_openssl_ver}.0.0")
        endif ()
    endif ()

    if (_py_openssl_ver VERSION_GREATER_EQUAL 4)
        set(_py_openssl3_pcdir "")
        foreach (_py_pcdir
            /usr/lib/openssl-3/pkgconfig
            /usr/lib64/openssl-3/pkgconfig
            /usr/local/lib/openssl-3/pkgconfig
            /usr/local/lib64/openssl-3/pkgconfig
        )
            if (EXISTS "${_py_pcdir}/openssl.pc")
                set(_py_openssl3_pcdir "${_py_pcdir}")
                break()
            endif ()
        endforeach ()
        if (NOT _py_openssl3_pcdir)
            message(FATAL_ERROR
                "Python ${_py_version} cannot build the _ssl module against OpenSSL ${_py_openssl_ver}. "
                "Install OpenSSL 3 development files (Arch/CachyOS: pacman -S openssl-3) and re-run.")
        endif ()
        if (_py_pkg_config_path)
            set(_py_pkg_config_path "${_py_openssl3_pcdir}:${_py_pkg_config_path}")
        else ()
            set(_py_pkg_config_path "${_py_openssl3_pcdir}")
        endif ()
        message(STATUS "Python runtime: OpenSSL ${_py_openssl_ver} is too new; using OpenSSL 3 via ${_py_openssl3_pcdir}")
    endif ()

    set(_py_configure_cmd ./configure)
    if (_py_pkg_config_path)
        set(_py_configure_cmd ${CMAKE_COMMAND} -E env "PKG_CONFIG_PATH=${_py_pkg_config_path}" ./configure)
    endif ()

    ExternalProject_Add(dep_PythonRuntime
        URL             "${_py_url}"
        URL_HASH        SHA256=${_py_hash}
        DOWNLOAD_DIR    ${${PROJECT_NAME}_DEP_DOWNLOAD_DIR}/PythonRuntime
        BUILD_IN_SOURCE ON
        CONFIGURE_COMMAND ${_py_configure_cmd}
            --prefix=${_py_destdir}
            --enable-shared
            --disable-test-modules
            "LDFLAGS=-Wl,-rpath,\\$$ORIGIN"
        BUILD_COMMAND make -j${_nproc}
        INSTALL_COMMAND make install
        COMMAND ${CMAKE_COMMAND} -E env
            "LD_LIBRARY_PATH=${_py_destdir}/lib"
            "${_py_destdir}/bin/python3" -c "import ssl"
    )
endif ()
