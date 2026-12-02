# Applies the Boost odeint patch idempotently.
#
# Boost 1.84's libs/numeric/odeint/CMakeLists.txt links Boost::mpi unconditionally.
# That imported target only exists when BOOST_ENABLE_MPI is ON (it is OFF by
# default here), and Boost::mpl is not exported by this superproject build, so
# CMake >= 3.30 fails at generate time with "target Boost::mpi was not found".
# The patch moves the MPI dependency behind if(BOOST_ENABLE_MPI) and drops the
# unused MPL entry.
#
# ExternalProject re-runs PATCH_COMMAND whenever the command changes. A bare
# `git apply` would then fail on a source tree that a previous build already
# patched ("patch does not apply"), e.g. after editing the patch files or on
# a reused/cached build directory. Instead, first check the forward direction
# and only apply when needed; if the forward check fails but the reverse check
# succeeds, the tree is already patched and the step succeeds without touching
# anything.
#
# --git-dir points at a marker that never exists. This prevents git from
# detecting the enclosing OrcaSlicer work tree when the deps build lives inside
# it, so git apply behaves like a plain patch tool with paths resolved relative
# to BOOST_SRC_DIR.
#
# Variables expected via -D on the cmake -P command line:
#   BOOST_SRC_DIR  absolute path of the extracted Boost source tree
#   BOOST_PATCH    absolute path of 0001-odeint-mpi.patch

set(_git git
    "--git-dir=${BOOST_SRC_DIR}/.git-disabled-marker"
    -C "${BOOST_SRC_DIR}")
set(_args --ignore-space-change --whitespace=fix)

execute_process(
    COMMAND ${_git} apply --check ${_args} "${BOOST_PATCH}"
    RESULT_VARIABLE _fwd
    OUTPUT_VARIABLE _fwd_out
    ERROR_VARIABLE _fwd_err)

if("${_fwd}" STREQUAL "0")
    execute_process(
        COMMAND ${_git} apply --verbose ${_args} "${BOOST_PATCH}"
        RESULT_VARIABLE _res
        OUTPUT_VARIABLE _out
        ERROR_VARIABLE _err)

    if(NOT "${_res}" STREQUAL "0")
        message(FATAL_ERROR
            "Failed to apply ${BOOST_PATCH}:\n${_out}\n${_err}")
    endif()
else()
    execute_process(
        COMMAND ${_git} apply --check --reverse ${_args} "${BOOST_PATCH}"
        RESULT_VARIABLE _rev
        OUTPUT_VARIABLE _rev_out
        ERROR_VARIABLE _rev_err)

    if("${_rev}" STREQUAL "0")
        message(STATUS "Already applied, skipping: ${BOOST_PATCH}")
    else()
        message(FATAL_ERROR
            "Patch does not match source: ${BOOST_PATCH}\n"
            "Forward check:\n${_fwd_out}\n${_fwd_err}\n"
            "Reverse check:\n${_rev_out}\n${_rev_err}")
    endif()
endif()
