# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
cmake_minimum_required(VERSION 3.16)
project(qrb_joint_command_tests LANGUAGES CXX)
enable_testing()
set(QCNODE_INCLUDE_DIR "" CACHE PATH "QCNode 2.0 include directory")
if(NOT EXISTS "${QCNODE_INCLUDE_DIR}/QC/Common/QCString.hpp")
    message(FATAL_ERROR "Set QCNODE_INCLUDE_DIR to the QCNode 2.0 headers")
endif()
add_executable(joint_command_test joint_command_test.cpp
    ${QCNODE_INCLUDE_DIR}/../source/Infras/Memory/BufferDescriptor.cpp)
target_include_directories(joint_command_test PRIVATE ../include ${QCNODE_INCLUDE_DIR})
target_compile_features(joint_command_test PRIVATE cxx_std_17)
target_compile_options(joint_command_test PRIVATE -Wall -Wextra)
add_test(NAME joint_command_descriptor COMMAND joint_command_test)
