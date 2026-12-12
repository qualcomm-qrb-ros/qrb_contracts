// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "QRB/Memory/Control/JointCommandBufferDescriptor.hpp"
#include <cstdlib>
#include <iostream>
#include <limits>

#define CHECK( c )                                                                                 \
    do                                                                                             \
    {                                                                                              \
        if ( !( c ) )                                                                              \
        {                                                                                          \
            std::cerr << "line " << __LINE__ << ": " #c "\n";                                      \
            std::abort();                                                                          \
        }                                                                                          \
    } while ( 0 )
int main()
{
    using namespace QRB::Memory;
    JointCommand_t targets[2];
    JointCommandBufferDescriptor_t d;
    CHECK( d.mode == JointCommandMode::UNSPECIFIED );
    CHECK( d.GetJointPtr( 0 ) == nullptr );
    d.pBuf = reinterpret_cast<uint8_t *>( targets );
    d.size = sizeof( targets );
    d.validSize = sizeof( targets );
    d.jointCount = 2;
    d.mode = JointCommandMode::POSITION;
    d.timestampNs = 123;
    CHECK( targets[0].name.Assign( "elbow" ) == QC::QC_STATUS_OK );
    targets[0].position = 1.25;
    CHECK( d.GetJointPtr( 0 ) == targets );
    CHECK( d.GetJointPtr( 1 ) == targets + 1 );
    CHECK( d.GetJointPtr( 2 ) == nullptr );
    auto copy = d;
    CHECK( copy.pBuf == d.pBuf && copy.mode == d.mode && copy.timestampNs == 123 );
    JointCommandBufferDescriptor_t assigned;
    QC::Memory::QCBufferDescriptorBase_t &base = d;
    assigned = base;
    CHECK( assigned.GetJointPtr( 1 ) == targets + 1 && assigned.mode == d.mode );
    assigned = std::move( d );
    CHECK( assigned.pBuf == d.pBuf && assigned.mode == d.mode );
    d.validSize--;
    CHECK( d.GetJointPtr( 0 ) == nullptr );
    d.validSize = sizeof( targets ) + 1;
    CHECK( d.GetJointPtr( 0 ) == nullptr );
    d.validSize = sizeof( targets );
    d.offset = 1;
    CHECK( d.GetJointPtr( 0 ) == nullptr );
    d.offset = std::numeric_limits<size_t>::max();
    CHECK( d.GetJointPtr( 0 ) == nullptr );
    d.offset = 0;
    d.jointCount = UINT32_MAX;
    CHECK( d.GetJointPtr( 0 ) == nullptr );
    CHECK( JointCommandBufferDescriptor_t::CalcBufferSize( 0 ) == 0 );
    const std::string longName( 64, 'x' );
    CHECK( targets[0].name.Assign( longName.c_str() ) == QC::QC_STATUS_NOMEM );
    CHECK( std::string( targets[0].name.CStr() ) == "elbow" );
    std::cout << "JointCommand layout, bounds, names and assignment: PASS\n";
}
