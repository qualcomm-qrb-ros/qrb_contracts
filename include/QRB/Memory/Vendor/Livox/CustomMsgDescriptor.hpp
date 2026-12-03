// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_VENDOR_LIVOX_CUSTOM_MSG_DESCRIPTOR_HPP
#define QRB_VENDOR_LIVOX_CUSTOM_MSG_DESCRIPTOR_HPP

#include "QC/Infras/Memory/BufferDescriptor.hpp"
#include "QRB/Memory/Vendor/Livox/LivoxTypes.hpp"

#include <cstddef>
#include <cstdint>
#include <utility>

namespace QRB
{
namespace Memory
{
namespace Vendor
{
namespace Livox
{

/**
 * @addtogroup RoboticsMemory Robotics Memory Descriptors
 * @{
 */

/**
 * @struct CustomMsgDescriptor_t
 * @brief Descriptor for one Livox point cloud frame, mirroring livox_ros_driver2/CustomMsg.
 *
 * The metadata of CustomMsg is in the descriptor, the points in the buffer, one
 * @c CustomPoint_t per point:
 * @code
 *   pBuf → [ CustomPoint_t[0] | CustomPoint_t[1] | ... | CustomPoint_t[pointNum-1] ]
 * @endcode
 *
 * Inherited Members from QC::Memory::BufferDescriptor_t: see @c PoseArrayDescriptor_t. The type
 * tag is @c QC_BUFFER_TYPE_CUSTOM_4, shared with the other descriptors without a tag of their
 * own, tell them apart by C++ type. @c validSize is @c pointNum * sizeof( CustomPoint_t ).
 *
 * New Members:
 * @param timestampNs  Acquisition timestamp in nanoseconds, normally CLOCK_REALTIME or a sensor
 *                     clock synchronised to it (PTP/gPTP), matching ROS 2 std_msgs/Header.stamp.
 * @param frameId      Coordinate frame of the points, matching ROS 2 std_msgs/Header.frame_id.
 *                     A @c FrameId_t, a fixed-capacity string of at most QRB_FRAME_ID_MAX_LEN
 *                     characters.
 * @param timebase     Time of the first point in nanoseconds, on the clock of @c timestampNs;
 *                     CustomPoint_t::offsetTime counts from it.
 * @param pointNum     Number of valid points in the buffer.
 * @param lidarId      LiDAR index, 0..255.
 * @param rsvd         Reserved, as CustomMsg::rsvd.
 *
 * @note The descriptor has no dynamic length member (no std::string / std::vector), so copying it
 * never allocates, as required for buffer descriptors.
 */
typedef struct CustomMsgDescriptor : public QC::Memory::BufferDescriptor_t
{
public:
    CustomMsgDescriptor()
        : QC::Memory::BufferDescriptor_t(),
          timestampNs( 0 ),
          timebase( 0 ),
          pointNum( 0 ),
          lidarId( 0 ),
          rsvd{ 0, 0, 0 }
    {
        type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    }

    ~CustomMsgDescriptor() override = default;

    CustomMsgDescriptor( const CustomMsgDescriptor &other ) = default;
    CustomMsgDescriptor( CustomMsgDescriptor &&other ) = default;

    // Inherit the other assignment overloads of the base class, as qcnode descriptors do.
    using QC::Memory::BufferDescriptor_t::operator=;

    /**
     * @brief Copy-assign from a base @c BufferDescriptor_t.
     *
     * Copies all base-class fields; the CustomMsg fields are left unchanged so the caller can set
     * them afterwards.
     */
    CustomMsgDescriptor &operator=( const QC::Memory::BufferDescriptor_t &other ) noexcept override;

    /** @brief Copy-assign from another @c CustomMsgDescriptor_t. */
    CustomMsgDescriptor &operator=( const CustomMsgDescriptor &other ) noexcept;

    /** @brief Move-assign from another @c CustomMsgDescriptor_t. */
    CustomMsgDescriptor &operator=( CustomMsgDescriptor &&other ) noexcept;

    /** @brief Copy-assign from the root @c QCBufferDescriptorBase_t. */
    CustomMsgDescriptor &operator=( const QC::Memory::QCBufferDescriptorBase_t &other ) noexcept override;

    // -------------------------------------------------------------------------
    // Accessors
    // -------------------------------------------------------------------------

    /**
     * @brief Returns a pointer to the @p index -th point in the buffer.
     *
     * The pointer is only as aligned as @c pBuf + @c offset is; a buffer whose offset is not a
     * multiple of @c alignof( CustomPoint_t ) must be read and written with @c memcpy.
     *
     * @param index  Zero-based point index.
     * @return Pointer to the requested @c CustomPoint_t, or @c nullptr if @c pBuf is @c nullptr
     *         or @p index is not smaller than @c pointNum.
     */
    CustomPoint_t *GetPointPtr( uint32_t index ) const
    {
        CustomPoint_t *pPoint = nullptr;
        if ( ( pBuf != nullptr ) && ( index < pointNum ) )
        {
            pPoint = reinterpret_cast<CustomPoint_t *>( GetDataPtr() ) + index;
        }
        return pPoint;
    }

    /**
     * @brief Returns the minimum buffer size required to hold @p count points.
     *
     * @param count  Number of points to accommodate.
     * @return Required buffer size in bytes.
     */
    static size_t CalcBufferSize( uint32_t count )
    {
        return static_cast<size_t>( count ) * sizeof( CustomPoint_t );
    }

    // -------------------------------------------------------------------------
    // Data members
    // -------------------------------------------------------------------------

    uint64_t  timestampNs; /**< Acquisition timestamp (ns, see above). */
    FrameId_t frameId;     /**< Coordinate frame identifier. */
    uint64_t  timebase;    /**< Time of the first point (ns). */
    uint32_t  pointNum;    /**< Number of valid points in the buffer. */
    uint8_t   lidarId;     /**< LiDAR index. */
    uint8_t   rsvd[3];     /**< Reserved. */

} CustomMsgDescriptor_t;

inline CustomMsgDescriptor &CustomMsgDescriptor::operator=( const QC::Memory::BufferDescriptor_t &other ) noexcept
{
    QC::Memory::BufferDescriptor_t::operator=( other );
    this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    return *this;
}

inline CustomMsgDescriptor &CustomMsgDescriptor::operator=( const CustomMsgDescriptor &other ) noexcept
{
    if ( this != &other )
    {
        QC::Memory::BufferDescriptor_t::operator=( other );
        this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
        this->timestampNs = other.timestampNs;
        this->frameId = other.frameId;
        this->timebase = other.timebase;
        this->pointNum = other.pointNum;
        this->lidarId = other.lidarId;
        for ( size_t i = 0; i < sizeof( rsvd ); i++ )
        {
            this->rsvd[i] = other.rsvd[i];
        }
    }
    return *this;
}

inline CustomMsgDescriptor &CustomMsgDescriptor::operator=( CustomMsgDescriptor &&other ) noexcept
{
    // No heap buffer to steal: moving is a copy of the fixed-size members.
    if ( this != &other )
    {
        QC::Memory::BufferDescriptor_t::operator=( std::move( other ) );
        this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
        this->timestampNs = other.timestampNs;
        this->frameId = other.frameId;
        this->timebase = other.timebase;
        this->pointNum = other.pointNum;
        this->lidarId = other.lidarId;
        for ( size_t i = 0; i < sizeof( rsvd ); i++ )
        {
            this->rsvd[i] = other.rsvd[i];
        }
    }
    return *this;
}

inline CustomMsgDescriptor &CustomMsgDescriptor::operator=( const QC::Memory::QCBufferDescriptorBase_t &other ) noexcept
{
    if ( this != &other )
    {
        const CustomMsgDescriptor_t *pDesc = dynamic_cast<const CustomMsgDescriptor_t *>( &other );
        const QC::Memory::BufferDescriptor_t *pBufDesc =
                dynamic_cast<const QC::Memory::BufferDescriptor_t *>( &other );
        if ( nullptr != pDesc )
        {
            CustomMsgDescriptor::operator=( *pDesc );
        }
        else if ( nullptr != pBufDesc )
        {
            CustomMsgDescriptor::operator=( *pBufDesc );
        }
        else
        {
            QC::Memory::BufferDescriptor_t::operator=( other );
        }
    }
    return *this;
}

/** @} */ // end of RoboticsMemory

} // namespace Livox
} // namespace Vendor
} // namespace Memory
} // namespace QRB

#endif // QRB_VENDOR_LIVOX_CUSTOM_MSG_DESCRIPTOR_HPP
