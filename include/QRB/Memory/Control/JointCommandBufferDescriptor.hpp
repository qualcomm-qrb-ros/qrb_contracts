// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_JOINT_COMMAND_BUFFER_DESCRIPTOR_HPP
#define QRB_JOINT_COMMAND_BUFFER_DESCRIPTOR_HPP

#include "QC/Infras/Memory/BufferDescriptor.hpp"
#include "QRB/Memory/Common/Types.hpp"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace QRB
{
namespace Memory
{

/**
 * @addtogroup RoboticsMemory Robotics Memory Descriptors
 * @{
 */

/** @brief Maximum number of characters in a joint name, excluding the terminating null. */
static const std::size_t QRB_JOINT_COMMAND_NAME_MAX_LEN = 63U;

/**
 * @struct JointCommand_t
 * @brief Fixed-size position target of one joint, stored in the DMA payload.
 *
 * A target position in rad (revolute) or m (prismatic); velocity and effort are not commanded.
 * Producers must construct the records in suitably aligned storage before using them.
 * Joint names longer than QRB_JOINT_COMMAND_NAME_MAX_LEN are not truncated: check the status
 * returned by QCString::Assign.
 *
 * @param name      Joint identifier (e.g. "left_elbow_joint").
 * @param position  Position in rad for revolute joints, or m for prismatic joints.
 */
typedef struct alignas( 8 ) JointCommand
{
    QC::QCString<QRB_JOINT_COMMAND_NAME_MAX_LEN> name;
    double position{ 0.0 };
} JointCommand_t;

static_assert( std::is_trivially_copyable<JointCommand_t>::value,
               "JointCommand_t must be trivially copyable for DMA buffer storage" );
static_assert( std::is_standard_layout<JointCommand_t>::value,
               "JointCommand_t must be standard layout for DMA buffer storage" );

/** Only POSITION is defined. Reject UNSPECIFIED and unknown values before sending. */
enum class JointCommandMode : uint32_t
{
    UNSPECIFIED = 0,
    POSITION = 1
};

/**
 * @struct JointCommandBufferDescriptor_t
 * @brief Descriptor for one frame of joint commands in a contiguous DMA payload.
 *
 * Buffer layout:
 * @code
 *   pBuf + offset -> [ JointCommand_t[0] | ... | JointCommand_t[jointCount-1] ]
 * @endcode
 *
 * The inherited size is the allocation size, offset is the payload byte offset,
 * and validSize is the valid payload length. Producers must set validSize to
 * CalcBufferSize(jointCount), and align pBuf + offset to alignof(JointCommand_t).
 * Copying or moving a descriptor does not deep-copy or take ownership of its payload.
 *
 * QC_BUFFER_TYPE_CUSTOM_4 is shared with other descriptors without a dedicated tag,
 * as in TFMessageDescriptor_t; the tag alone does not identify the C++ payload type.
 *
 * @param timestampNs  Command creation time in nanoseconds (CLOCK_REALTIME),
 *                     matching ROS 2 std_msgs/Header.stamp.
 * @param frameId      Reference frame, matching ROS Header.frame_id.
 * @param jointCount   Number of valid JointCommand_t records.
 */
typedef struct JointCommandBufferDescriptor : public QC::Memory::BufferDescriptor_t
{
public:
    JointCommandBufferDescriptor()
        : QC::Memory::BufferDescriptor_t(),
          timestampNs( 0 ),
          jointCount( 0 ),
          mode( JointCommandMode::UNSPECIFIED )
    {
        type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    }

    ~JointCommandBufferDescriptor() override = default;

    JointCommandBufferDescriptor( const JointCommandBufferDescriptor &other ) = default;
    JointCommandBufferDescriptor( JointCommandBufferDescriptor &&other ) = default;

    // Preserve the other assignment overloads of the base class.
    using QC::Memory::BufferDescriptor_t::operator=;

    /** @brief Copies base fields, preserving joint metadata for the caller to update. */
    JointCommandBufferDescriptor &
    operator=( const QC::Memory::BufferDescriptor_t &other ) noexcept override;

    /** @brief Non-owning base move: copies base fields and preserves joint metadata. */
    JointCommandBufferDescriptor &operator=( QC::Memory::BufferDescriptor_t &&other ) noexcept;

    /** @brief Copies the buffer reference and all joint metadata, not the payload. */
    JointCommandBufferDescriptor &operator=( const JointCommandBufferDescriptor &other ) noexcept;

    /** @brief Moves the buffer reference and fixed-size joint metadata, not the payload. */
    JointCommandBufferDescriptor &operator=( JointCommandBufferDescriptor &&other ) noexcept;

    /** @brief Dispatches to the assignment overload matching the source descriptor type. */
    JointCommandBufferDescriptor &
    operator=( const QC::Memory::QCBufferDescriptorBase_t &other ) noexcept override;

    /** @brief Non-owning root move with the same type dispatch as root copy assignment. */
    JointCommandBufferDescriptor &
    operator=( QC::Memory::QCBufferDescriptorBase_t &&other ) noexcept;

    /**
     * @brief Returns the indexed joint, or nullptr for an invalid index or payload.
     * @note Checks the complete frame length, allocation bounds, and data alignment.
     *       Buffer mapping and object lifetime remain the caller's responsibility.
     */
    JointCommand_t *GetJointPtr( uint32_t index )
    {
        return const_cast<JointCommand_t *>(
                static_cast<const JointCommandBufferDescriptor &>( *this ).GetJointPtr( index ) );
    }

    /** @brief Read-only access with the same validation as the non-const overload. */
    const JointCommand_t *GetJointPtr( uint32_t index ) const
    {
        if ( index >= jointCount || pBuf == nullptr || offset > size )
        {
            return nullptr;
        }

        const size_t required = CalcBufferSize( jointCount );
        const size_t available = size - offset;
        if ( required == 0 || validSize > available || required > validSize ||
             GetDataSize() < required )
        {
            return nullptr;
        }

        const void *data = GetDataPtr();
        if ( data == nullptr ||
             reinterpret_cast<std::uintptr_t>( data ) % alignof( JointCommand_t ) != 0 )
        {
            return nullptr;
        }
        return static_cast<const JointCommand_t *>( data ) + index;
    }

    /** @brief Payload bytes required for count joints; 0 for zero count or overflow. */
    static size_t CalcBufferSize( uint32_t count )
    {
        const size_t elementCount = static_cast<size_t>( count );
        if ( elementCount > std::numeric_limits<size_t>::max() / sizeof( JointCommand_t ) )
        {
            return 0;
        }
        return elementCount * sizeof( JointCommand_t );
    }

    uint64_t timestampNs;  /**< Command creation timestamp (ns, CLOCK_REALTIME). */
    FrameId_t frameId;     /**< Fixed-capacity reference frame identifier. */
    uint32_t jointCount;   /**< Number of valid joints in the DMA payload. */
    JointCommandMode mode; /**< Explicit mode; only POSITION is supported. */

} JointCommandBufferDescriptor_t;

inline JointCommandBufferDescriptor &
JointCommandBufferDescriptor::operator=( const QC::Memory::BufferDescriptor_t &other ) noexcept
{
    QC::Memory::BufferDescriptor_t::operator=( other );
    // Some QCNode versions omit alignment from base copy assignment.
    this->alignment = other.alignment;
    this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
    return *this;
}

inline JointCommandBufferDescriptor &
JointCommandBufferDescriptor::operator=( QC::Memory::BufferDescriptor_t &&other ) noexcept
{
    return operator=( static_cast<const QC::Memory::BufferDescriptor_t &>( other ) );
}

inline JointCommandBufferDescriptor &
JointCommandBufferDescriptor::operator=( const JointCommandBufferDescriptor &other ) noexcept
{
    if ( this != &other )
    {
        JointCommandBufferDescriptor::operator=(
                static_cast<const QC::Memory::BufferDescriptor_t &>( other ) );
        this->timestampNs = other.timestampNs;
        this->frameId = other.frameId;
        this->jointCount = other.jointCount;
        this->mode = other.mode;
    }
    return *this;
}

inline JointCommandBufferDescriptor &
JointCommandBufferDescriptor::operator=( JointCommandBufferDescriptor &&other ) noexcept
{
    // All members are non-owning or fixed-size, so move assignment is a copy.
    return operator=( static_cast<const JointCommandBufferDescriptor &>( other ) );
}

inline JointCommandBufferDescriptor &JointCommandBufferDescriptor::operator=(
        const QC::Memory::QCBufferDescriptorBase_t &other ) noexcept
{
    if ( this != &other )
    {
        const JointCommandBufferDescriptor_t *jointDesc =
                dynamic_cast<const JointCommandBufferDescriptor_t *>( &other );
        const QC::Memory::BufferDescriptor_t *bufferDesc =
                dynamic_cast<const QC::Memory::BufferDescriptor_t *>( &other );
        if ( jointDesc != nullptr )
        {
            JointCommandBufferDescriptor::operator=( *jointDesc );
        }
        else if ( bufferDesc != nullptr )
        {
            JointCommandBufferDescriptor::operator=( *bufferDesc );
        }
        else
        {
            QC::Memory::BufferDescriptor_t::operator=( other );
            this->alignment = other.alignment;
            this->type = QC::QC_BUFFER_TYPE_CUSTOM_4;
        }
    }
    return *this;
}

inline JointCommandBufferDescriptor &
JointCommandBufferDescriptor::operator=( QC::Memory::QCBufferDescriptorBase_t &&other ) noexcept
{
    return operator=( static_cast<const QC::Memory::QCBufferDescriptorBase_t &>( other ) );
}

/** @} */   // end of RoboticsMemory

}   // namespace Memory
}   // namespace QRB

#endif   // QRB_JOINT_COMMAND_BUFFER_DESCRIPTOR_HPP
