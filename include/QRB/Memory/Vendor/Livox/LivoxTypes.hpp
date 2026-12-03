// Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_VENDOR_LIVOX_LIVOX_TYPES_HPP
#define QRB_VENDOR_LIVOX_LIVOX_TYPES_HPP

#include "QRB/Memory/Common/Types.hpp"

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace QRB {
namespace Memory {
namespace Vendor {
namespace Livox {

/**
 * @defgroup LivoxTypes Livox Types
 * @brief Value types shared by the Livox LiDAR descriptors.
 * Definitions mirror the ROS 2 package livox_ros_driver2 of
 * https://github.com/Livox-SDK/livox_ros_driver2.
 * @{
 */

/**
 * @struct CustomPoint_t
 * @brief One point of a Livox CustomMsg, matching livox_ros_driver2/CustomPoint.
 *
 * The layout is the in-memory layout of livox_ros_driver2::msg::CustomPoint (20 bytes, one pad
 * byte at the end), so an array of points can be copied into CustomMsg::points as it is.
 *
 * @param offsetTime    Time of the point in nanoseconds after CustomMsgDescriptor_t::timebase.
 * @param x             X coordinate in metres.
 * @param y             Y coordinate in metres.
 * @param z             Z coordinate in metres.
 * @param reflectivity  Reflectivity, 0..255.
 * @param tag           Livox point tag.
 * @param line          Laser line number.
 */
typedef struct CustomPoint
{
    uint32_t offsetTime;   /**< ns after timebase. */
    float    x;            /**< m. */
    float    y;            /**< m. */
    float    z;            /**< m. */
    uint8_t  reflectivity; /**< 0..255. */
    uint8_t  tag;          /**< Livox point tag. */
    uint8_t  line;         /**< Laser line number. */
    uint8_t  pad;          /**< Padding, as in livox_ros_driver2::msg::CustomPoint. */
} CustomPoint_t;

static_assert( std::is_trivially_copyable<CustomPoint_t>::value,
               "CustomPoint_t must be trivially copyable" );
static_assert( sizeof( CustomPoint_t ) == 20U, "CustomPoint_t must be 20 bytes" );
static_assert( offsetof( CustomPoint_t, x ) == 4U, "CustomPoint_t::x must be at byte 4" );
static_assert( offsetof( CustomPoint_t, reflectivity ) == 16U,
               "CustomPoint_t::reflectivity must be at byte 16" );

/** @} */ // end of LivoxTypes

} // namespace Livox
} // namespace Vendor
} // namespace Memory
} // namespace QRB

#endif // QRB_VENDOR_LIVOX_LIVOX_TYPES_HPP
