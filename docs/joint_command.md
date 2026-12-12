# Joint position command

`QRB/Memory/Control/JointCommandBufferDescriptor.hpp` describes an application-owned,
contiguous array of `JointCommand_t { name, position }`. Positions use rad for revolute
joints and metres for prismatic joints. Names hold at most 63 bytes, excluding the NUL
terminator; check `QCString::Assign` rather than truncating names.

The descriptor's `mode` defaults to `UNSPECIFIED`. Producers must explicitly set
`JointCommandMode::POSITION`; consumers must reject every other value. This contract
does not define velocity/effort control, interpolation, limits, or execution acknowledgement.
The receiving controller defines the allowed joint set and any device-specific limits.
Consumers must reject empty/duplicate/unknown names and non-finite position values.

`timestampNs` is command creation time on `CLOCK_REALTIME`, not a simulation tick or
execution deadline. `frameId` identifies the joint configuration's reference frame.
Neither field implies that a transport/controller implements expiry or scheduling.

Allocate and map enough aligned storage for `offset + CalcBufferSize(jointCount)`;
construct records there before using them. Set `validSize` to the payload byte count.
`GetJointPtr` checks full-frame bounds and alignment. Copies and moves preserve the
buffer reference, not its ownership; they never allocate, free or deep-copy payloads.
As with JointState, the shared `QC_BUFFER_TYPE_CUSTOM_4` tag is not a type discriminator:
check the actual C++ descriptor type.

The matching protobuf is `qrb.contract.control.v1.JointCommand`. Its header corresponds
to `timestampNs`/`frameId`, mode has the same numeric values, and targets correspond to
the DMA records. It is an internal graph contract, **not QSIM's wire schema**. For example,
QSIM POSITION is enum value 0, while this contract uses 1, so adapters must explicitly
map enums instead of casting them. There is no QSIM/Fabric dependency in this repository.

## Build and validate

Use QCNode 2.0 headers **and sources**; BufferDescriptor has out-of-line definitions.

```sh
cmake -S tests -B build-test -DQCNODE_INCLUDE_DIR=/path/to/qcnode/include
cmake --build build-test -j4
ctest --test-dir build-test --output-on-failure
cmake -S . -B build-proto -DQRB_CONTRACTS_BUILD_PROTO=ON
cmake --build build-proto -j4
```

Tests exercise payload bounds/alignment, zero and oversized counts, non-owning typed
and base assignment, name overflow and the default mode. Protobuf generation uses the
repository's existing recursive schema discovery and installed protoc/libprotobuf.
