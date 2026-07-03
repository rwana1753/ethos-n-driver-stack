//
// Copyright © 2018-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//
// fbdev transport network backend. Selected with
// TARGET_KMOD + ETHOSN_TRANSPORT_FBDEV.
//
// Reuses the KmodNetworkImpl control path (LOAD_NETWORK / RUN — the kernel
// shares one scheduling path across V4L2/ALSA/fbdev). The fbdev-specific part
// is the data transport: the input tensor is written into the input fb node
// (/dev/fbN) + ETHOSN_FBIO_SYNC, and the result is read from the output fb node
// (/dev/fbM) after ETHOSN_FBIO_WAIT. Bytes are staged into each buffer's native
// ethosn_buffer by copy (see FbdevBuffer.hpp).
//

#pragma once

#include "KmodNetwork.hpp"

#include <string>

namespace ethosn
{
namespace driver_library
{

class FbdevNetworkImpl : public KmodNetworkImpl
{
public:
    FbdevNetworkImpl(const char* compiledNetworkData,
                     size_t compiledNetworkSize,
                     int allocatorFd,
                     const IntermediateBufferReq& desc);

    ~FbdevNetworkImpl() override;

    Inference* ScheduleInference(Buffer* const inputBuffers[],
                                 uint32_t numInputBuffers,
                                 Buffer* const outputBuffers[],
                                 uint32_t numOutputBuffers) override;

private:
    void OpenFbNodes();
    void CloseFbNodes();

    int m_InputFbFd  = -1;
    int m_OutputFbFd = -1;
    // ETHOSN_TODO: make node paths configurable / discovered. The two nodes are
    // registered by the kernel as ethosn-fb-in / ethosn-fb-out.
    std::string m_InputFbPath  = "/dev/fb0";
    std::string m_OutputFbPath = "/dev/fb1";
    void* m_InputMap  = nullptr;
    void* m_OutputMap = nullptr;
    size_t m_InputMapSize  = 0;
    size_t m_OutputMapSize = 0;
};

}    // namespace driver_library
}    // namespace ethosn
