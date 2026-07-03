//
// Copyright © 2018-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//
// fbdev transport network backend. See FbdevNetwork.hpp.
//

#include "FbdevNetwork.hpp"
#include "FbdevBuffer.hpp"

#include <ethosn_fbdev_uapi.h>

#include <linux/fb.h>

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <vector>

#include <errno.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace ethosn
{
namespace driver_library
{

FbdevNetworkImpl::FbdevNetworkImpl(const char* compiledNetworkData,
                                   size_t compiledNetworkSize,
                                   int allocatorFd,
                                   const IntermediateBufferReq& desc)
    : KmodNetworkImpl(compiledNetworkData, compiledNetworkSize, allocatorFd, desc)
{
    OpenFbNodes();
}

FbdevNetworkImpl::~FbdevNetworkImpl()
{
    CloseFbNodes();
}

void FbdevNetworkImpl::OpenFbNodes()
{
    m_InputFbFd = open(m_InputFbPath.c_str(), O_RDWR);
    if (m_InputFbFd < 0)
    {
        throw std::runtime_error(std::string("fbdev: cannot open input fb '") +
                                 m_InputFbPath + "': " + strerror(errno));
    }
    m_OutputFbFd = open(m_OutputFbPath.c_str(), O_RDWR);
    if (m_OutputFbFd < 0)
    {
        int e = errno;
        close(m_InputFbFd);
        m_InputFbFd = -1;
        throw std::runtime_error(std::string("fbdev: cannot open output fb '") +
                                 m_OutputFbPath + "': " + strerror(e));
    }

    // Map each fb using its reported size.
    struct fb_fix_screeninfo fix;
    if (ioctl(m_InputFbFd, FBIOGET_FSCREENINFO, &fix) == 0)
    {
        m_InputMapSize = fix.smem_len;
        m_InputMap = mmap(nullptr, m_InputMapSize, PROT_READ | PROT_WRITE,
                          MAP_SHARED, m_InputFbFd, 0);
        if (m_InputMap == MAP_FAILED)
            m_InputMap = nullptr;
    }
    if (ioctl(m_OutputFbFd, FBIOGET_FSCREENINFO, &fix) == 0)
    {
        m_OutputMapSize = fix.smem_len;
        m_OutputMap = mmap(nullptr, m_OutputMapSize, PROT_READ | PROT_WRITE,
                           MAP_SHARED, m_OutputFbFd, 0);
        if (m_OutputMap == MAP_FAILED)
            m_OutputMap = nullptr;
    }
}

void FbdevNetworkImpl::CloseFbNodes()
{
    if (m_InputMap)
    {
        munmap(m_InputMap, m_InputMapSize);
        m_InputMap = nullptr;
    }
    if (m_OutputMap)
    {
        munmap(m_OutputMap, m_OutputMapSize);
        m_OutputMap = nullptr;
    }
    if (m_OutputFbFd >= 0)
    {
        close(m_OutputFbFd);
        m_OutputFbFd = -1;
    }
    if (m_InputFbFd >= 0)
    {
        close(m_InputFbFd);
        m_InputFbFd = -1;
    }
}

Inference* FbdevNetworkImpl::ScheduleInference(Buffer* const inputBuffers[],
                                               uint32_t numInputBuffers,
                                               Buffer* const outputBuffers[],
                                               uint32_t numOutputBuffers)
{
    // 1) Write each input tensor into the input fb, then SYNC to push it into
    //    that buffer's ethosn_buffer. We copy input buffer contents (already
    //    provided by the caller via Buffer::Map) through the fb node so the
    //    kernel-side bridge runs.
    //
    // ETHOSN_TODO: for multiple inputs, the fb carries them in sequence /
    // regions; layout is model-specific. Here we push each in turn.
    for (uint32_t i = 0; i < numInputBuffers; ++i)
    {
        Buffer* b = inputBuffers[i];
        uint32_t bytes = b->GetSize();

        if (m_InputMap && m_InputMapSize >= bytes)
        {
            uint8_t* src = b->Map();
            std::memcpy(m_InputMap, src, bytes);
            b->Unmap();
        }
        // Push the fb contents into the kernel's input ethosn_buffer.
        if (ioctl(m_InputFbFd, ETHOSN_FBIO_SYNC) < 0)
        {
            throw std::runtime_error(std::string("fbdev: FBIO_SYNC failed: ") +
                                     strerror(errno));
        }
    }

    // 2) Reuse the base RUN control path (shared kernel scheduling). Forwards
    //    each buffer's ethosn_buffer fd.
    Inference* inf = KmodNetworkImpl::ScheduleInference(inputBuffers,
                                                        numInputBuffers,
                                                        outputBuffers,
                                                        numOutputBuffers);

    // 3) Wait for the result on the output fb, then read it back into each
    //    output buffer.
    //
    // ETHOSN_TODO: FBIO_WAIT currently releases on the next completion; for
    // multiple concurrent inferences it must be matched to this one (same open
    // point as the kernel side).
    if (ioctl(m_OutputFbFd, ETHOSN_FBIO_WAIT) < 0)
    {
        throw std::runtime_error(std::string("fbdev: FBIO_WAIT failed: ") +
                                 strerror(errno));
    }

    for (uint32_t i = 0; i < numOutputBuffers; ++i)
    {
        Buffer* b = outputBuffers[i];
        uint32_t bytes = b->GetSize();

        if (m_OutputMap && m_OutputMapSize >= bytes)
        {
            uint8_t* dst = b->Map();
            std::memcpy(dst, m_OutputMap, bytes);
            b->Unmap();
        }
    }

    return inf;
}

}    // namespace driver_library
}    // namespace ethosn
