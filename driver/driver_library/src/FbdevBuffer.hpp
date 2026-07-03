//
// Copyright © 2018-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//
// fbdev transport backend for the Ethos-N buffer. Selected at build time with
// TARGET_KMOD + ETHOSN_TRANSPORT_FBDEV.
//
// Mirrors AlsaBuffer.hpp: fbdev has no standard userspace dma-buf export, so
// this uses the COPY path for both SMMU and carveout. Data is staged through a
// framebuffer node's mmap (input /dev/fbN, output /dev/fbM) and copied into a
// native ethosn_buffer (CREATE_BUFFER); GetBufferHandle() returns that
// ethosn_buffer fd, which the RUN control forwards (same kernel scheduling
// path as V4L2/ALSA).
//
// The fb node fds themselves are owned by FbdevNetwork; a buffer only needs the
// allocator fd (for CREATE_BUFFER) and knows its direction.

#pragma once

#include "../include/ethosn_driver_library/Buffer.hpp"
#include "../include/ethosn_driver_library/Network.hpp"
#include "Utils.hpp"

#include <uapi/ethosn.h>

#include <algorithm>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/mman.h>
#if defined(__unix__)
#include <unistd.h>
#endif

namespace ethosn
{
namespace driver_library
{

enum class FbdevRole
{
    Input,  // written to the input fb, fed to the NPU
    Output, // result read back from the output fb
};

class Buffer::BufferImpl
{
public:
    BufferImpl(uint32_t size, int allocatorFd)
        : BufferImpl(size, allocatorFd, FbdevRole::Input)
    {}

    BufferImpl(uint32_t size, int allocatorFd, FbdevRole role)
        : m_MappedData(nullptr)
        , m_Size(size)
        , m_AllocatorFd(allocatorFd)
        , m_Role(role)
    {
        CreateNativeBuffer();
    }

    BufferImpl(const uint8_t* src, uint32_t size, int allocatorFd)
        : BufferImpl(size, allocatorFd, FbdevRole::Input)
    {
        uint8_t* data = Map();
        std::copy_n(src, size, data);
        Unmap();
    }

    ~BufferImpl()
    {
        try
        {
            Unmap();
        }
        catch (...)
        {
            assert(false);
        }
        if (m_EthosnBufferFd >= 0)
        {
            close(m_EthosnBufferFd);
        }
    }

    uint32_t GetSize()
    {
        return m_Size;
    }

    const int& GetBufferHandle() const
    {
        return m_EthosnBufferFd;
    }

    FbdevRole GetRole() const
    {
        return m_Role;
    }

    uint8_t* Map()
    {
        if (m_MappedData)
        {
            return m_MappedData;
        }
        m_MappedData = reinterpret_cast<uint8_t*>(
            mmap(nullptr, m_Size, PROT_WRITE | PROT_READ, MAP_SHARED, m_EthosnBufferFd, 0));
        if (m_MappedData == MAP_FAILED)
        {
            m_MappedData = nullptr;
            throw std::runtime_error(std::string("Failed to map ethosn buffer: ") + strerror(errno));
        }
        int ret = ioctl(m_EthosnBufferFd, ETHOSN_IOCTL_SYNC_FOR_CPU);
        if (ret < 0)
        {
            throw std::runtime_error(std::string("Failed to sync for cpu: ") + strerror(errno));
        }
        return m_MappedData;
    }

    void Unmap()
    {
        if (!m_MappedData)
        {
            return;
        }
        int ret = ioctl(m_EthosnBufferFd, ETHOSN_IOCTL_SYNC_FOR_DEVICE);
        if (ret < 0)
        {
            throw std::runtime_error(std::string("Failed to sync for device: ") + strerror(errno));
        }
        munmap(m_MappedData, m_Size);
        m_MappedData = nullptr;
    }

private:
    void CreateNativeBuffer()
    {
        const ethosn_buffer_req bufReq = { m_Size, MB_RDWR };
        int fd = ioctl(m_AllocatorFd, ETHOSN_IOCTL_CREATE_BUFFER, &bufReq);
        if (fd < 0)
        {
            throw std::runtime_error(std::string("fbdev backend: CREATE_BUFFER failed: ") + strerror(errno));
        }
        m_EthosnBufferFd = fd;
    }

    uint8_t* m_MappedData;
    uint32_t m_Size;
    int m_AllocatorFd;
    FbdevRole m_Role;
    int m_EthosnBufferFd = -1;
};

}    // namespace driver_library
}    // namespace ethosn
