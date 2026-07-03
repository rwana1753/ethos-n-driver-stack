//
// Copyright © 2018-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//
// ALSA transport backend for the Ethos-N buffer, mel-spectrogram tensors.
//
// Selected at build time with TARGET_KMOD + ETHOSN_TRANSPORT_ALSA. It mirrors
// KmodBuffer.hpp but obtains buffer memory from an ALSA PCM device (/dev/snd/*)
// instead of a V4L2 vb2 queue.
//
// Bridge to ethosn_buffer: unlike V4L2 (which has the standard VIDIOC_EXPBUF
// to export a vb2 buffer as a dma-buf), ALSA has no standard userspace ioctl
// to export a PCM ring buffer as a dma-buf. So this backend uses the COPY path
// for both SMMU and carveout: mel data received on the ALSA PCM is copied into
// a native ethosn_buffer (ETHOSN_IOCTL_CREATE_BUFFER); the resulting
// ethosn_buffer fd is what GetBufferHandle() returns and what the RUN control
// forwards. Zero-copy for ALSA would require kernel-ALSA dma-buf export
// support and is left as a future optimisation (ETHOSN_TODO).

#pragma once

#include "../include/ethosn_driver_library/Buffer.hpp"
#include "../include/ethosn_driver_library/Network.hpp"
#include "Utils.hpp"

#include <uapi/ethosn.h>

#include <alsa/asoundlib.h>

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

// Which ALSA stream a buffer belongs to.
enum class AlsaRole
{
    Input,  // playback: mel-spectrogram into the NPU
    Output, // capture:  result tensor out of the NPU
};

class Buffer::BufferImpl
{
public:
    // videoFd here is the shared allocator handle (the open device used for
    // CREATE_BUFFER / IMPORT). The ALSA PCM handle is managed by the network/
    // allocator layer; the mel/result bytes are staged through m_MappedData.
    BufferImpl(uint32_t size, int allocatorFd)
        : BufferImpl(size, allocatorFd, AlsaRole::Input)
    {}

    BufferImpl(uint32_t size, int allocatorFd, AlsaRole role)
        : m_MappedData(nullptr)
        , m_Size(size)
        , m_AllocatorFd(allocatorFd)
        , m_Role(role)
    {
        CreateNativeBuffer();
    }

    BufferImpl(const uint8_t* src, uint32_t size, int allocatorFd)
        : BufferImpl(size, allocatorFd, AlsaRole::Input)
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

    // Real ethosn_buffer fd (native CREATE_BUFFER). The RUN control forwards
    // this, same as the V4L2 backend.
    const int& GetBufferHandle() const
    {
        return m_EthosnBufferFd;
    }

    AlsaRole GetRole() const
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

    // Copy one mel period from an ALSA playback buffer into this ethosn buffer
    // (input path). Called by the ALSA network backend per period.
    void CopyFromAlsa(const uint8_t* pcm, uint32_t bytes)
    {
        uint8_t* dst = Map();
        std::copy_n(pcm, std::min(bytes, m_Size), dst);
        Unmap();
    }

    // Copy the result tensor from this ethosn buffer into an ALSA capture
    // buffer (output path).
    void CopyToAlsa(uint8_t* pcm, uint32_t bytes)
    {
        uint8_t* src = Map();
        std::copy_n(src, std::min(bytes, m_Size), pcm);
        Unmap();
    }

private:
    void CreateNativeBuffer()
    {
        // ALSA has no standard dma-buf export; use a native ethosn buffer and
        // copy. Works for both SMMU and carveout.
        const ethosn_buffer_req bufReq = { m_Size, MB_RDWR };
        int fd = ioctl(m_AllocatorFd, ETHOSN_IOCTL_CREATE_BUFFER, &bufReq);
        if (fd < 0)
        {
            throw std::runtime_error(std::string("ALSA backend: CREATE_BUFFER failed: ") + strerror(errno));
        }
        m_EthosnBufferFd = fd;
    }

    uint8_t* m_MappedData;
    uint32_t m_Size;
    int m_AllocatorFd;
    AlsaRole m_Role;
    int m_EthosnBufferFd = -1;
};

}    // namespace driver_library
}    // namespace ethosn
