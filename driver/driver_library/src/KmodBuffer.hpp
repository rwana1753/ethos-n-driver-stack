//
// Copyright © 2018-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//
// V4L2 variant of the Ethos-N buffer backend.
//
// Converted from the fd-per-buffer ioctl model (ETHOSN_IOCTL_CREATE_BUFFER)
// to the V4L2 vb2 model, following the ENLIGHT NPU V4L2 port's buffer_alloc
// pattern: S_FMT (per buffer type) -> REQBUFS -> QUERYBUF -> mmap.
//
// Ethos-N multiplexes variable inputs/outputs within a queue by buffer index
// (method 1). A buffer therefore is identified by (queue type, vb2 index)
// rather than a standalone fd.
//
// ETHOSN_TODO (fd-contract break): the upstream code (KmodNetwork
// ScheduleInference) historically collected each buffer's fd via
// GetBufferHandle() and passed them as input_fds[]/output_fds[]. Under V4L2
// there is no per-buffer fd; GetBufferHandle() now returns the vb2 index and
// GetQueueType() the queue. ScheduleInference must be updated to pass indices
// (it is, in this port), and any other caller relying on a real fd must be
// revisited.

#pragma once

#include "../include/ethosn_driver_library/Buffer.hpp"
#include "../include/ethosn_driver_library/Network.hpp"
#include "Utils.hpp"

#include <uapi/ethosn.h>

#include <linux/videodev2.h>

#include <algorithm>
#include <cstring>
#include <errno.h>
#include <fcntl.h>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <sys/ioctl.h>
#include <sys/mman.h>
#if defined(__unix__)
#include <unistd.h>
#endif

#ifndef V4L2_META_FMT_META
#define V4L2_META_FMT_META v4l2_fourcc('M', 'E', 'T', 'A')
#endif

namespace ethosn
{
namespace driver_library
{

// Ethos-N buffer roles mapped onto V4L2 queue types (see kernel ethosn_v4l2).
enum class EthosnV4l2Role
{
    Input,       // V4L2_BUF_TYPE_META_OUTPUT   (userspace writes)
    OutputImage, // V4L2_BUF_TYPE_VIDEO_CAPTURE (RGB output slot 0)
    OutputMeta,  // V4L2_BUF_TYPE_META_CAPTURE  (output slots 1..)
};

class Buffer::BufferImpl
{
public:
    // The video device fd (shared /dev/videoN), the negotiated size, the role,
    // and the vb2 index assigned by REQBUFS/QUERYBUF.
    BufferImpl(uint32_t size, int videoFd)
        : BufferImpl(size, videoFd, EthosnV4l2Role::Input, 0)
    {}

    BufferImpl(uint32_t size, int videoFd, EthosnV4l2Role role, uint32_t index)
        : m_MappedData(nullptr)
        , m_Size(size)
        , m_VideoFd(videoFd)
        , m_Role(role)
        , m_Index(index)
    {
        NegotiateFormat();
        RequestAndQueryBuffer();
    }

    BufferImpl(const uint8_t* src, uint32_t size, int videoFd)
        : BufferImpl(size, videoFd)
    {
        uint8_t* data = Map();
        std::copy_n(src, size, data);
        Unmap();
    }

    // Import path: not expressible in the plain V4L2 MMAP model.
    // ETHOSN_TODO: map ETHOSN_IOCTL_IMPORT_BUFFER onto VB2_DMABUF import
    // (V4L2_MEMORY_DMABUF) if buffer import is required.
    BufferImpl(int /*fd*/, uint32_t /*size*/, int /*videoFd*/)
    {
        throw std::runtime_error("V4L2 buffer import not implemented (ETHOSN_TODO)");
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
        // The video fd is shared and owned elsewhere; do not close here.
    }

    uint32_t GetSize()
    {
        return m_Size;
    }

    // NOTE: under V4L2 this returns the vb2 buffer index, NOT a file
    // descriptor. See the fd-contract note at the top of this file.
    const int& GetBufferHandle() const
    {
        return m_IndexAsHandle;
    }

    EthosnV4l2Role GetRole() const
    {
        return m_Role;
    }

    enum v4l2_buf_type GetQueueType() const
    {
        switch (m_Role)
        {
        case EthosnV4l2Role::Input:
            return V4L2_BUF_TYPE_META_OUTPUT;
        case EthosnV4l2Role::OutputImage:
            return V4L2_BUF_TYPE_VIDEO_CAPTURE;
        case EthosnV4l2Role::OutputMeta:
        default:
            return V4L2_BUF_TYPE_META_CAPTURE;
        }
    }

    uint8_t* Map()
    {
        if (m_MappedData)
        {
            return m_MappedData;
        }

        m_MappedData = reinterpret_cast<uint8_t*>(
            mmap(nullptr, m_Size, PROT_WRITE | PROT_READ, MAP_SHARED, m_VideoFd, m_MmapOffset));
        if (m_MappedData == MAP_FAILED)
        {
            m_MappedData = nullptr;
            throw std::runtime_error(std::string("Failed to map memory: ") + strerror(errno));
        }
        // V4L2 vb2 dma-contig handles CPU/device coherency around
        // QBUF/DQBUF; there is no separate SYNC_FOR_CPU ioctl.
        return m_MappedData;
    }

    void Unmap()
    {
        if (!m_MappedData)
        {
            return;
        }
        munmap(m_MappedData, m_Size);
        m_MappedData = nullptr;
    }

private:
    void NegotiateFormat()
    {
        struct v4l2_format fmt;
        memset(&fmt, 0, sizeof(fmt));
        fmt.type = GetQueueType();

        if (m_Role == EthosnV4l2Role::OutputImage)
        {
            // RGB image output (text-to-image and other image models).
            fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_RGB24;
            fmt.fmt.pix.sizeimage   = m_Size;
            // Width/height are model-defined; callers may S_FMT explicitly.
            // Provide a square default consistent with the kernel side.
            fmt.fmt.pix.width        = 512;
            fmt.fmt.pix.height       = 512;
            fmt.fmt.pix.bytesperline = 512 * 3;
            fmt.fmt.pix.field        = V4L2_FIELD_NONE;
            fmt.fmt.pix.colorspace   = V4L2_COLORSPACE_SRGB;
        }
        else
        {
            fmt.fmt.meta.dataformat = V4L2_META_FMT_META;
            fmt.fmt.meta.buffersize = m_Size;
        }

        if (ioctl(m_VideoFd, VIDIOC_S_FMT, &fmt) < 0)
        {
            throw std::runtime_error(std::string("VIDIOC_S_FMT failed: ") + strerror(errno));
        }
    }

    void RequestAndQueryBuffer()
    {
        struct v4l2_requestbuffers req;
        memset(&req, 0, sizeof(req));
        req.type   = GetQueueType();
        req.memory = V4L2_MEMORY_MMAP;
        // Allocate enough buffers to cover this index (indices are how
        // Ethos-N's variable inputs/outputs are multiplexed in one queue).
        req.count = m_Index + 1;

        if (ioctl(m_VideoFd, VIDIOC_REQBUFS, &req) < 0)
        {
            throw std::runtime_error(std::string("VIDIOC_REQBUFS failed: ") + strerror(errno));
        }

        struct v4l2_buffer qb;
        memset(&qb, 0, sizeof(qb));
        qb.type   = GetQueueType();
        qb.memory = V4L2_MEMORY_MMAP;
        qb.index  = m_Index;

        if (ioctl(m_VideoFd, VIDIOC_QUERYBUF, &qb) < 0)
        {
            throw std::runtime_error(std::string("VIDIOC_QUERYBUF failed: ") + strerror(errno));
        }

        m_MmapOffset   = qb.m.offset;
        m_IndexAsHandle = static_cast<int>(m_Index);
    }

    uint8_t* m_MappedData;
    uint32_t m_Size;
    int m_VideoFd;
    EthosnV4l2Role m_Role;
    uint32_t m_Index;
    uint32_t m_MmapOffset = 0;
    int m_IndexAsHandle   = 0;
};

}    // namespace driver_library
}    // namespace ethosn
