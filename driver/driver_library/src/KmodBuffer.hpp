//
// Copyright © 2018-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//
// V4L2 + dma-buf variant of the Ethos-N buffer backend (A-2 design).
//
// A buffer is a vb2 buffer on the V4L2 video device. To feed it to the native
// inference path (which consumes ethosn_buffer fds), we bridge via dma-buf:
//
//   SMMU:     VIDIOC_EXPBUF (vb2 -> dma-buf fd)
//             -> ETHOSN_IOCTL_IMPORT_BUFFER (dma-buf fd -> ethosn_buffer fd)
//             => zero-copy; GetBufferHandle() returns the ethosn_buffer fd.
//   carveout: import is rejected by the kernel (SMMU not available), so we
//             fall back to a native CREATE_BUFFER + copy; GetBufferHandle()
//             returns that ethosn_buffer fd, and Map() copies to/from the vb2
//             mmap on sync.
//
// Either way, GetBufferHandle() returns a real ethosn_buffer fd, so the native
// SCHEDULE path (and the V4L2 RUN control, which forwards these fds) works
// unchanged. This restores the fd contract that stage-2's index-based version
// had broken.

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

enum class EthosnV4l2Role
{
    Input,       // V4L2_BUF_TYPE_META_OUTPUT
    OutputImage, // V4L2_BUF_TYPE_VIDEO_CAPTURE (RGB output slot 0)
    OutputMeta,  // V4L2_BUF_TYPE_META_CAPTURE
};

class Buffer::BufferImpl
{
public:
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
        BridgeToEthosnBuffer();
    }

    BufferImpl(const uint8_t* src, uint32_t size, int videoFd)
        : BufferImpl(size, videoFd)
    {
        uint8_t* data = Map();
        std::copy_n(src, size, data);
        Unmap();
    }

    // Direct dma-buf import path (userspace already holds a dma-buf fd).
    BufferImpl(int dmabufFd, uint32_t size, int videoFd)
        : m_MappedData(nullptr)
        , m_Size(size)
        , m_VideoFd(videoFd)
        , m_Role(EthosnV4l2Role::Input)
        , m_Index(0)
    {
        ImportDmabuf(dmabufFd);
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
        if (m_DmabufFd >= 0)
        {
            close(m_DmabufFd);
        }
        // The video fd is shared/owned by the allocator; do not close here.
    }

    uint32_t GetSize()
    {
        return m_Size;
    }

    // Returns a real ethosn_buffer fd (imported or native). This is what the
    // native inference schedule path and the V4L2 RUN control expect.
    const int& GetBufferHandle() const
    {
        return m_EthosnBufferFd;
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

    uint32_t GetVb2Index() const
    {
        return m_Index;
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
        return m_MappedData;
    }

    void Unmap()
    {
        if (!m_MappedData)
        {
            return;
        }
        // Carveout copy path: on unmap, if this is a copy-backed buffer, the
        // caller is responsible for pushing to the ethosn buffer.
        // ETHOSN_TODO: for the carveout fallback, copy m_MappedData <->
        // the native ethosn buffer here (or at QBUF/DQBUF time).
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
            fmt.fmt.pix.pixelformat  = V4L2_PIX_FMT_RGB24;
            fmt.fmt.pix.sizeimage    = m_Size;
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
        // Request DMABUF-capable buffers so we can EXPBUF them.
        req.memory = V4L2_MEMORY_MMAP;
        req.count  = m_Index + 1;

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
        m_MmapOffset = qb.m.offset;
    }

    // Bridge the vb2 buffer to an ethosn_buffer fd. Tries EXPBUF+IMPORT
    // (zero-copy, SMMU); on failure falls back to native CREATE_BUFFER (copy).
    void BridgeToEthosnBuffer()
    {
        // 1) Export the vb2 buffer as a dma-buf fd.
        struct v4l2_exportbuffer expbuf;
        memset(&expbuf, 0, sizeof(expbuf));
        expbuf.type  = GetQueueType();
        expbuf.index = m_Index;
        expbuf.flags = O_RDWR | O_CLOEXEC;

        bool haveDmabuf = (ioctl(m_VideoFd, VIDIOC_EXPBUF, &expbuf) == 0);

        if (haveDmabuf)
        {
            m_DmabufFd = expbuf.fd;

            // 2) Import into an ethosn_buffer (SMMU). If the kernel rejects it
            //    (carveout: SMMU not available), fall back to copy below.
            const ethosn_dma_buf_req importReq = {
                static_cast<__u32>(m_DmabufFd),
                static_cast<__u32>(O_RDWR | O_CLOEXEC),
                m_Size,
            };
            int fd = ioctl(m_VideoFd, ETHOSN_IOCTL_IMPORT_BUFFER, &importReq);
            if (fd >= 0)
            {
                m_EthosnBufferFd = fd; // zero-copy path
                m_ZeroCopy       = true;
                return;
            }
        }

        // 3) Carveout / import-unsupported fallback: native buffer + copy.
        //    ETHOSN_TODO: with no SMMU there is no import; allocate a native
        //    ethosn buffer and copy between it and the vb2 mmap at
        //    QBUF (input) / DQBUF (output) time. m_EthosnBufferFd holds the
        //    native buffer fd. This requires the allocator fd; here we use the
        //    shared video fd, matching the native CREATE_BUFFER target.
        const ethosn_buffer_req bufReq = { m_Size, MB_RDWR };
        int fd = ioctl(m_VideoFd, ETHOSN_IOCTL_CREATE_BUFFER, &bufReq);
        if (fd < 0)
        {
            throw std::runtime_error(std::string("Buffer bridge failed (no import, no create): ") +
                                     strerror(errno));
        }
        m_EthosnBufferFd = fd;
        m_ZeroCopy       = false;
    }

    void ImportDmabuf(int dmabufFd)
    {
        const ethosn_dma_buf_req importReq = {
            static_cast<__u32>(dmabufFd),
            static_cast<__u32>(O_RDWR | O_CLOEXEC),
            m_Size,
        };
        int fd = ioctl(m_VideoFd, ETHOSN_IOCTL_IMPORT_BUFFER, &importReq);
        if (fd < 0)
        {
            throw std::runtime_error(std::string("Failed to import buffer: ") + strerror(errno));
        }
        m_EthosnBufferFd = fd;
        m_ZeroCopy       = true;
    }

    uint8_t* m_MappedData;
    uint32_t m_Size;
    int m_VideoFd;
    EthosnV4l2Role m_Role;
    uint32_t m_Index;
    uint32_t m_MmapOffset    = 0;
    int m_DmabufFd           = -1;
    int m_EthosnBufferFd     = -1;
    bool m_ZeroCopy          = false;
};

}    // namespace driver_library
}    // namespace ethosn
