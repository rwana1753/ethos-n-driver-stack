//
// Copyright © 2022-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//

#include "../include/ethosn_driver_library/ProcMemAllocator.hpp"

#include "NetworkImpl.hpp"
#if defined(TARGET_KMOD)
#if defined(ETHOSN_TRANSPORT_ALSA)
#include "AlsaBuffer.hpp"
#include "AlsaNetwork.hpp"
#elif defined(ETHOSN_TRANSPORT_FBDEV)
#include "FbdevBuffer.hpp"
#include "FbdevNetwork.hpp"
#else
#include "KmodBuffer.hpp"
#include "KmodNetwork.hpp"
#endif
#elif defined(TARGET_MODEL)
#include "ModelBuffer.hpp"
#include "ModelNetwork.hpp"
#endif

#include <ethosn_utils/Macros.hpp>
#if defined(__unix__)
#include <uapi/ethosn.h>
#include "ethosn_v4l2_ctrls.h"

#include <linux/videodev2.h>

#include <errno.h>
#include <fcntl.h>
#include <stdexcept>
#include <cstring>
#include <sys/ioctl.h>
#include <unistd.h>
#endif

namespace ethosn
{
namespace driver_library
{

ProcMemAllocator::ProcMemAllocator(const char* device, bool is_protected)
    : m_isProtected(is_protected)
{
#ifdef TARGET_KMOD
    int ethosnFd = open(device, O_RDWR);
    if (ethosnFd < 0)
    {
        throw std::runtime_error(std::string("Unable to open " + std::string(device) + ": ") + strerror(errno));
    }

    // Check compatibility between driver library and the kernel
    try
    {
        if (!VerifyKernel(device))
        {
            throw std::runtime_error(std::string("Wrong kernel module version\n"));
        }
    }
    catch (const std::runtime_error& error)
    {
        close(ethosnFd);
        throw;
    }

    // V4L2 port: the process-memory allocator is configured on the V4L2 video
    // device via the CREATE_ALLOC control, following the ENLIGHT ext-ctrl
    // pattern. The open video-device fd itself serves as the allocator handle
    // (the video device is the per-process context that owns the queues), so
    // unlike the native path we keep it open rather than closing it.
    //
    // 'device' here is expected to be the V4L2 node (e.g. /dev/video0). If a
    // deployment still passes /dev/ethosnN, map it to the corresponding
    // video node before opening (ETHOSN_TODO: node-name mapping policy).
    struct ethosn_proc_mem_allocator_req proc_mem_req;
    memset(&proc_mem_req, 0, sizeof(proc_mem_req));
    proc_mem_req.is_protected = is_protected;

    struct v4l2_ext_control ctrl;
    struct v4l2_ext_controls ctrls;
    memset(&ctrl, 0, sizeof(ctrl));
    memset(&ctrls, 0, sizeof(ctrls));
    ctrl.id    = V4L2_CID_ETHOSN_CREATE_ALLOC;
    ctrl.size  = sizeof(proc_mem_req);
    ctrl.ptr   = &proc_mem_req;
    ctrls.count       = 1;
    ctrls.controls    = &ctrl;
#if defined(V4L2_CTRL_WHICH_CUR_VAL)
    ctrls.which       = V4L2_CTRL_WHICH_CUR_VAL;
#endif

    if (ioctl(ethosnFd, VIDIOC_S_EXT_CTRLS, &ctrls) < 0)
    {
        int err = errno;
        close(ethosnFd);
        throw std::runtime_error(std::string("Failed to create process memory allocator: ") + strerror(err));
    }
    // Keep the video fd open as the allocator handle.
    m_AllocatorFd = ethosnFd;
#else
    ETHOSN_UNUSED(is_protected);
    m_AllocatorFd = -1;
#endif
    m_deviceId = device;
}
ProcMemAllocator::ProcMemAllocator(const char* device)
    : ProcMemAllocator(device, false)
{}

ProcMemAllocator::ProcMemAllocator()
    : ProcMemAllocator(DEVICE_NODE, false)
{}

ProcMemAllocator::ProcMemAllocator(bool is_protected)
    : ProcMemAllocator(DEVICE_NODE, is_protected)
{}

ProcMemAllocator::ProcMemAllocator(ProcMemAllocator&& otherAllocator)
    : m_AllocatorFd(otherAllocator.m_AllocatorFd)
    , m_deviceId(otherAllocator.m_deviceId)
    , m_isProtected(otherAllocator.m_isProtected)
{
    // Invalidate fd of other allocator to prevent early closing
    otherAllocator.m_AllocatorFd = -1;
}

ProcMemAllocator::~ProcMemAllocator()
{
#ifdef TARGET_KMOD
    if (m_AllocatorFd > 0)
    {
        close(m_AllocatorFd);
    }
#endif
}

Buffer ProcMemAllocator::CreateBuffer(uint32_t size)
{
    return Buffer(std::make_unique<Buffer::BufferImpl>(size, m_AllocatorFd));
}

Buffer ProcMemAllocator::CreateBuffer(const uint8_t* src, uint32_t size)
{
    return Buffer(std::make_unique<Buffer::BufferImpl>(src, size, m_AllocatorFd));
}

void CheckImportMemorySize(int fd, uint32_t size)
{
    int64_t memSize = lseek(fd, 0, SEEK_END);

    if (memSize < 0)
    {
        throw std::runtime_error(std::string("Failed to get memory size from fd. ") + strerror(errno));
    }

    if (lseek(fd, 0, SEEK_SET))
    {
        throw std::runtime_error(std::string("Failed to seek start of file from fd. ") + strerror(errno));
    }

    if (static_cast<uint64_t>(memSize) < static_cast<uint64_t>(size))
    {
        throw std::runtime_error("Source buffer is smaller than the size specified");
    }
}

Buffer ProcMemAllocator::ImportBuffer(int fd, uint32_t size)
{
    CheckImportMemorySize(fd, size);

    return Buffer(std::make_unique<Buffer::BufferImpl>(fd, size, m_AllocatorFd));
}

Network ProcMemAllocator::CreateNetwork(const char* compiledNetworkData,
                                        size_t compiledNetworkSize,
                                        const IntermediateBufferReq& desc)
{
#if !defined(TARGET_KMOD)
    ETHOSN_UNUSED(desc);
#endif
    return Network(
#if defined(TARGET_MODEL)
        std::make_unique<ModelNetworkImpl>(compiledNetworkData, compiledNetworkSize)
#elif defined(TARGET_KMOD)
#if defined(ETHOSN_TRANSPORT_ALSA)
        std::make_unique<AlsaNetworkImpl>(compiledNetworkData, compiledNetworkSize, m_AllocatorFd, desc)
#elif defined(ETHOSN_TRANSPORT_FBDEV)
        std::make_unique<FbdevNetworkImpl>(compiledNetworkData, compiledNetworkSize, m_AllocatorFd, desc)
#else
        std::make_unique<KmodNetworkImpl>(compiledNetworkData, compiledNetworkSize, m_AllocatorFd, desc)
#endif
#elif defined(TARGET_DUMPONLY)
        std::make_unique<NetworkImpl>(compiledNetworkData, compiledNetworkSize, false)
#else
#error "Unknown target backend."
#endif
    );
}

std::string ProcMemAllocator::GetDeviceId()
{
    return m_deviceId;
}

bool ProcMemAllocator::GetProtected()
{
    return m_isProtected;
}

}    // namespace driver_library
}    // namespace ethosn
