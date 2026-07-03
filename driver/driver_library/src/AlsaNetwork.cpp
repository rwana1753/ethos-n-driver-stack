//
// Copyright © 2018-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//
// ALSA transport network backend. See AlsaNetwork.hpp.
//

#include "AlsaNetwork.hpp"
#include "AlsaBuffer.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace ethosn
{
namespace driver_library
{

AlsaNetworkImpl::AlsaNetworkImpl(const char* compiledNetworkData,
                                 size_t compiledNetworkSize,
                                 int allocatorFd,
                                 const IntermediateBufferReq& desc)
    : KmodNetworkImpl(compiledNetworkData, compiledNetworkSize, allocatorFd, desc)
{
    // The network control path (LOAD_NETWORK) is already done by the base
    // constructor. Open the PCM data transport.
    OpenPcm();
}

AlsaNetworkImpl::~AlsaNetworkImpl()
{
    ClosePcm();
}

void AlsaNetworkImpl::OpenPcm()
{
    int err;

    err = snd_pcm_open(&m_Playback, m_PcmName.c_str(),
                       SND_PCM_STREAM_PLAYBACK, 0);
    if (err < 0)
    {
        throw std::runtime_error(std::string("ALSA: cannot open playback PCM '") +
                                 m_PcmName + "': " + snd_strerror(err));
    }

    err = snd_pcm_open(&m_Capture, m_PcmName.c_str(),
                       SND_PCM_STREAM_CAPTURE, 0);
    if (err < 0)
    {
        snd_pcm_close(m_Playback);
        m_Playback = nullptr;
        throw std::runtime_error(std::string("ALSA: cannot open capture PCM '") +
                                 m_PcmName + "': " + snd_strerror(err));
    }

    // ETHOSN_TODO: set hw params (format/rate/channels/period) to match the
    // model's mel-tensor byte layout. Since the "audio" is really a tensor,
    // these are chosen so that one period == one mel chunk in bytes. Left to
    // the integration since the exact layout is model-specific.
}

void AlsaNetworkImpl::ClosePcm()
{
    if (m_Capture)
    {
        snd_pcm_close(m_Capture);
        m_Capture = nullptr;
    }
    if (m_Playback)
    {
        snd_pcm_close(m_Playback);
        m_Playback = nullptr;
    }
}

Inference* AlsaNetworkImpl::ScheduleInference(Buffer* const inputBuffers[],
                                              uint32_t numInputBuffers,
                                              Buffer* const outputBuffers[],
                                              uint32_t numOutputBuffers)
{
    // 1) Pull one mel period from the playback PCM into each input buffer.
    //    AlsaBuffer copies the PCM bytes into its native ethosn_buffer.
    //
    // ETHOSN_TODO: the exact read granularity (frames per inference) depends
    // on the model. Here we read enough frames to fill each input buffer.
    for (uint32_t i = 0; i < numInputBuffers; ++i)
    {
        Buffer* b = inputBuffers[i];
        uint32_t bytes = b->GetSize();

        // Staging area for one period of mel data.
        std::vector<uint8_t> pcm(bytes);
        snd_pcm_sframes_t frames =
            snd_pcm_readi(m_Playback, pcm.data(),
                          snd_pcm_bytes_to_frames(m_Playback,
                                                  static_cast<ssize_t>(bytes)));
        if (frames < 0)
        {
            // Recoverable underrun/xrun handling left to integration.
            // ETHOSN_TODO: snd_pcm_recover(m_Playback, frames, 1);
            throw std::runtime_error(std::string("ALSA: playback read failed: ") +
                                     snd_strerror(static_cast<int>(frames)));
        }

        // Copy staged mel bytes into this buffer's ethosn_buffer via the
        // public Map() API (which maps the underlying ethosn_buffer and syncs
        // for CPU). No private-impl access needed.
        uint8_t* dst = b->Map();
        std::memcpy(dst, pcm.data(), std::min<uint32_t>(bytes, b->GetSize()));
        b->Unmap();
    }

    // 2) Reuse the base RUN control path (kernel shares scheduling across
    //    front-ends). This forwards each buffer's ethosn_buffer fd.
    Inference* inf = KmodNetworkImpl::ScheduleInference(inputBuffers,
                                                        numInputBuffers,
                                                        outputBuffers,
                                                        numOutputBuffers);

    // 3) On completion the result lands in each output buffer's ethosn_buffer;
    //    push it out through the capture PCM so userspace reads it via /dev/snd.
    //
    // ETHOSN_TODO: this should happen after the inference actually completes
    // (wait on 'inf'), not inline. Wiring the completion wait is left to
    // integration; the copy-out itself is:
    for (uint32_t i = 0; i < numOutputBuffers; ++i)
    {
        Buffer* b = outputBuffers[i];
        uint32_t bytes = b->GetSize();
        std::vector<uint8_t> pcm(bytes);

        uint8_t* src = b->Map();
        std::memcpy(pcm.data(), src, std::min<uint32_t>(bytes, b->GetSize()));
        b->Unmap();

        snd_pcm_sframes_t frames =
            snd_pcm_writei(m_Capture, pcm.data(),
                           snd_pcm_bytes_to_frames(m_Capture,
                                                   static_cast<ssize_t>(bytes)));
        if (frames < 0)
        {
            // ETHOSN_TODO: snd_pcm_recover(m_Capture, frames, 1);
            throw std::runtime_error(std::string("ALSA: capture write failed: ") +
                                     snd_strerror(static_cast<int>(frames)));
        }
    }

    return inf;
}

}    // namespace driver_library
}    // namespace ethosn
