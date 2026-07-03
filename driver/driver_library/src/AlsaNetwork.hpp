//
// Copyright © 2018-2023 Arm Limited.
// SPDX-License-Identifier: Apache-2.0
//
// ALSA transport network backend. Selected with
// TARGET_KMOD + ETHOSN_TRANSPORT_ALSA.
//
// Reuses the KmodNetworkImpl control path (LOAD_NETWORK / RUN via the kernel
// control interface — the kernel shares one scheduling path across V4L2/ALSA).
// The only ALSA-specific part is the data transport: mel-spectrogram input and
// result output move through an ALSA PCM device (/dev/snd/*), staged into
// AlsaBuffer's native ethosn_buffer by copy (see AlsaBuffer.hpp).
//

#pragma once

#include "KmodNetwork.hpp"

#include <alsa/asoundlib.h>

#include <string>

namespace ethosn
{
namespace driver_library
{

class AlsaNetworkImpl : public KmodNetworkImpl
{
public:
    AlsaNetworkImpl(const char* compiledNetworkData,
                    size_t compiledNetworkSize,
                    int allocatorFd,
                    const IntermediateBufferReq& desc);

    ~AlsaNetworkImpl() override;

    // Same signature as the base; overrides to stage mel-in/result-out through
    // the PCM device around the reused RUN control.
    Inference* ScheduleInference(Buffer* const inputBuffers[],
                                 uint32_t numInputBuffers,
                                 Buffer* const outputBuffers[],
                                 uint32_t numOutputBuffers) override;

private:
    void OpenPcm();
    void ClosePcm();

    // Playback (mel input) and capture (result output) PCM handles.
    snd_pcm_t* m_Playback = nullptr;
    snd_pcm_t* m_Capture  = nullptr;
    std::string m_PcmName = "default"; // ETHOSN_TODO: configurable device
};

}    // namespace driver_library
}    // namespace ethosn
