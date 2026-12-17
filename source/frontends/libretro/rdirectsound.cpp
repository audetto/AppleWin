#include "StdAfx.h"
#include "frontends/libretro/rdirectsound.h"
#include "frontends/libretro/environment.h"

#include "linux/linuxsoundbuffer.h"

#include <unordered_set>
#include <cmath>
#include <algorithm>
#include <cstdint>

namespace
{

    class DirectSoundGenerator : public LinuxSoundBuffer
    {
    public:
        DirectSoundGenerator(DWORD dwBufferSize, DWORD nSampleRate, int nChannels, LPCSTR pszVoiceName);
        virtual ~DirectSoundGenerator() override;

        void writeAudio(const size_t fps, const bool write);

        bool isRunning();
        bool isSameFormat(const size_t sampleRate, const size_t channels) const;
        void advanceOneFrame(const size_t fps);

    private:
        void mixBuffer(const void *ptr, const size_t size);
    };

    std::unordered_set<DirectSoundGenerator *> activeSoundGenerators;

    DirectSoundGenerator::DirectSoundGenerator(
        DWORD dwBufferSize, DWORD nSampleRate, int nChannels, LPCSTR pszVoiceName)
        : LinuxSoundBuffer(dwBufferSize, nSampleRate, nChannels, pszVoiceName)
    {
    }

    DirectSoundGenerator::~DirectSoundGenerator()
    {
        activeSoundGenerators.erase(this);
    }

    bool DirectSoundGenerator::isRunning()
    {
        DWORD dwStatus;
        GetStatus(&dwStatus);
        if (dwStatus & DSBSTATUS_PLAYING)
        {
            return true;
        }
        else
        {
            return false;
        }
    }

    bool DirectSoundGenerator::isSameFormat(const size_t sampleRate, const size_t channels) const
    {
        return (mySampleRate == sampleRate) && (myChannels == channels);
    }

    void DirectSoundGenerator::advanceOneFrame(const size_t fps)
    {
        const size_t bytesPerFrame = myChannels * sizeof(int16_t);
        const size_t bytesToRead = mySampleRate * bytesPerFrame / fps;

        // it does not matter if we read broken frames, this generator will never play sound

        LPVOID lpvAudioPtr1, lpvAudioPtr2;
        DWORD dwAudioBytes1, dwAudioBytes2;
        Read(bytesToRead, &lpvAudioPtr1, &dwAudioBytes1, &lpvAudioPtr2, &dwAudioBytes2);
    }

    void mixBuffer(LinuxSoundBuffer *generator, LPVOID lpvAudioPtr, DWORD dwAudioBytes, int16_t *&ptr)
    {
        // mix the buffer
        const int16_t *data = static_cast<const int16_t *>(lpvAudioPtr);

        _ASSERT(dwAudioBytes % sizeof(int16_t) == 0);
        const size_t samples = dwAudioBytes / sizeof(int16_t);

        const double logVolume = generator->GetLogarithmicVolume();

        // same formula as QAudio::convertVolume()
        const double linVolume = logVolume > 0.99 ? 1.0 : -std::log(1.0 - logVolume) / std::log(100.0);
        const size_t rvolume = size_t(linVolume * 128);

        for (size_t i = 0; i < samples; ++i)
        {
            const int32_t scaled = (static_cast<int32_t>(data[i]) * rvolume) / 128;

            // it is very uncommon 2 sources play at the same time
            // so we just clamp the samples
            const int32_t mixed = static_cast<int32_t>(*ptr) + scaled;
            const int32_t clamped = std::clamp<int32_t>(mixed, INT16_MIN, INT16_MAX);

            *ptr = static_cast<int16_t>(clamped);
            ++ptr;
        }
    }

} // namespace

namespace ra2
{

    std::shared_ptr<SoundBuffer> iCreateDirectSoundBuffer(
        uint32_t dwBufferSize, uint32_t nSampleRate, int nChannels, const char *pszVoiceName)
    {
        // make sure the size is an integer multiple of the frame size
        const uint32_t bytesPerFrame = nChannels * sizeof(int16_t);
        const uint32_t alignedBufferSize = ((dwBufferSize + bytesPerFrame - 1) / bytesPerFrame) * bytesPerFrame;

        std::shared_ptr<DirectSoundGenerator> generator =
            std::make_shared<DirectSoundGenerator>(alignedBufferSize, nSampleRate, nChannels, pszVoiceName);

        DirectSoundGenerator *ptr = generator.get();
        activeSoundGenerators.insert(ptr);
        return generator;
    }

    void writeAudio(const size_t fps, const size_t sampleRate, const size_t channels, std::vector<int16_t> &buffer)
    {
        // we have already checked that
        // - the buffer is a multiple of the frame size
        // and we always write full frames

        const size_t targetFrames = sampleRate / fps;
        const size_t bytesPerFrame = channels * sizeof(int16_t);
        const size_t bytesToRead = targetFrames * bytesPerFrame;

        buffer.assign(targetFrames * channels, 0); // silence
        size_t maxFramesRead = 0;

        for (const auto &it : activeSoundGenerators)
        {
            const auto &generator = it;
            if (!generator->isRunning())
            {
                continue;
            }

            if (!generator->isSameFormat(sampleRate, channels))
            {
                // throw away the audio
                generator->advanceOneFrame(fps);
                continue;
            }

            LPVOID lpvAudioPtr1 = nullptr;
            LPVOID lpvAudioPtr2 = nullptr;
            DWORD dwAudioBytes1 = 0;
            DWORD dwAudioBytes2 = 0;

            const size_t bytesRead =
                generator->Read(bytesToRead, &lpvAudioPtr1, &dwAudioBytes1, &lpvAudioPtr2, &dwAudioBytes2);

            const size_t framesRead = bytesRead / bytesPerFrame;

            // we write to RA the highest number of frames we read up to targetFrames
            // the lacking generators will mix less data
            maxFramesRead = std::max(maxFramesRead, framesRead);

            int16_t *ptr = buffer.data();
            mixBuffer(generator, lpvAudioPtr1, dwAudioBytes1, ptr);
            mixBuffer(generator, lpvAudioPtr2, dwAudioBytes2, ptr);
        }

        ra2::audio_batch_cb(buffer.data(), maxFramesRead);
    }

    void bufferStatusCallback(bool active, unsigned occupancy, bool underrun_likely)
    {
        if (active)
        {
            // I am not sure this is any useful
            static unsigned lastOccupancy = 0;
            const int diff = std::abs(int(lastOccupancy) - int(occupancy));
            if (diff >= 5)
            {
                // this is very verbose
                log_cb(
                    RETRO_LOG_INFO, "RA2: %s occupancy = %d, underrun_likely = %d\n", __FUNCTION__, occupancy,
                    underrun_likely);
                lastOccupancy = occupancy;
            }
        }
    }

} // namespace ra2
