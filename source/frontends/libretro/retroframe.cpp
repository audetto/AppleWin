#include "StdAfx.h"

#include "frontends/libretro/retroframe.h"
#include "frontends/libretro/rdirectsound.h"
#include "frontends/libretro/environment.h"
#include "frontends/common2/utils.h"

#include "Interface.h"
#include "Core.h"
#include "Utilities.h"
#include "Memory.h"
#include "Appletini/AppletiniDisplay.h"

namespace ra2
{

    RetroFrame::RetroFrame(const common2::EmulatorOptions &options, const size_t linePeriod)
        : common2::GNUFrame(options)
        , myLinePeriod(linePeriod)
    {
    }

    void RetroFrame::FrameRefreshStatus(int drawflags)
    {
        if (drawflags & DRAW_TITLE)
        {
            GetAppleWindowTitle();
            display_message(g_pAppTitle.c_str());
        }
    }

    void RetroFrame::updateGeometry(const size_t width, const size_t height)
    {
        if (myCurrentWidth != width || myCurrentHeight != height)
        {
            myCurrentWidth = width;
            myCurrentHeight = height;
            const unsigned scale = GetVideo().HasAppletiniVideo() ? 2 : 1;
            retro_game_geometry geometry = {};
            geometry.base_width = static_cast<unsigned>(width);
            geometry.base_height = static_cast<unsigned>(height);
            geometry.max_width = static_cast<unsigned>(myBorderlessWidth * scale);
            geometry.max_height = static_cast<unsigned>(myBorderlessHeight * scale);
            geometry.aspect_ratio = float(myBorderlessWidth) / float(myBorderlessHeight * myLinePeriod);
            environ_cb(RETRO_ENVIRONMENT_SET_GEOMETRY, &geometry);
        }
    }

    void RetroFrame::VideoPresentScreen()
    {
        const AppletiniFrame appletini = AppletiniDisplayFrame();
        if (appletini.pixels)
        {
            const size_t outHeight = appletini.height / myLinePeriod;
            updateGeometry(appletini.width, outHeight);
            if (myLinePeriod == 1)
            {
                video_cb(appletini.pixels, appletini.width, appletini.height, appletini.width * sizeof(uint32_t));
                return;
            }
            const size_t outPitch = appletini.width * sizeof(uint32_t);
            myAppletiniBuffer.resize(outHeight * outPitch);
            const uint8_t *srcBase = reinterpret_cast<const uint8_t *>(appletini.pixels);
            for (size_t row = 0; row < outHeight; ++row)
            {
                memcpy(myAppletiniBuffer.data() + row * outPitch, srcBase + row * myLinePeriod * outPitch, outPitch);
            }
            video_cb(myAppletiniBuffer.data(), appletini.width, outHeight, outPitch);
            return;
        }

        updateGeometry(myBorderlessWidth, myBorderlessHeight);

        // this should not be necessary
        // either libretro handles it
        // or we should change AW
        // but for now, there is no alternative
        const size_t offset = myLinePeriod - 1;
        for (size_t row = 0; row < myHeight; ++row)
        {
            // row is in "retro" space, so we need to adjust it
            // to the original frame buffer space
            const uint8_t *src = myFrameBuffer + (row * myLinePeriod + offset) * myPitch;
            uint8_t *dst = myVideoBuffer.data() + (myHeight - row - 1) * myPitch;
            memcpy(dst, src, myPitch);
        }

        video_cb(myVideoBuffer.data() + myOffset, myBorderlessWidth, myBorderlessHeight, myPitch);
    }

    void RetroFrame::Initialize(bool resetVideoState)
    {
        CommonFrame::Initialize(resetVideoState);
        FrameRefreshStatus(DRAW_TITLE);

        Video &video = GetVideo();

        // This initialises the libretro video buffer, so we apply LinePeriod everywhere.
        myBorderlessWidth = video.GetFrameBufferBorderlessWidth();
        myBorderlessHeight = video.GetFrameBufferBorderlessHeight() / myLinePeriod;
        myCurrentWidth = myBorderlessWidth;
        myCurrentHeight = myBorderlessHeight;
        const size_t borderWidth = video.GetFrameBufferBorderWidth();
        const size_t borderHeight = video.GetFrameBufferBorderHeight() / myLinePeriod;
        const size_t width = video.GetFrameBufferWidth();
        myHeight = video.GetFrameBufferHeight() / myLinePeriod;

        myFrameBuffer = video.GetFrameBuffer();

        myPitch = width * sizeof(bgra_t);
        myOffset = (width * borderHeight + borderWidth) * sizeof(bgra_t);

        const size_t size = myHeight * myPitch;
        myVideoBuffer.resize(size);
    }

    void RetroFrame::Destroy()
    {
        CommonFrame::Destroy();
        myFrameBuffer = nullptr;
        myVideoBuffer.clear();
    }

    int RetroFrame::FrameMessageBox(LPCSTR lpText, LPCSTR lpCaption, UINT uType)
    {
        log_cb(RETRO_LOG_INFO, "RA2: %s: %s - %s\n", __FUNCTION__, lpCaption, lpText);
        return IDOK;
    }

    void RetroFrame::SetFullSpeed(const bool /* value */)
    {
        // do nothing
    }

    bool RetroFrame::CanDoFullSpeed()
    {
        // Let libretro deal with it.
        return false;
    }

    void RetroFrame::Begin()
    {
        const common2::RestoreCurrentDirectory restoreChDir;
        common2::GNUFrame::Begin();

        // memmain is not exposed, but is returned by this function, so store it for later use
        myMainMemoryReference = MemGetBankPtr(0, true);
    }

    void RetroFrame::End()
    {
        myMainMemoryReference = nullptr;
        common2::GNUFrame::End();
    }

    std::shared_ptr<SoundBuffer> RetroFrame::CreateSoundBuffer(
        uint32_t dwBufferSize, uint32_t nSampleRate, int nChannels, const char *pszVoiceName)
    {
        const auto buffer = ra2::iCreateDirectSoundBuffer(dwBufferSize, nSampleRate, nChannels, pszVoiceName);
        return buffer;
    }

    size_t RetroFrame::GetFrameBufferLinePeriod() const
    {
        return myLinePeriod;
    }

    LPBYTE RetroFrame::GetMainMemoryReference() const
    {
        return myMainMemoryReference;
    }

} // namespace ra2
