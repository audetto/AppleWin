#include "StdAfx.h"
#include "frontends/sdl/renderer/sdlrendererframe.h"
#include "frontends/sdl/utils.h"
#include "frontends/common2/programoptions.h"

#include "Interface.h"
#include "Core.h"
#include "Appletini/AppletiniDisplay.h"

#include <iostream>

namespace sa2
{

    SDLRendererFrame::SDLRendererFrame(const common2::EmulatorOptions &options)
        : SDLFrame(options)
    {
        const common2::Geometry geometry = getGeometryOrDefault(options.geometry);

        const SDL_WindowFlags flags =
            (SDL_WindowFlags)(SDL_WINDOW_RESIZABLE | (myFullscreen ? SDL_WINDOW_FULLSCREEN : 0));
        myWindow.reset(compat::createWindow(g_pAppTitle.c_str(), geometry, flags), SDL_DestroyWindow);
        if (!myWindow)
        {
            throw std::runtime_error(decorateSDLError("SDL_CreateWindow"));
        }

        SetApplicationIcon();

        myRenderer.reset(compat::createRenderer(myWindow.get(), options.sdlDriver), SDL_DestroyRenderer);
        if (!myRenderer)
        {
            throw std::runtime_error(decorateSDLError("SDL_CreateRenderer"));
        }

        InitVSync(options); // must be called after renderer initialisation

        printRendererInfo(std::cerr, myRenderer, ourPixelFormat, options.sdlDriver);
    }

    void SDLRendererFrame::Initialize(bool resetVideoState)
    {
        SDLFrame::Initialize(resetVideoState);
        Video &video = GetVideo();

        const int width = video.GetFrameBufferWidth();
        const int height = video.GetFrameBufferHeight();
        const int sw = video.GetFrameBufferBorderlessWidth();
        const int sh = video.GetFrameBufferBorderlessHeight();

        if (myPreserveAspectRatio &&
            !SDL_SetRenderLogicalPresentation(myRenderer.get(), sw, sh, SDL_LOGICAL_PRESENTATION_STRETCH))
        {
            throw std::runtime_error(decorateSDLError("SDL_SetRenderLogicalPresentation"));
        }

        myTexture.reset(
            SDL_CreateTexture(myRenderer.get(), ourPixelFormat, SDL_TEXTUREACCESS_STREAMING, width, height),
            SDL_DestroyTexture);
        if (!myTexture)
        {
            throw std::runtime_error(decorateSDLError("SDL_CreateTexture"));
        }

        myRect.x = video.GetFrameBufferBorderWidth();
        myRect.y = video.GetFrameBufferBorderHeight();
        myRect.w = sw;
        myRect.h = sh;
        myPitch = width * sizeof(bgra_t);
    }

    void SDLRendererFrame::VideoPresentScreen()
    {
        const AppletiniFrame appletini = AppletiniDisplayFrame();
        if (appletini.pixels)
        {
            if (!myAppletiniTexture || myAppletiniWidth != appletini.width || myAppletiniHeight != appletini.height)
            {
                myAppletiniTexture.reset(
                    SDL_CreateTexture(
                        myRenderer.get(), ourPixelFormat, SDL_TEXTUREACCESS_STREAMING, appletini.width,
                        appletini.height),
                    SDL_DestroyTexture);
                if (!myAppletiniTexture)
                {
                    throw std::runtime_error(decorateSDLError("SDL_CreateTexture"));
                }
                myAppletiniWidth = appletini.width;
                myAppletiniHeight = appletini.height;
            }
            SDL_UpdateTexture(myAppletiniTexture.get(), nullptr, appletini.pixels, appletini.width * sizeof(uint32_t));
            SDL_RenderClear(myRenderer.get());
            SDL_RenderTexture(myRenderer.get(), myAppletiniTexture.get(), nullptr, nullptr);
            SDL_RenderPresent(myRenderer.get());
            return;
        }

        SDL_UpdateTexture(myTexture.get(), nullptr, myFramebuffer.data(), myPitch);
        SDL_RenderClear(myRenderer.get());
        SDL_RenderTextureRotated(myRenderer.get(), myTexture.get(), &myRect, nullptr, 0.0, nullptr, SDL_FLIP_VERTICAL);
        SDL_RenderPresent(myRenderer.get());
    }

    void SDLRendererFrame::GetRelativeMousePosition(const SDL_MouseMotionEvent &motion, float &x, float &y) const
    {
        int width, height;
        SDL_GetWindowSize(myWindow.get(), &width, &height);

        x = GetRelativePosition(motion.x, width);
        y = GetRelativePosition(motion.y, height);
    }

    bool SDLRendererFrame::Quit() const
    {
        return false;
    }

    void SDLRendererFrame::ToggleMouseCursor()
    {
        compat::toggleCursor();
    }

    bool SDLRendererFrame::setVSync(const int interval)
    {
        return SDL_SetRenderVSync(myRenderer.get(), interval);
    }

    std::optional<int> SDLRendererFrame::getVSync() const
    {
        int interval = 0;
        if (SDL_GetRenderVSync(myRenderer.get(), &interval))
        {
            return interval;
        }
        return std::nullopt;
    }

} // namespace sa2
