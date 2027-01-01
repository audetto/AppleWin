#pragma once

#include "frontends/sdl/sdlframe.h"
#include <memory>

namespace sa2
{

    class SDLRendererFrame : public SDLFrame
    {
    public:
        SDLRendererFrame(const common2::EmulatorOptions &options);

        void VideoPresentScreen() override;
        void Initialize(bool resetVideoState) override;

        bool Quit() const override;

        std::optional<int> getVSync() const override;

    protected:
        bool setVSync(const int interval) override;
        void GetRelativeMousePosition(const SDL_MouseMotionEvent &motion, float &x, float &y) const override;
        void ToggleMouseCursor() override;

    private:
        static constexpr SDL_PixelFormat ourPixelFormat = SDL_PIXELFORMAT_ARGB8888;

        SDL_FRect myRect = {};
        int myPitch = 0;
        unsigned myAppletiniWidth = 0;
        unsigned myAppletiniHeight = 0;

        std::shared_ptr<SDL_Renderer> myRenderer;
        std::shared_ptr<SDL_Texture> myTexture;
        std::shared_ptr<SDL_Texture> myAppletiniTexture;
    };

} // namespace sa2
