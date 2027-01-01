#pragma once

#include "frontends/sdl/sdlframe.h"
#include "frontends/sdl/imgui/sdlsettings.h"
#include "frontends/sdl/imgui/glselector.h"

namespace sa2
{

    class SDLImGuiFrame : public SDLFrame
    {
    public:
        SDLImGuiFrame(const common2::EmulatorOptions &options);

        ~SDLImGuiFrame() override;

        void VideoPresentScreen() override;
        void ResetSpeed() override;
        void Initialize(bool resetVideoState) override;

        bool Quit() const override;

        std::optional<int> getVSync() const override;

    protected:
        bool setVSync(const int interval) override;
        void ProcessSingleEvent(const SDL_Event &event, bool &quit) override;
        void ProcessKeyDown(const SDL_KeyboardEvent &key, bool &quit) override;
        void GetRelativeMousePosition(const SDL_MouseMotionEvent &motion, float &x, float &y) const override;
        void ToggleMouseCursor() override;

    private:
        struct VideoSource
        {
            ImTextureID texture;
            ImVec2 uv0;
            ImVec2 uv1;
            float aspectRatio;
        };

        void UpdateFramebufferTexture();
        VideoSource UpdateTexture();
        void ClearBackground();
        void DrawAppleVideo();

        size_t myPitch = 0;
        size_t myOffset = 0;
        size_t myBorderlessWidth = 0;
        size_t myBorderlessHeight = 0;
        float myOriginalAspectRatio = 0.0f;

        float myDeadTopZone = 0.0f; // for mouse position
        bool myPresenting = false;  // VideoPresentScreen() is NOT REENTRANT
        bool myShowMouseCursor = true;

        SDL_GLContext myGLContext = nullptr;
        ImTextureID myTexture = 0;
        ImTextureID myAppletiniTexture = 0;
        unsigned myAppletiniWidth = 0;
        unsigned myAppletiniHeight = 0;

        std::string myIniFileLocation;
        ImFont *myDebuggerFont = nullptr;
        ImGuiSettings mySettings;
    };

} // namespace sa2
