#include "StdAfx.h"
#include "frontends/sdl/imgui/sdlimguiframe.h"

#include "frontends/sdl/utils.h"
#include "frontends/common2/utils.h"
#include "frontends/common2/programoptions.h"
#include "frontends/sdl/imgui/image.h"

#include "../resource/resource.h"

#include "Interface.h"
#include "Core.h"
#include "Appletini/AppletiniDisplay.h"

#include <iostream>

namespace
{

    std::string safeGlGetString(GLenum name)
    {
        const char *str = reinterpret_cast<const char *>(glGetString(name));
        if (str)
        {
            return str;
        }
        else
        {
            return "<MISSING>";
        }
    }

    void correctAspectRatio(ImVec2 &p_min, ImVec2 &p_max, float originalAspectRatio)
    {
        // scale
        const float w1 = p_max.x - p_min.x;
        const float h1 = p_max.y - p_min.y;
        const float w = std::min(w1, h1 * originalAspectRatio);
        const float h = std::min(h1, w1 / originalAspectRatio);

        // center
        p_min.x += (p_max.x - p_min.x - w) / 2;
        p_max.x = p_min.x + w;
        p_min.y += (p_max.y - p_min.y - h) / 2;
        p_max.y = p_min.y + h;
    }

} // namespace

namespace sa2
{

    SDLImGuiFrame::SDLImGuiFrame(const common2::EmulatorOptions &options)
        : SDLFrame(options)
    {
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, SA2_CONTEXT_FLAGS);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SA2_CONTEXT_PROFILE_MASK);
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, SA2_CONTEXT_MAJOR_VERSION); // from local gles.h
        SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, SA2_CONTEXT_MINOR_VERSION);

        // Create window with graphics context
        SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
        SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
        SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);

        const SDL_WindowFlags windowFlags =
            (SDL_WindowFlags)(SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | (myFullscreen ? SDL_WINDOW_FULLSCREEN : 0));
        const common2::Geometry geometry = getGeometryOrDefault(options.geometry);

        myWindow.reset(compat::createWindow(g_pAppTitle.c_str(), geometry, windowFlags), SDL_DestroyWindow);
        if (!myWindow)
        {
            throw std::runtime_error(decorateSDLError("SDL_CreateWindow"));
        }

        SetApplicationIcon();

        myGLContext = SDL_GL_CreateContext(myWindow.get());
        if (!myGLContext)
        {
            throw std::runtime_error(decorateSDLError("SDL_GL_CreateContext"));
        }

        InitVSync(options); // must be called after GL initialisation

        // Setup Platform/Renderer backends
        std::cerr << "IMGUI_VERSION: " << IMGUI_VERSION << std::endl;
        std::cerr << "GL_VENDOR: " << safeGlGetString(GL_VENDOR) << std::endl;
        std::cerr << "GL_RENDERER: " << safeGlGetString(GL_RENDERER) << std::endl;
        std::cerr << "GL_VERSION: " << safeGlGetString(GL_VERSION) << std::endl;
        std::cerr << "GL_SHADING_LANGUAGE_VERSION: " << safeGlGetString(GL_SHADING_LANGUAGE_VERSION) << std::endl;
        //  const char* runtime_gl_extensions = (const char*)safeGlGetString(GL_EXTENSIONS);
        //  std::cerr << "GL_EXTENSIONS: " << runtime_gl_extensions << std::endl;

        // Setup Dear ImGui context
        IMGUI_CHECKVERSION();
        ImGui::CreateContext();
        ImGuiIO &io = ImGui::GetIO();

        ImFontConfig fontConfig;
        fontConfig.FontDataOwnedByAtlas = false;

        const auto cousineTTF = GetResourceData(IDB_IMGUI_FONT_COUSINE);
        io.Fonts->AddFontFromMemoryTTF(
            const_cast<unsigned char *>(cousineTTF.first), cousineTTF.second, 18.0f, &fontConfig);

        const auto debug6502TTF = GetResourceData(IDB_DEBUG_FONT_7_by_8);
        myDebuggerFont = io.Fonts->AddFontFromMemoryTTF(
            const_cast<unsigned char *>(debug6502TTF.first), debug6502TTF.second, 13.0f, &fontConfig);

        myIniFileLocation = common2::getConfigFile("imgui.ini").string();
        if (myIniFileLocation.empty())
        {
            io.IniFilename = nullptr;
        }
        else
        {
            io.IniFilename = myIniFileLocation.c_str();
        }

        // io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable Keyboard Controls
        // io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;      // Enable Gamepad Controls

        ImGui::StyleColorsDark();

        if (!ImGui_ImplSDL3_InitForOpenGL(myWindow.get(), myGLContext))
        {
            ImGui::DestroyContext();
            throw std::runtime_error("ImGui_ImplSDL_InitForOpenGL failed");
        }

        if (!ImGui_ImplOpenGL3_Init())
        {
            ImGui_ImplSDL3_Shutdown();
            ImGui::DestroyContext();
            throw std::runtime_error("ImGui_ImplOpenGL3_Init failed (check the GL_* lines above)");
        }
    }

    SDLImGuiFrame::~SDLImGuiFrame()
    {
        glDeleteTextures(1, &myTexture);
        glDeleteTextures(1, &myAppletiniTexture);
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplSDL3_Shutdown();
        ImGui::DestroyContext();
        SDL_GL_DestroyContext(myGLContext);
    }

    void SDLImGuiFrame::Initialize(bool resetVideoState)
    {
        SDLFrame::Initialize(resetVideoState);
        glDeleteTextures(1, &myTexture);
        glGenTextures(1, &myTexture);
        glDeleteTextures(1, &myAppletiniTexture);
        myAppletiniTexture = 0;
        myAppletiniWidth = 0;
        myAppletiniHeight = 0;

        Video &video = GetVideo();

        myBorderlessWidth = video.GetFrameBufferBorderlessWidth();
        myBorderlessHeight = video.GetFrameBufferBorderlessHeight();
        myOriginalAspectRatio = float(myBorderlessWidth) / float(myBorderlessHeight);

        const int width = video.GetFrameBufferWidth();
        const size_t borderWidth = video.GetFrameBufferBorderWidth();
        const size_t borderHeight = video.GetFrameBufferBorderHeight();

        myPitch = width;
        myOffset = (width * borderHeight + borderWidth) * sizeof(bgra_t);

        allocateTexture(myTexture, myBorderlessWidth, myBorderlessHeight);
    }

    void SDLImGuiFrame::UpdateFramebufferTexture()
    {
        loadTextureFromData(myTexture, myFramebuffer.data() + myOffset, myBorderlessWidth, myBorderlessHeight, myPitch);
    }

    void SDLImGuiFrame::ClearBackground()
    {
        ImVec4 background(0.0f, 0.0f, 0.0f, 1.0f); // black is good for the borders
        if (mySettings.windowed)
        {
            background = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
        }

        glClearColor(background.x, background.y, background.z, background.w);
        glClear(GL_COLOR_BUFFER_BIT);
    }

    SDLImGuiFrame::VideoSource SDLImGuiFrame::UpdateTexture()
    {
        const AppletiniFrame appletini = AppletiniDisplayFrame();
        if (appletini.pixels)
        {
            if (!myAppletiniTexture || myAppletiniWidth != appletini.width || myAppletiniHeight != appletini.height)
            {
                if (!myAppletiniTexture)
                {
                    glGenTextures(1, &myAppletiniTexture);
                }
                myAppletiniWidth = appletini.width;
                myAppletiniHeight = appletini.height;
                allocateTexture(myAppletiniTexture, myAppletiniWidth, myAppletiniHeight);
            }
            loadTextureFromData(
                myAppletiniTexture, reinterpret_cast<const uint8_t *>(appletini.pixels), appletini.width,
                appletini.height, appletini.width);
            return {myAppletiniTexture, ImVec2(0, 0), ImVec2(1, 1), float(appletini.width) / float(appletini.height)};
        }

        UpdateFramebufferTexture();
        return {myTexture, ImVec2(0, 1), ImVec2(1, 0), myOriginalAspectRatio};
    }

    void SDLImGuiFrame::DrawAppleVideo()
    {
        const float menuBarHeight = mySettings.drawMenuBar(this, !myFullscreen);
        myDeadTopZone = menuBarHeight;

        if (mySettings.windowed)
        {
            if (ImGui::Begin("Apple II"))
            {
                const VideoSource source = UpdateTexture();
                ImGui::Image(source.texture, ImGui::GetContentRegionAvail(), source.uv0, source.uv1);
            }
            ImGui::End();
        }
        else
        {
            const VideoSource source = UpdateTexture();

            // draw on the background
            ImGuiIO &io = ImGui::GetIO();
            ImVec2 p_min(0, menuBarHeight);
            ImVec2 p_max = io.DisplaySize;

            if (myPreserveAspectRatio)
            {
                // scale & center
                correctAspectRatio(p_min, p_max, source.aspectRatio);
            }

            ImGui::GetBackgroundDrawList()->AddImage(source.texture, p_min, p_max, source.uv0, source.uv1);
        }
    }

    void SDLImGuiFrame::GetRelativeMousePosition(const SDL_MouseMotionEvent &motion, float &x, float &y) const
    {
        // this currently ignores a windowed apple video and applies to the whole sdl window
        int w, h;
        SDL_GetWindowSize(myWindow.get(), &w, &h);

        const float posY = std::max(motion.y - myDeadTopZone, 0.0f);
        const float height = std::max(h - myDeadTopZone, 1.0f); // a real window has a minimum size of 1
        const float width = w;

        x = GetRelativePosition(motion.x, width);
        y = GetRelativePosition(posY, height);
    }

    void SDLImGuiFrame::VideoPresentScreen()
    {
        // this is NOT REENTRANT
        // the debugger (executed via mySettings.show(this)) might call it recursively
        if (!myPresenting)
        {
            // reset the flag on every exit path, including exceptions
            struct Guard
            {
                bool &flag;
                explicit Guard(bool &f)
                    : flag(f)
                {
                    flag = true;
                }
                ~Guard()
                {
                    flag = false;
                }
            } guard(myPresenting);

            ImGui_ImplOpenGL3_NewFrame();
            ImGui_ImplSDL3_NewFrame();
            ImGui::NewFrame();

            if (!myShowMouseCursor)
            {
                ImGui::SetMouseCursor(ImGuiMouseCursor_None);
            } // otherwise leave it to the default set in ImGui::NewFrame();

            // "this" is a bit circular
            mySettings.show(this, myDebuggerFont);
            DrawAppleVideo();

            ImGui::Render();
            ClearBackground();
            ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
            SDL_GL_SwapWindow(myWindow.get());
        }
    }

    void SDLImGuiFrame::ProcessSingleEvent(const SDL_Event &event, bool &quit)
    {
        ImGui_ImplSDL3_ProcessEvent(&event);

        switch (event.type)
        {
        // SDL_EVENT_KEY_UP and SDL_EVENT_MOUSE_BUTTON_UP are always passed on, or the emulator might miss a release
        case SDL_EVENT_KEY_DOWN:
        case SDL_EVENT_TEXT_INPUT:
        {
            ImGuiIO &io = ImGui::GetIO();
            if (io.WantCaptureKeyboard)
            {
                return; // do not pass on
            }
            break;
        }
        case SDL_EVENT_MOUSE_BUTTON_DOWN:
        case SDL_EVENT_MOUSE_MOTION:
        {
            ImGuiIO &io = ImGui::GetIO();
            if (io.WantCaptureMouse)
            {
                return; // do not pass on
            }
            break;
        }
        }

        SDLFrame::ProcessSingleEvent(event, quit);
    }

    void SDLImGuiFrame::ProcessKeyDown(const SDL_KeyboardEvent &key, bool &quit)
    {
        // a bit of care is required
        // since we do not want to trigger twice (here and SDLFrame)
        // we need to ensure the modifiers are consistent
        if (!key.repeat)
        {
            const size_t modifiers = getCanonicalModifiers(key);

            switch (key.key)
            {
            case SDLK_F8:
            {
                if (modifiers == SDL_KMOD_NONE)
                {
                    mySettings.toggleSettings();
                }
                break;
            }
            case SDLK_F7:
            {
                if (modifiers == SDL_KMOD_NONE)
                {
                    mySettings.toggleDebugger(this);
                }
                break;
            }
            case SDLK_F3:
            {
                if (modifiers == SDL_KMOD_NONE)
                {
                    mySettings.showDiskTab();
                }
                break;
            }
            case SDLK_F1:
            {
                if (modifiers == SDL_KMOD_NONE)
                {
                    mySettings.toggleShortcuts();
                }
                break;
            }
            }
        }

        SDLFrame::ProcessKeyDown(key, quit);
    }

    bool SDLImGuiFrame::Quit() const
    {
        return mySettings.quit;
    }

    void SDLImGuiFrame::ResetSpeed()
    {
        SDLFrame::ResetSpeed();
        mySettings.resetDebuggerCycles();
    }

    void SDLImGuiFrame::ToggleMouseCursor()
    {
        myShowMouseCursor = !myShowMouseCursor;
    }

    bool SDLImGuiFrame::setVSync(const int interval)
    {
        return SDL_GL_SetSwapInterval(interval);
    }

    std::optional<int> SDLImGuiFrame::getVSync() const
    {
        int interval = 0;
        if (SDL_GL_GetSwapInterval(&interval))
        {
            return interval;
        }
        return std::nullopt;
    }

} // namespace sa2
