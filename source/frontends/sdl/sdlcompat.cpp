#include "frontends/sdl/sdlcompat.h"
#include "frontends/sdl/utils.h"
#include "frontends/common2/programoptions.h"

#include <stdexcept>
#include <cstring>

namespace sa2
{
    namespace compat
    {

        std::vector<SDL_JoystickID> getGameControllers()
        {
            int count = 0;
            SDL_JoystickID *ids = SDL_GetJoysticks(&count);
            if (!ids)
            {
                throw std::runtime_error(decorateSDLError("SDL_GetJoysticks"));
            }
            std::vector<SDL_JoystickID> result;
            for (int i = 0; i < count; ++i)
            {
                if (SDL_IsGamepad(ids[i]))
                {
                    result.push_back(ids[i]);
                }
            }
            SDL_free(ids);
            return result;
        }

        int getGLSwapInterval()
        {
            int interval = 0;
            if (!SDL_GL_GetSwapInterval(&interval))
            {
                throw std::runtime_error(decorateSDLError("SDL_GL_GetSwapInterval"));
            }
            return interval;
        }

        double getRefreshRate(SDL_Window *window)
        {
            const SDL_DisplayID display = SDL_GetDisplayForWindow(window);
            const SDL_DisplayMode *mode = display ? SDL_GetCurrentDisplayMode(display) : nullptr;
            return mode ? mode->refresh_rate : 0.0;
        }

        void pauseAudioDevice(SDL_AudioDeviceID dev)
        {
            SDL_PauseAudioDevice(dev);
        }

        void resumeAudioDevice(SDL_AudioDeviceID dev)
        {
            SDL_ResumeAudioDevice(dev);
        }

        void toggleCursor()
        {
            if (SDL_CursorVisible())
            {
                SDL_HideCursor();
            }
            else
            {
                SDL_ShowCursor();
            }
        }

        SDL_Window *createWindow(const char *title, const common2::Geometry &geometry, SDL_WindowFlags flags)
        {
            SDL_Window *window = SDL_CreateWindow(title, geometry.width, geometry.height, flags);
            // we handle some keys via KEY_DOWN, some via TEXT_INPUT.
            SDL_StartTextInput(window);
            return window;
        }

        SDL_Renderer *createRenderer(SDL_Window *window, const int index)
        {
            // I am not sure whether we should worry about SDL_PROP_RENDERER_CREATE_PRESENT_VSYNC_NUMBER
            const char *name = index >= 0 ? SDL_GetRenderDriver(index) : nullptr;

            SDL_PropertiesID props = SDL_CreateProperties();
            SDL_SetPointerProperty(props, SDL_PROP_RENDERER_CREATE_WINDOW_POINTER, window);
            SDL_SetNumberProperty(props, SDL_PROP_RENDERER_CREATE_PRESENT_VSYNC_NUMBER, 1);
            if (index >= 0)
            {
                SDL_SetStringProperty(props, SDL_PROP_RENDERER_CREATE_NAME_STRING, SDL_GetRenderDriver(index));
            }

            SDL_Renderer *renderer = SDL_CreateRendererWithProperties(props);
            SDL_DestroyProperties(props);
            return renderer;
        }

        SDL_Surface *createSurfaceFromResource(const unsigned char *data, unsigned int size)
        {
            SDL_IOStream *ops = SDL_IOFromConstMem(data, size);
            if (!ops)
            {
                throw std::runtime_error(decorateSDLError("SDL_IOFromConstMem"));
            }
            SDL_Surface *surface = IMG_Load_IO(ops, 1);
            if (!surface)
            {
                throw std::runtime_error(decorateSDLError("IMG_Load_IO"));
            }
            return surface;
        }

        bool convertAudio(
            const SDL_AudioSpec &wavSpec, const Uint8 *wavBuffer, const Uint32 wavLength, std::vector<int8_t> &output)
        {
            // mono, as in the SDL2 implementation
            const SDL_AudioSpec dstSpec = {SDL_AUDIO_S8, 1, wavSpec.freq};
            Uint8 *dstData = nullptr;
            int dstLen = 0;
            const bool ok = SDL_ConvertAudioSamples(&wavSpec, wavBuffer, wavLength, &dstSpec, &dstData, &dstLen);
            std::shared_ptr<Uint8> dstBuffer(dstData, SDL_free);

            if (ok)
            {
                output.resize(dstLen / sizeof(int8_t));
                std::memcpy(output.data(), dstBuffer.get(), dstLen);
            }

            return ok;
        }

    } // namespace compat
} // namespace sa2
