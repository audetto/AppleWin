#pragma once

#include <cstdint>
#include <type_traits>
#include <vector>

#include <SDL3/SDL.h>
#include <SDL3/SDL_opengl.h>
#include <SDL3_image/SDL_image.h>

namespace common2
{
    struct Geometry;
}

namespace sa2
{
    namespace compat
    {

        template <typename T> void maybeSDLfree(T *ptr)
        {
            if constexpr (!std::is_const_v<T>)
            {
                SDL_free(ptr);
            }
        }

        std::vector<SDL_JoystickID> getGameControllers();
        int getGLSwapInterval();
        // refresh rate in Hz of the display the window is on, 0 if not available
        double getRefreshRate(SDL_Window *window);
        void pauseAudioDevice(SDL_AudioDeviceID dev);
        void resumeAudioDevice(SDL_AudioDeviceID dev);
        void toggleCursor();
        SDL_Window *createWindow(const char *title, const common2::Geometry &geometry, SDL_WindowFlags flags);
        SDL_Renderer *createRenderer(SDL_Window *window, const int index);
        SDL_Surface *createSurfaceFromResource(const unsigned char *data, unsigned int size);

        bool convertAudio(
            const SDL_AudioSpec &wavSpec, const Uint8 *wavBuffer, const Uint32 wavLength, std::vector<int8_t> &output);

    } // namespace compat
} // namespace sa2
