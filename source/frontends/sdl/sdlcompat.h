#pragma once

#include "sa2_config.h"

// SDL2 / SDL3 compatibility layer
// some #ifdefs are still present in the code, where this is easier to handle

#include <vector>

#ifdef SA2_SDL3

#include <SDL3/SDL.h>
#include <SDL3/SDL_opengl.h>
#include <SDL3_image/SDL_image.h>

#define ImGui_ImplSDLX_InitForOpenGL ImGui_ImplSDL3_InitForOpenGL
#define ImGui_ImplSDLX_Shutdown ImGui_ImplSDL3_Shutdown
#define ImGui_ImplSDLX_NewFrame ImGui_ImplSDL3_NewFrame
#define ImGui_ImplSDLX_ProcessEvent ImGui_ImplSDL3_ProcessEvent

#define SA2_CONTROLLER_BUTTON(e) ((e).gbutton.button)
#define SA2_BUTTON_DOWN(e) ((e).down)
#define SA2_DROP_FILE(d) ((d).data)
#define SA2_RENDERER_LOGICAL_SIZE(r, w, h) SDL_RenderSetLogicalSize((r), (w), (h), SDL_LOGICAL_PRESENTATION_STRETCH)
#define SA2_IMAGE_BITS(s) (SDL_GetPixelFormatDetails((s)->format)->bits_per_pixel)
#define SA2_KEY_CODE(e) ((e).key)
#define SA2_KEY_MOD(e) ((e).mod)
#define SA2_FULLSCREEN_ON true
#define SA2_FULLSCREEN_OFF false
#define SDL_WINDOW_FULLSCREEN_DESKTOP SDL_WINDOW_FULLSCREEN
#define SA2_INIT_GAMEPAD SDL_INIT_GAMEPAD
#define SA2_MIX_VOLUME(v) (v)
#define SA2_OK(r) (r)
#define SA2_IS_FOCUS_LOST(e) ((e).type == SDL_EVENT_WINDOW_FOCUS_LOST)

typedef SDL_FRect Renderer_Rect_t;
typedef SDL_PixelFormat PixelFormat_t;
typedef SDL_JoystickID Joystick_t;

#else

#include <SDL.h>
#include <SDL_opengl.h>
#include <SDL_image.h>

#define ImGui_ImplSDLX_InitForOpenGL ImGui_ImplSDL2_InitForOpenGL
#define ImGui_ImplSDLX_Shutdown ImGui_ImplSDL2_Shutdown
#define ImGui_ImplSDLX_NewFrame ImGui_ImplSDL2_NewFrame
#define ImGui_ImplSDLX_ProcessEvent ImGui_ImplSDL2_ProcessEvent

#define SA2_CONTROLLER_BUTTON(e) ((e).cbutton.button)
#define SA2_BUTTON_DOWN(e) ((e).state == SDL_PRESSED)
#define SA2_DROP_FILE(d) ((d).file)
#define SA2_RENDERER_LOGICAL_SIZE(r, w, h) SDL_RenderSetLogicalSize((r), (w), (h))
#define SA2_IMAGE_BITS(s) ((s)->format->BitsPerPixel)
#define SA2_KEY_CODE(e) ((e).keysym.sym)
#define SA2_KEY_MOD(e) ((e).keysym.mod)
#define SA2_FULLSCREEN_ON SDL_WINDOW_FULLSCREEN_DESKTOP
#define SA2_FULLSCREEN_OFF 0
#define SA2_INIT_GAMEPAD SDL_INIT_GAMECONTROLLER
#define SA2_MIX_VOLUME(v) uint8_t((v) * SDL_MIX_MAXVOLUME)
#define SA2_OK(r) (r == 0)
#define SA2_IS_FOCUS_LOST(e) ((e).type == SDL_WINDOWEVENT && (e).window.event == SDL_WINDOWEVENT_FOCUS_LOST)

typedef SDL_Rect Renderer_Rect_t;
typedef SDL_PixelFormatEnum PixelFormat_t;
typedef int Joystick_t;

enum SDL_AppResult
{
    SDL_APP_CONTINUE = 0,
    SDL_APP_SUCCESS = 1,
    SDL_APP_FAILURE = 2
};

#endif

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

        std::vector<Joystick_t> getGameControllers();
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
