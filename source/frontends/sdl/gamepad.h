#pragma once

#include "linux/paddle.h"
#include "frontends/sdl/sdlcompat.h"

#include <vector>
#include <memory>
#include <optional>
#include <string>

namespace sa2
{

    class Gamepad : public Paddle
    {
    public:
        static std::shared_ptr<Gamepad> create(const std::optional<int> &index, const std::string &mappingFile);
        Gamepad(const SDL_JoystickID id);

        bool getButton(int i) const override;
        double getAxis(int i) const override;

    private:
        std::shared_ptr<SDL_Gamepad> myController;

        std::vector<SDL_GamepadButton> myButtonCodes;
        std::vector<SDL_GamepadAxis> myAxisCodes;
    };

} // namespace sa2
