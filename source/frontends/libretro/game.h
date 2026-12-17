#pragma once

#include "linux/context.h"
#include "frontends/libretro/environment.h"
#include "frontends/libretro/diskcontrol.h"
#include "frontends/libretro/input/rkeyboard.h"
#include "frontends/libretro/input/inputremapper.h"
#include "frontends/libretro/vfscopy.h"

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace common2
{
    class PTreeRegistry;
}

namespace ra2
{

    class RetroFrame;

    class Game
    {
    public:
        Game(const bool supportsInputBitmasks);
        ~Game();

        bool loadSnapshot(const std::string &path);

        const std::filesystem::path &getSaveFolder() const;

        void start();
        void restart();

        void updateVariables();
        void checkForMemoryWrites();
        void executeOneFrame();
        void processInputEvents();
        void writeAudio(const size_t fps, const size_t sampleRate, const size_t channels);
        void flushMemory();

        void drawVideoBuffer();

        size_t getFrameBufferLinePeriod() const;

        common2::PTreeRegistry &getRegistry();
        DiskControl &getDiskControl();
        InputRemapper &getInputRemapper();

        void keyboardCallback(bool down, unsigned keycode, uint32_t character, uint16_t key_modifiers);

        static constexpr size_t FPS = 60;
        static constexpr size_t SAMPLE_RATE = SPKR_SAMPLE_RATE;
        static constexpr size_t CHANNELS = 2;

        static unsigned ourInputDevices[MAX_PADS];
        static constexpr retro_usec_t ourFrameTime = 1000000 / FPS;

    private:
        // where the frontend saves content: writable disk copies and save disks live
        // there, and it is the copier's fallback when there is no temporary folder
        const std::filesystem::path mySaveFolder;

        KeyboardType myKeyboardType = KeyboardType::ASCII;
        double myMouseSpeed = 1.0;

        // keep them in this order!
        std::unique_ptr<LoggerContext> myLoggerContext;
        std::shared_ptr<common2::PTreeRegistry> myRegistry;
        std::unique_ptr<RegistryContext> myRegistryContext;
        std::shared_ptr<RetroFrame> myFrame;

        InputRemapper myInputRemapper;

        // the local copies the content is used through; it outlives myDiskControl
        VfsCopier myVfsCopier;

        DiskControl myDiskControl;

        std::vector<int16_t> myAudioBuffer;

        void keyboardEmulation();
        void applyVariables();

        void processKeyDown(unsigned keycode, uint32_t character, uint16_t key_modifiers);
        void processKeyUp(unsigned keycode, uint32_t character, uint16_t key_modifiers);
    };

} // namespace ra2
