#include "StdAfx.h"
#include "frontends/sdl/imgui/sdlsettings.h"
#include "frontends/sdl/imgui/settingshelper.h"
#include "frontends/sdl/processfile.h"
#include "frontends/sdl/sdirectsound.h"
#include "frontends/sdl/sdlframe.h"
#include "linux/registryclass.h"
#include "linux/version.h"
#include "linux/cassettetape.h"
#include "linux/network/slirp2.h"

#include "Interface.h"
#include "CardManager.h"
#include "Speaker.h"
#include "Registry.h"
#include "Utilities.h"
#include "Memory.h"
#include "ParallelPrinter.h"
#include "SaveState.h"
#include "NetworkCard.h"
#include "Uthernet2.h"
#include "Appletini.h"
#include "CopyProtectionDongles.h"

#include "Tfe/PCapBackend.h"

namespace
{

    const char *ourShortcutHeaders[6] = {
        "Key", "Normal", "Control", "Shift", "Control+Shift", "Alt",
    };

    const char *ourShortcutKeys[][6] = {
        {"Left Alt", "Open Apple"},
        {"Right Alt", "Solid Apple"},
        {"Pause", "Pause"},
        {"Insert", nullptr, "Copy", "Paste", "Screenshot"},
        {"Scroll lock", "Full speed"},
        {"F1", "Shortcuts", "Print audio info"},
        {"F2", "Reset", "Ctrl-Reset", "Quit"},
        {"F3", "Disks"},
        {"F4", nullptr, nullptr, nullptr, nullptr, "Quit"},
        {"F5", "Swap S6 disks"},
        {"F6", "Fullscreen", "2x", nullptr, "50% scan lines"},
        {"F7", "Debugger"},
        {"F8", "Settings"},
        {"F9", "Cycle video type", "Toggle mouse cursor"},
        {"F11", "Save snapshot"},
        {"F12", "Load snapshot"},
    };

    const char *ourDebuggerShortcutKeys[][6] = {
        {"Tab", "Cycle", nullptr, "Cycle"},
        {"Space", "Step into", "Step over", "Step out"},
        {"Down", nullptr, "Run to cursor"},
        {"Right", nullptr, "Set PC"},
        {"Left", "Show return"},
    };

    template <typename T> void drawShortcutTable(const char *label, const T &keys)
    {
        ImGui::SeparatorText(label);
        if (ImGui::BeginTable(label, std::size(ourShortcutHeaders), ImGuiTableFlags_RowBg))
        {
            for (const auto &col : ourShortcutHeaders)
            {
                ImGui::TableSetupColumn(col);
            }
            ImGui::TableHeadersRow();

            for (const auto &row : keys)
            {
                ImGui::TableNextRow();
                for (const auto &col : row)
                {
                    ImGui::TableNextColumn();
                    if (col)
                    {
                        ImGui::TextUnformatted(col);
                    }
                }
            }
            ImGui::EndTable();
        }
    }

    std::string getAppletiniClockLabel(const UINT hz)
    {
        switch (hz)
        {
        case 0:
            return "Native (1.02 MHz)";
        case kAppletiniTurbo:
            return "Turbo";
        case UINT_MAX:
            return "Unlimited";
        default:
        {
            char buf[32];
            if (hz % 1000000 == 0)
            {
                snprintf(buf, sizeof(buf), "%u MHz", hz / 1000000);
            }
            else
            {
                snprintf(buf, sizeof(buf), "%.1f MHz", hz / 1.0e6);
            }
            return buf;
        }
        }
    }

    struct MemoryTab
    {
        void *basePtr;
        size_t baseAddr;
        size_t length;
        std::string name;
    };

    void HelpMarker(const char *desc)
    {
        ImGui::TextDisabled("(?)");
        if (ImGui::IsItemHovered())
        {
            ImGui::BeginTooltip();
            ImGui::PushTextWrapPos(ImGui::GetFontSize() * 35.0f);
            ImGui::TextUnformatted(desc);
            ImGui::PopTextWrapPos();
            ImGui::EndTooltip();
        }
    }

    void setSpeedMultiplier(sa2::SDLFrame *frame, const uint32_t speedMultiplier)
    {
        g_dwSpeed = speedMultiplier;
        SetCurrentCLK6502();
        REGSAVE(REGVALUE_EMULATION_SPEED, g_dwSpeed);
        frame->ResetSpeed();
    }

    const unsigned int _6502_IO_BEGIN = 0xC000;

} // namespace

namespace sa2
{
    ImGuiSettings::ImGuiSettings()
        : mySaveFileDialog(ImGuiFileBrowserFlags_EnterNewFilename | ImGuiFileBrowserFlags_CreateNewDir)
    {
    }

    void ImGuiSettings::showSettings(SDLFrame *frame)
    {
        if (ImGui::Begin("Settings", &myShowSettings))
        {
            CardManager &cardManager = GetCardMgr();
            CConfigNeedingRestart &pending = frame->GetPendingConfig();

            if (frame->HardwareChanged())
            {
                ImGui::PushStyleColor(ImGuiCol_Button, (ImVec4)ImColor(180, 0, 0));
                if (ImGui::Button("Apply & Restart"))
                {
                    frame->RequestRestart();
                }
                ImGui::PopStyleColor(1);
                if (ImGui::IsItemHovered())
                {
                    const std::string changes = frame->DescribeHardwareChanges();
                    if (!changes.empty())
                    {
                        ImGui::BeginTooltip();
                        ImGui::TextUnformatted(changes.c_str());
                        ImGui::EndTooltip();
                    }
                }
                ImGui::SameLine();
                if (ImGui::Button("Discard"))
                {
                    frame->DiscardPendingConfig();
                }
                ImGui::SameLine();
                ImGui::TextUnformatted("Hardware changes require restart");
                ImGui::Separator();
            }

            if (ImGui::BeginTabBar("Settings"))
            {
                if (ImGui::BeginTabItem("General"))
                {
                    ImGui::Checkbox("Apple Video windowed", &windowed);
                    ImGui::SameLine();
                    HelpMarker("Show Apple video in a separate window.");

                    bool fullscreen = frame->getFullscreen();
                    if (ImGui::Checkbox("Fullscreen", &fullscreen))
                    {
                        frame->setFullscreen(fullscreen);
                    }

                    ImGui::Checkbox("Preserve aspect ratio", &frame->getPreserveAspectRatio());

                    ImGui::Checkbox("Memory viewer", &myMemoryViewer.show);

                    ImGui::Checkbox("Memory editor", &myShowMemoryEditor);
                    ImGui::SameLine();
                    HelpMarker("Show Apple memory.");

                    if (ImGui::Checkbox("Debugger", &myDebugger.showDebugger))
                    {
                        myDebugger.syncDebuggerState(frame);
                    }
                    ImGui::SameLine();
                    HelpMarker("Show Apple CPU.");
                    ImGui::Separator();

                    ImGui::BeginDisabled();
                    ImGuiIO &io = ImGui::GetIO();
                    bool keyboardEnabled = !io.WantCaptureKeyboard;
                    ImGui::Checkbox("Apple keyboard enabled", &keyboardEnabled);
                    ImGui::EndDisabled();
                    ImGui::SameLine();
                    HelpMarker("Keys go to Apple II.");
                    ImGui::Separator();

                    const std::string &snapshotPathname = Snapshot_GetPathname();
                    if (ImGui::Button(snapshotPathname.c_str()))
                    {
                        openFileDialog(mySaveFileDialog, snapshotPathname);
                    }

                    mySaveFileDialog.Display();
                    if (mySaveFileDialog.HasSelected())
                    {
                        Snapshot_SetFilename(mySaveFileDialog.GetSelected().string());
                        RegSaveString(REG_CONFIG, REGVALUE_SAVESTATE_FILENAME, 1, Snapshot_GetPathname());
                        mySaveFileDialog.ClearSelected();
                    }

                    ImGui::SameLine();
                    if (ImGui::Button("Save F11"))
                    {
                        frame->SaveSnapshot();
                    }
                    ImGui::SameLine();
                    if (ImGui::Button("Load F12"))
                    {
                        frame->LoadSnapshot();
                    }
                    ImGui::Separator();

                    if (frame->HardwareChanged())
                    {
                        ImGui::PushStyleColor(ImGuiCol_Button, (ImVec4)ImColor(180, 0, 0));
                    }
                    else
                    {
                        ImGui::PushStyleColor(ImGuiCol_Button, (ImVec4)ImColor(0, 180, 0));
                    }
                    if (ImGui::Button("Restart"))
                    {
                        frame->RequestRestart();
                    }
                    ImGui::PopStyleColor(1);

                    ImGui::SameLine();
                    if (ImGui::Button("Reset Machine State"))
                    {
                        frame->FrameResetMachineState();
                    }

                    ImGui::SameLine();
                    if (ImGui::Button("Ctrl-Reset"))
                    {
                        CtrlReset();
                    }

                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("Speed"))
                {
                    ImGui::BeginDisabled();
                    ImGui::Checkbox("Full speed", &g_bFullSpeed);
                    ImGui::EndDisabled();

                    ImGui::Checkbox("Auto boot", &frame->getAutoBoot());
                    if (ImGui::Button(getAppModeName(g_nAppMode).c_str()))
                    {
                        frame->TogglePaused();
                    }

                    ImGui::Separator();

                    int speedMultiplier = g_dwSpeed;
                    if (ImGui::SliderInt("Speed", &speedMultiplier, SPEED_MIN, SPEED_MAX))
                    {
                        setSpeedMultiplier(frame, speedMultiplier);
                    }

                    /*              */ if (ImGui::Button("0.5 MHz"))
                        setSpeedMultiplier(frame, SPEED_MIN);
                    ImGui::SameLine();
                    if (ImGui::Button("1 MHz"))
                        setSpeedMultiplier(frame, SPEED_NORMAL);
                    ImGui::SameLine();
                    if (ImGui::Button("2 MHz"))
                        setSpeedMultiplier(frame, SPEED_NORMAL * 2);
                    ImGui::SameLine();
                    if (ImGui::Button("3 MHz"))
                        setSpeedMultiplier(frame, SPEED_NORMAL * 3);
                    ImGui::SameLine();
                    if (ImGui::Button("MAX"))
                        setSpeedMultiplier(frame, SPEED_MAX);

                    ImGui::Separator();

                    const common2::Speed::Stats stats = frame->getSpeed().getSpeedStats();
                    ImGui::LabelText("Clock", "%15.2f Hz", stats.nominal);
                    ImGui::LabelText("Audio adjusted", "%12.0f    Hz", stats.audio);
                    ImGui::LabelText("Actual", "%12.0f    Hz", stats.actual);
                    ImGui::LabelText("Feedback", "%12.0f    Hz", stats.netFeedback);
                    if (ImGui::Button("Reset stats"))
                    {
                        frame->ResetSpeed();
                    }

                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("Hardware"))
                {
                    comboIterator1(
                        "Model", pending.m_Apple2Type, getAapple2Types(),
                        [&pending](eApple2Type x) { pending.SetApple2Type(x); });

                    ImGui::LabelText("CPU", "%s", getCPUName(pending.m_CpuType).c_str());
                    ImGui::LabelText("Mode", "%s", getAppModeName(g_nAppMode).c_str());

                    ImGui::Separator();

                    ImGui::LabelText("Slot", "Card");
                    for (size_t slot = SLOT1; slot < NUM_SLOTS; ++slot)
                    {
                        comboIterator2(
                            std::to_string(slot).c_str(), pending.m_Slot[slot], getCardsForSlot(slot, pending.m_Slot),
                            getCardName,
                            [&pending, slot](SS_CARDTYPE x)
                            {
                                const bool hadUthernet = pending.HasUthernet();
                                pending.m_Slot[slot] = x;
                                if (!hadUthernet && (x == CT_Uthernet || x == CT_Uthernet2))
                                {
                                    pending.m_tfeInterface = PCapBackend::GetRegistryInterface(slot);
                                    pending.m_tfeVirtualDNS = Uthernet2::GetRegistryVirtualDNS(slot);
                                }
                            });
                    }

                    ImGui::Separator();

                    {
                        // Expansion
                        comboIterator2(
                            "Expansion", pending.m_SlotAux, getExpansionCards(), getCardName,
                            [&pending](SS_CARDTYPE x) { pending.m_SlotAux = x; });

                        const bool disableRamWorks = pending.m_SlotAux != CT_RamWorksIII;
                        if (disableRamWorks)
                        {
                            ImGui::BeginDisabled();
                        }
                        int ramWorksMemorySize = pending.m_RamWorksMemorySize;
                        if (ImGui::SliderInt("RamWorks size", &ramWorksMemorySize, 1, kMaxExMemoryBanks))
                        {
                            pending.m_RamWorksMemorySize = ramWorksMemorySize;
                        }
                        if (disableRamWorks)
                        {
                            ImGui::EndDisabled();
                        }
                    }

                    ImGui::Separator();

                    comboIterator1(
                        "Game I/O Connector", GetCopyProtectionDongleType(), getDongleTypes(),
                        [](DONGLETYPE x)
                        {
                            SetCopyProtectionDongleType(x);
                            RegSetConfigGameIOConnectorNewDongleType(GAME_IO_CONNECTOR, x);
                        });

                    const bool hasUthernet = pending.HasUthernet();

                    if (!hasUthernet)
                    {
                        ImGui::BeginDisabled();
                    }

                    if (PCapBackend::tfe_is_npcap_loaded())
                    {
                        if (ImGui::BeginCombo("pcap", pending.m_tfeInterface.c_str()))
                        {
                            std::vector<std::string> ifaces;
                            if (PCapBackend::tfe_enumadapter_open())
                            {
                                std::string name;
                                std::string description;

                                while (PCapBackend::tfe_enumadapter(name, description))
                                {
                                    ifaces.push_back(name);
                                }
                                PCapBackend::tfe_enumadapter_close();

                                for (const auto &iface : ifaces)
                                {
                                    const bool isSelected = iface == pending.m_tfeInterface;
                                    if (ImGui::Selectable(iface.c_str(), isSelected))
                                    {
                                        pending.m_tfeInterface = iface;
                                    }
                                    if (isSelected)
                                    {
                                        ImGui::SetItemDefaultFocus();
                                    }
                                }
                            }
                            ImGui::EndCombo();
                        }
                    }

                    ImGui::Checkbox("Virtual DNS", &pending.m_tfeVirtualDNS);

                    if (!hasUthernet)
                    {
                        ImGui::EndDisabled();
                    }

                    ImGui::EndTabItem();
                }

                const ImGuiTabItemFlags disksFlags = myShowDiskTab ? ImGuiTabItemFlags_SetSelected : 0;
                myShowDiskTab = false; // only do it once
                if (ImGui::BeginTabItem("Disks", nullptr, disksFlags))
                {
                    bool enhancedSpeed = cardManager.GetDisk2CardMgr().GetEnhanceDisk();
                    if (ImGui::Checkbox("Enhanced speed", &enhancedSpeed))
                    {
                        cardManager.GetDisk2CardMgr().SetEnhanceDisk(enhancedSpeed);
                        REGSAVE(REGVALUE_ENHANCE_DISK_SPEED, (uint32_t)enhancedSpeed);
                    }

                    ImGui::Separator();

                    size_t dragAndDropSlot;
                    size_t dragAndDropDrive;
                    frame->getDragDropSlotAndDrive(dragAndDropSlot, dragAndDropDrive);

                    if (ImGui::BeginTable("Disk2", 12, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit))
                    {
                        ImGui::TableSetupColumn("Slot", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Drive", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Firmware", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Track", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Track", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Phase", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Status", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("D&D", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Eject", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Swap", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Open", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Filename", ImGuiTableColumnFlags_WidthStretch);
                        ImGui::TableHeadersRow();

                        // only scan disk slots.
                        for (int slot = SLOT5; slot < NUM_SLOTS; ++slot)
                        {
                            ImGui::PushID(slot);
                            if (cardManager.QuerySlot(slot) == CT_Disk2)
                            {
                                Disk2InterfaceCard *card2 =
                                    dynamic_cast<Disk2InterfaceCard *>(cardManager.GetObj(slot));

                                const int currentDrive = card2->GetCurrentDrive();
                                Disk_Status_e statuses[NUM_DRIVES] = {};
                                card2->GetLightStatus(statuses + 0, statuses + 1);
                                const UINT firmware = card2->GetCurrentFirmware();

                                for (size_t drive = DRIVE_1; drive < NUM_DRIVES; ++drive)
                                {
                                    ImGui::PushID(drive);
                                    ImGui::TableNextRow();
                                    ImGui::TableNextColumn();
                                    ImGui::Text("%d", slot);
                                    ImGui::TableNextColumn();
                                    ImGui::Text("%zu", drive + 1);
                                    ImGui::TableNextColumn();
                                    ImGui::Text("%d", firmware);
                                    ImGui::TableNextColumn();
                                    ImGui::Text("%d", card2->GetTrack(drive));
                                    ImGui::TableNextColumn();
                                    if (drive == currentDrive)
                                    {
                                        ImGui::TextUnformatted(card2->GetCurrentTrackString().c_str());
                                    }
                                    ImGui::TableNextColumn();
                                    if (drive == currentDrive)
                                    {
                                        ImGui::TextUnformatted(card2->GetCurrentPhaseString().c_str());
                                    }
                                    ImGui::TableNextColumn();
                                    ImGui::TextUnformatted(getDiskStatusName(statuses[drive]).c_str());

                                    ImGui::TableNextColumn();
                                    if (ImGui::RadioButton(
                                            "##Sel", (dragAndDropSlot == slot) && (dragAndDropDrive == drive)))
                                    {
                                        frame->setDragDropSlotAndDrive(slot, drive);
                                    }

                                    ImGui::TableNextColumn();
                                    if (ImGui::SmallButton("Eject"))
                                    {
                                        card2->EjectDisk(drive);
                                    }

                                    ImGui::TableNextColumn();
                                    if (ImGui::SmallButton("Swap"))
                                    {
                                        card2->DriveSwap();
                                    }

                                    ImGui::TableNextColumn();
                                    if (ImGui::SmallButton("Open"))
                                    {
                                        const std::string &diskName = card2->DiskGetFullPathName(drive);
                                        openDiskFileDialog(myDiskFileDialog, diskName, slot, drive);
                                    }

                                    ImGui::TableNextColumn();
                                    ImGui::TextUnformatted(card2->GetFullDiskFilename(drive).c_str());

                                    ImGui::PopID();
                                }
                            }
                            else if (HarddiskInterfaceCard::SupportsDiskImages(cardManager.QuerySlot(slot)))
                            {
                                HarddiskInterfaceCard *pHarddiskCard =
                                    dynamic_cast<HarddiskInterfaceCard *>(cardManager.GetObj(slot));
                                Disk_Status_e disk1Status_;
                                pHarddiskCard->GetLightStatus(&disk1Status_);
                                for (size_t drive = HARDDISK_1; drive < NUM_HARDDISKS; ++drive)
                                {
                                    ImGui::PushID(drive);
                                    ImGui::TableNextRow();
                                    ImGui::TableNextColumn();
                                    ImGui::Text("%d", slot);
                                    ImGui::TableNextColumn();
                                    ImGui::Text("%zu", drive + 1);
                                    ImGui::TableNextColumn();
                                    ImGui::TextUnformatted("HD");
                                    ImGui::TableNextColumn();
                                    ImGui::TableNextColumn();
                                    ImGui::TableNextColumn();

                                    ImGui::TableNextColumn();
                                    ImGui::TextUnformatted(getDiskStatusName(disk1Status_).c_str());

                                    ImGui::TableNextColumn();
                                    if (ImGui::RadioButton(
                                            "##Sel", (dragAndDropSlot == slot) && (dragAndDropDrive == drive)))
                                    {
                                        frame->setDragDropSlotAndDrive(slot, drive);
                                    }

                                    ImGui::TableNextColumn();
                                    if (ImGui::SmallButton("Eject"))
                                    {
                                        pHarddiskCard->Unplug(drive);
                                    }

                                    ImGui::TableNextColumn();
                                    if (ImGui::SmallButton("Swap"))
                                    {
                                        pHarddiskCard->ImageSwap();
                                    }

                                    ImGui::TableNextColumn();
                                    if (ImGui::SmallButton("Open"))
                                    {
                                        const std::string &diskName = pHarddiskCard->HarddiskGetFullPathName(drive);
                                        openDiskFileDialog(myDiskFileDialog, diskName, slot, drive);
                                    }

                                    ImGui::TableNextColumn();
                                    ImGui::TextUnformatted(pHarddiskCard->GetFullName(drive).c_str());

                                    ImGui::PopID();
                                }
                            }
                            ImGui::PopID();
                        }
                        ImGui::EndTable();
                    }

                    // outside of the table, which might be clipped while the dialog is open
                    myDiskFileDialog.Display();
                    if (myDiskFileDialog.HasSelected())
                    {
                        sa2::processFile(
                            frame, myDiskFileDialog.GetSelected().string().c_str(), myOpenSlot, myOpenDrive);
                        myDiskFileDialog.ClearSelected();
                    }
                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("Video"))
                {
                    Video &video = GetVideo();
                    comboIterator1(
                        "Video mode", video.GetVideoType(), getVideoTypes(),
                        [&video, &frame](VideoType_e x)
                        {
                            video.SetVideoType(x);
                            frame->ApplyVideoModeChange();
                        });

                    ImVec4 color = colorrefToImVec4(video.GetMonochromeRGB());
                    if (ImGui::ColorEdit3("Monochrome Color", (float *)&color, 0))
                    {
                        const COLORREF cr = imVec4ToColorref(color);
                        video.SetMonochromeRGB(cr);
                        frame->ApplyVideoModeChange();
                    }

                    bool scanLines = video.IsVideoStyle(VS_HALF_SCANLINES);
                    if (ImGui::Checkbox("50% Scan lines", &scanLines))
                    {
                        setVideoStyle(video, VS_HALF_SCANLINES, scanLines);
                        frame->ApplyVideoModeChange();
                    }

                    bool verticalBlend = video.IsVideoStyle(VS_COLOR_VERTICAL_BLEND);
                    if (ImGui::Checkbox("Vertical blend", &verticalBlend))
                    {
                        setVideoStyle(video, VS_COLOR_VERTICAL_BLEND, verticalBlend);
                        frame->ApplyVideoModeChange();
                    }

                    bool hertz50 = pending.m_videoRefreshRate == VR_50HZ;
                    if (ImGui::Checkbox("50Hz video", &hertz50))
                    {
                        pending.m_videoRefreshRate = hertz50 ? VR_50HZ : VR_60HZ;
                    }

                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("Audio"))
                {
                    const int volumeMax = GetPropertySheet().GetVolumeMax();
                    mySpeakerVolume = volumeMax - SpkrGetVolume();
                    if (ImGui::SliderInt("Speaker volume", &mySpeakerVolume, 0, volumeMax))
                    {
                        SpkrSetVolume(volumeMax - mySpeakerVolume, volumeMax);
                        REGSAVE(REGVALUE_SPKR_VOLUME, SpkrGetVolume());
                    }

                    MockingboardCardManager &mockingboard = cardManager.GetMockingboardCardMgr();

                    myMockingboardVolume = volumeMax - mockingboard.GetVolume();
                    if (ImGui::SliderInt("Mockingboard volume", &myMockingboardVolume, 0, volumeMax))
                    {
                        mockingboard.SetVolume(volumeMax - myMockingboardVolume, volumeMax);
                    }

                    ImGui::Separator();

                    if (ImGui::BeginTable("Devices", 7, ImGuiTableFlags_RowBg))
                    {
                        myAudioInfo = getAudioInfo();
                        ImGui::TableSetupColumn("Voice");
                        ImGui::TableSetupColumn("Running");
                        ImGui::TableSetupColumn("Channels");
                        ImGui::TableSetupColumn("Sample rate");
                        ImGui::TableSetupColumn("Volume");
                        ImGui::TableSetupColumn("Buffer (ms)");
                        ImGui::TableSetupColumn("Underruns");
                        ImGui::TableHeadersRow();

                        ImGui::BeginDisabled();
                        int row = 0;
                        for (SoundInfo &device : myAudioInfo)
                        {
                            ImGui::TableNextRow();
                            ImGui::PushID(++row);
                            ImGui::TableNextColumn();
                            ImGui::TextUnformatted(device.voiceName.c_str());
                            ImGui::TableNextColumn();
                            ImGui::Checkbox("##Running", &device.running);
                            ImGui::TableNextColumn();
                            ImGui::Text("%d", device.channels);
                            ImGui::TableNextColumn();
                            ImGui::Text("%d", device.sampleRate);
                            ImGui::TableNextColumn();
                            int volume = device.volume * 100;
                            ImGui::SliderInt("##Volume", &volume, 0, 100, "%3d");
                            ImGui::TableNextColumn();
                            float buffer = device.buffer * 1000;
                            float size = device.size * 1000;
                            ImGui::SliderFloat("##Buffer", &buffer, 0, size, "%4.0f");
                            ImGui::TableNextColumn();
                            ImGui::Text("%zu", device.numberOfUnderruns);
                            ImGui::PopID();
                        }
                        ImGui::EndDisabled();

                        ImGui::EndTable();
                    }

                    if (ImGui::Button("Reset underruns"))
                    {
                        resetAudioUnderruns();
                    }

                    ImGui::EndTabItem();
                }

                if (cardManager.QuerySlot(SLOT7) == CT_Appletini)
                {
                    if (ImGui::BeginTabItem("Appletini"))
                    {
                        if (AppletiniCard *appletiniCard = dynamic_cast<AppletiniCard *>(cardManager.GetObj(SLOT7)))
                        {
                            AppletiniSettings liveSettings = appletiniCard->GetSettings();
                            bool liveChanged = false;

                            if (ImGui::BeginCombo("CPU speed", getAppletiniClockLabel(liveSettings.clockHz).c_str()))
                            {
                                for (const UINT hz : AppletiniSettings::clockChoices)
                                {
                                    const bool selected = (hz == liveSettings.clockHz);
                                    if (ImGui::Selectable(getAppletiniClockLabel(hz).c_str(), selected))
                                    {
                                        liveSettings.clockHz = hz;
                                        liveChanged = true;
                                    }
                                    if (selected)
                                    {
                                        ImGui::SetItemDefaultFocus();
                                    }
                                }
                                ImGui::EndCombo();
                            }

                            const bool disableRamWorks = !IsAppleIIe(pending.m_Apple2Type);
                            if (disableRamWorks)
                            {
                                ImGui::BeginDisabled();
                            }
                            static const std::map<UINT, std::string> ramWorksOptions = {
                                {0, "Disabled"},
                                {8, "8 MB"},
                                {16, "16 MB"},
                            };
                            comboIterator1(
                                "RamWorks", pending.m_appletini.ramWorksMB, ramWorksOptions,
                                [&pending](UINT mb) { pending.m_appletini.ramWorksMB = mb; });
                            if (disableRamWorks)
                            {
                                ImGui::EndDisabled();
                            }

                            if (ImGui::Checkbox("Ignore $C074 speed control", &liveSettings.ignoreC074))
                            {
                                liveChanged = true;
                            }

                            if (ImGui::Checkbox("RAM32 SmartPort volume", &liveSettings.ram32))
                            {
                                liveChanged = true;
                            }

                            if (liveChanged)
                            {
                                appletiniCard->ApplySettings(liveSettings);
                            }
                        }
                        ImGui::EndTabItem();
                    }
                }

                if (ImGui::BeginTabItem("Printer"))
                {
                    if (cardManager.IsParallelPrinterCardInstalled())
                    {
                        ParallelPrinterCard *card = cardManager.GetParallelPrinterCard();
                        ImGui::LabelText("Printer file", "%s", card->GetFilename().c_str());
                        ImGui::SameLine();
                        if (ImGui::Button("Reset"))
                        {
                            card->Reset(true);
                        }
                        ImGui::Separator();
                        bool printerAppend = card->GetPrinterAppend();
                        if (ImGui::Checkbox("Append", &printerAppend))
                        {
                            card->SetPrinterAppend(printerAppend);
                        }

                        bool filterUnprintable = card->GetFilterUnprintable();
                        if (ImGui::Checkbox("Filter unprintable", &filterUnprintable))
                        {
                            card->SetFilterUnprintable(filterUnprintable);
                        }

                        bool convertEncoding = card->GetConvertEncoding();
                        if (ImGui::Checkbox("Convert encoding", &convertEncoding))
                        {
                            card->SetConvertEncoding(convertEncoding);
                        }
                    }

                    ImGui::EndTabItem();
                }

                if (ImGui::BeginTabItem("Tape"))
                {
                    CassetteTape &tape = CassetteTape::instance();

                    CassetteTape::TapeInfo info;
                    tape.getTapeInfo(info);

                    if (info.duration)
                    {
                        const float remaining = (info.duration - info.position) / 1000.0;
                        const float fraction = float(info.position) / float(info.duration);

                        char buf[32];
                        snprintf(buf, sizeof(buf), "-%.1f s", remaining);
                        const ImU32 color = info.bit ? IM_COL32(200, 0, 0, 100) : IM_COL32(0, 200, 0, 100);

                        ImGui::PushStyleColor(ImGuiCol_PlotHistogram, color);
                        ImGui::ProgressBar(fraction, ImVec2(-FLT_MIN, 0), (info.playbackRate > 0) ? buf : "stopped");
                        ImGui::PopStyleColor();

                        ImGui::LabelText("Filename", "%s", info.filename.data());
                        ImGui::LabelText("Frequency", "%d Hz", info.frequency);
                        ImGui::LabelText("Auto Play", "%s", "ON");

                        ImGui::Separator();

                        if (ImGui::Button("Rewind"))
                        {
                            tape.rewind();
                        }
                        ImGui::SameLine();
                        if (ImGui::Button("Eject"))
                        {
                            tape.eject();
                        }
                    }
                    else
                    {
                        ImGui::TextUnformatted("Drop a .wav file.");
                    }

                    ImGui::EndTabItem();
                }

#ifdef U2_USE_SLIRP
                if (ImGui::BeginTabItem("Network"))
                {
                    if (ImGui::BeginTabBar("Uthernet"))
                    {
                        for (size_t slot = SLOT1; slot < NUM_SLOTS; ++slot)
                        {
                            const SS_CARDTYPE card = cardManager.QuerySlot(slot);
                            if (card == CT_Uthernet || card == CT_Uthernet2)
                            {
                                const std::string slotNumber = StrFormat("Slot %" SIZE_T_FMT, slot);
                                if (ImGui::BeginTabItem(slotNumber.c_str()))
                                {
                                    ImGui::LabelText("Card", "%s", getCardName(card).c_str());
                                    ImGui::Separator();
                                    const NetworkCard &networkCard =
                                        dynamic_cast<NetworkCard &>(cardManager.GetRef(slot));
                                    const std::shared_ptr<NetworkBackend> &backend = networkCard.GetNetworkBackend();
                                    const std::shared_ptr<SlirpBackend> slirp =
                                        std::dynamic_pointer_cast<SlirpBackend>(backend);
                                    if (slirp)
                                    {
                                        const std::string info = slirp->getNeighborInfo();
                                        ImGui::TextUnformatted(info.c_str());
                                    }
                                    ImGui::EndTabItem();
                                }
                            }
                        }

                        ImGui::EndTabBar();
                    }
                    ImGui::EndTabItem();
                }
#endif

                if (ImGui::BeginTabItem("Registry"))
                {
                    if (ImGui::BeginTable("Registry", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit))
                    {
                        ImGui::TableSetupColumn("Option", ImGuiTableColumnFlags_WidthFixed);
                        ImGui::TableSetupColumn("Value", ImGuiTableColumnFlags_WidthStretch);
                        ImGui::TableHeadersRow();

                        ImGui::TableNextRow();
                        ImGui::TableNextColumn();
                        const bool open = ImGui::TreeNode("Registry");
                        ImGui::TableNextColumn();
                        sectableToClipboard(Registry::instance->getLocation());
                        if (open)
                        {
                            const std::map<std::string, std::map<std::string, std::string>> values =
                                Registry::instance->getAllValues();

                            for (const auto &it1 : values)
                            {
                                ImGui::TableNextRow();
                                ImGui::TableNextColumn();
                                if (ImGui::TreeNodeEx(it1.first.c_str(), ImGuiTreeNodeFlags_SpanFullWidth))
                                {
                                    int id = 0;
                                    for (const auto &it2 : it1.second)
                                    {
                                        ImGui::PushID(++id);
                                        ImGui::TableNextRow();
                                        ImGui::TableNextColumn();
                                        ImGui::TreeNodeEx(
                                            it2.first.c_str(), ImGuiTreeNodeFlags_Leaf | ImGuiTreeNodeFlags_Bullet |
                                                                   ImGuiTreeNodeFlags_NoTreePushOnOpen |
                                                                   ImGuiTreeNodeFlags_SpanFullWidth);
                                        ImGui::TableNextColumn();
                                        sectableToClipboard(it2.second);
                                        ImGui::PopID();
                                    }
                                    ImGui::TreePop();
                                }
                            }
                            ImGui::TreePop();
                        }
                        ImGui::EndTable();
                    }
                    ImGui::EndTabItem();
                }

                ImGui::EndTabBar();
            }
        }
        ImGui::End();
    }

    void ImGuiSettings::showAboutWindow(const SDLFrame *frame)
    {
        if (ImGui::Begin("About", &myShowAbout, ImGuiWindowFlags_AlwaysAutoResize))
        {
            const char *platform = SDL_GetPlatform();
            ImGui::Text("sa2: Apple II emulator for %s", platform);
            ImGui::Text("Based on AppleWin %s", getVersion().c_str());

            int nMajor, nMinor, nFixMajor, nFixMinor;
            UnpackVersion(DEBUGGER_VERSION, nMajor, nMinor, nFixMajor, nFixMinor);
            ImGui::Text("Debugger: %d.%d.%d.%d", nMajor, nMinor, nFixMajor, nFixMinor);

            ImGui::Separator();

            const int sdlVersion = SDL_GetVersion();
            ImGui::Text(
                "SDL version %d.%d.%d", SDL_VERSIONNUM_MAJOR(sdlVersion), SDL_VERSIONNUM_MINOR(sdlVersion),
                SDL_VERSIONNUM_MICRO(sdlVersion));
            ImGui::Text("Dear ImGui %s", ImGui::GetVersion());

            const char *str = reinterpret_cast<const char *>(glGetString(GL_VERSION));
            if (str)
            {
                ImGui::Text("GL_VERSION: %s", str);
            }

            ImGui::Separator();
            const std::optional<int> vsync = frame->getVSync();
            if (vsync)
            {
                ImGui::Text("VSync: %d", *vsync);
            }
            else
            {
                ImGui::TextUnformatted("VSync: unavailable");
            }
            ImGui::Text("Timer sync: %s", frame->getSynchroniseWithTimer() ? "on" : "off");
            ImGuiIO &io = ImGui::GetIO();
            ImGui::Text("FPS: %d", int(io.Framerate));
        }

        ImGui::End();
    }

    void ImGuiSettings::showShortcutWindow()
    {
        if (ImGui::Begin("Shortcuts", &myShowShortcuts))
        {
            drawShortcutTable("Emulator", ourShortcutKeys);
            drawShortcutTable("Debugger", ourDebuggerShortcutKeys);

            ImGui::SeparatorText("Gamepad");
            ImGui::TextUnformatted("Press the Gamepad BACK button twice to quit.");
        }
        ImGui::End();
    }

    void ImGuiSettings::show(SDLFrame *frame, ImFont *debuggerFont)
    {
        if (myShowSettings)
        {
            showSettings(frame);
        }

        if (myShowMemoryEditor)
        {
            showMemoryEditor();
        }

        if (myMemoryViewer.show || myDebugger.showDebugger)
        {
            ImGui::PushFont(debuggerFont);
            if (myMemoryViewer.show)
            {
                myMemoryViewer.draw();
            }
            if (myDebugger.showDebugger)
            {
                myDebugger.drawDebugger(frame);
            }
            ImGui::PopFont();
        }

        if (myShowAbout)
        {
            showAboutWindow(frame);
        }

        if (myShowShortcuts)
        {
            showShortcutWindow();
        }

        if (myShowDemo)
        {
            ImGui::ShowDemoWindow(&myShowDemo);
        }
    }

    float ImGuiSettings::drawMenuBar(SDLFrame *frame, const bool enabled)
    {
        float menuBarHeight;

        if (enabled && ImGui::BeginMainMenuBar())
        {
            menuBarHeight = ImGui::GetWindowHeight();
            if (ImGui::BeginMenu("System"))
            {
                ImGui::MenuItem("Settings", "F8", &myShowSettings);
                ImGui::MenuItem("Memory viewer", nullptr, &myMemoryViewer.show);
                ImGui::MenuItem("Memory editor", nullptr, &myShowMemoryEditor);
                if (ImGui::MenuItem("Debugger", "F7", &myDebugger.showDebugger))
                {
                    myDebugger.syncDebuggerState(frame);
                }
                ImGui::Separator();
                ImGui::MenuItem("Quit", "Alt-F4", &quit);
                ImGui::EndMenu();
            }

            if (ImGui::BeginMenu("Help"))
            {
                ImGui::MenuItem("Shortcuts", "F1", &myShowShortcuts);
                ImGui::MenuItem("ImGui Demo", nullptr, &myShowDemo);
                ImGui::Separator();
                ImGui::MenuItem("About", nullptr, &myShowAbout);
                ImGui::EndMenu();
            }
            ImGui::EndMainMenuBar();
        }
        else
        {
            menuBarHeight = 0.0;
        }

        return menuBarHeight;
    }

    void ImGuiSettings::showMemoryEditor()
    {
        if (ImGui::Begin("Memory editor", &myShowMemoryEditor))
        {
            if (ImGui::BeginTabBar("Memory"))
            {
                std::vector<MemoryTab> banks;

                banks.push_back({mem, 0, _6502_MEM_LEN, "Memory"});
                banks.push_back({MemGetCxRomPeripheral(), _6502_IO_BEGIN, 4 * 1024, "Cx ROM"});

                size_t i = 0;
                void *bank;
                while ((bank = MemGetBankPtr(i, true)))
                {
                    const std::string name = "Bank " + std::to_string(i);
                    banks.push_back({bank, 0, _6502_MEM_LEN, name});
                    ++i;
                }

                myMemoryEditors.resize(banks.size());

                for (i = 0; i < banks.size(); ++i)
                {
                    if (ImGui::BeginTabItem(banks[i].name.c_str()))
                    {
                        myMemoryEditors[i].DrawContents(banks[i].basePtr, banks[i].length, banks[i].baseAddr);
                        ImGui::EndTabItem();
                    }
                }

                ImGui::EndTabBar();
            }
        }
        ImGui::End();
    }

    void ImGuiSettings::resetDebuggerCycles()
    {
        myDebugger.resetDebuggerCycles();
    }

    void ImGuiSettings::openFileDialog(ImGui::FileBrowser &browser, const std::string &filename)
    {
        if (!filename.empty())
        {
            const std::filesystem::path path(filename);
            browser.SetPwd(path.parent_path());
        }
        browser.Open();
    }

    void ImGuiSettings::openDiskFileDialog(
        ImGui::FileBrowser &browser, const std::string &diskName, const size_t slot, const size_t drive)
    {
        openFileDialog(browser, diskName);
        myOpenSlot = slot;
        myOpenDrive = drive;
    }

    void ImGuiSettings::showDiskTab()
    {
        myShowSettings = true;
        myShowDiskTab = true;
    }

    void ImGuiSettings::toggleSettings()
    {
        myShowSettings = !myShowSettings;
    }

    void ImGuiSettings::toggleShortcuts()
    {
        myShowShortcuts = !myShowShortcuts;
    }

    void ImGuiSettings::toggleDebugger(SDLFrame *frame)
    {
        myDebugger.showDebugger = !myDebugger.showDebugger;
        myDebugger.syncDebuggerState(frame);
    }

} // namespace sa2
