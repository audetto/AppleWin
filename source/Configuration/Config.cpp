/*
  AppleWin : An Apple //e emulator for Windows

  Copyright (C) 1994-1996, Michael O'Brien
  Copyright (C) 1999-2001, Oliver Schmidt
  Copyright (C) 2002-2005, Tom Charlesworth
  Copyright (C) 2006-2007, Tom Charlesworth, Michael Pohoreski

  AppleWin is free software; you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation; either version 2 of the License, or
  (at your option) any later version.

  AppleWin is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with AppleWin; if not, write to the Free Software
  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
*/

#include "StdAfx.h"
#include "Config.h"
#include "../CardManager.h"
#include "../Interface.h"
#include "../Log.h"
#include "../Memory.h"
#include "../Registry.h"
#include "../SaveState.h"
#include "../Speaker.h"
#include "../Uthernet2.h"
#include "../Tfe/PCapBackend.h"


// Zero (or default) initialise - values not important, as they get set correctly in Reload()
CConfigNeedingRestart::CConfigNeedingRestart()
	: m_parallelPrinterCard(SLOT1), m_SSC(SLOT1), m_disk2Card(SLOT1), m_harddiskCard(SLOT1)	// slot not important
{
	// Configuration
	m_Apple2Type = A2TYPE_APPLE2;
	m_CpuType = CPU_UNKNOWN;
	m_confirmReboot = false;
	m_masterVolume = 0;
	m_videoType = VT_DEFAULT;
	m_videoStyle = VS_NONE;
	m_videoRefreshRate = VR_NONE;
	m_monochromeRGB = Video::MONO_COLOR_DEFAULT;
	m_fullScreen_ShowSubunitStatus = false;
	m_enhanceDiskAccessSpeed = false;
	m_scrollLockToggle = 0;
	m_machineSpeed = 0;

	// Input
	m_joystickType[JN_JOYSTICK0] = 0;
	m_joystickType[JN_JOYSTICK1] = 0;
	m_pdlXTrim = 0;
	m_pdlYTrim = 0;
	m_autofire = 0;
	m_centeringControl = 0;
	m_cursorControl = 0;
	m_swapButtons0and1 = false;
	m_shiftKeyMod = false;
	m_hookSystemKeys = false;
	m_hookAltTab = false;
	m_hookAltGrControl = false;
	m_hookAltEnter = false;

	// Slots
	for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
	{
		m_Slot[slot] = CT_Empty;
		ResetAllCardOptions(slot);
	}
	m_SlotAux = CT_Empty;
	m_tfeVirtualDNS = false;
	m_RamWorksMemorySize = 0;
	m_serialPortItem = 0;
	m_mouseShowCrosshair = 0;
	m_mouseRestrictToWindow = 0;
	m_disk2Card.ForbidSaveDiskImageToRegistry();
	m_harddiskCard.ForbidSaveDiskImageToRegistry();

	// Advanced
	m_uSaveLoadStateMsg = 0;
	m_saveStateOnExit = false;
	m_enableTheFreezesF8Rom = 0;
	m_gameIOConnectorType = DT_EMPTY;
	m_NoSlotClock = false;
}

void CConfigNeedingRestart::ResetAllCardOptions(UINT slot)
{
	m_diskII13SectorFirmware[slot] = false;
	for (UINT i = DRIVE_1; i < NUM_DRIVES; i++)
		m_slotInfoForFDC[slot].pathname[i] = "";

	if (slot == SLOT7)
		m_appletini = AppletiniSettings{};
	m_hdcFirmware[slot] = HdcDefault;
	for (UINT i = HARDDISK_1; i < NUM_HARDDISKS; i++)
		m_slotInfoForHDC[slot].pathname[i] = "";

	m_SaturnMemorySize[slot] = 0;

	m_Mockingboard[slot].ssi263A = SSI263Empty;
	m_Mockingboard[slot].ssi263B = SSI263Empty;
	m_Mockingboard[slot].sc01 = SSI263Empty;
}

// Update from current global configuration
void CConfigNeedingRestart::Reload()
{
	// Configuration
	m_Apple2Type = GetApple2Type();
	m_CpuType = GetMainCpu();
	m_confirmReboot = GetFrame().g_bConfirmReboot;
	m_masterVolume = SpkrGetVolume();
	m_videoType = GetVideo().GetVideoType();
	m_videoStyle = GetVideo().GetVideoStyle();
	m_videoRefreshRate = GetVideo().GetVideoRefreshRate();
	m_monochromeRGB = GetVideo().GetMonochromeRGB();
	m_fullScreen_ShowSubunitStatus = GetFrame().GetFullScreenShowSubunitStatus();
	m_scrollLockToggle = GetPropertySheet().GetScrollLockToggle();
	m_enhanceDiskAccessSpeed = GetCardMgr().GetDisk2CardMgr().GetEnhanceDisk();
	m_machineSpeed = g_dwSpeed;

	// Input
	m_joystickType[JN_JOYSTICK0] = JoyGetJoyType(JN_JOYSTICK0);
	m_joystickType[JN_JOYSTICK1] = JoyGetJoyType(JN_JOYSTICK1);
	m_pdlXTrim = JoyGetTrim(true);
	m_pdlYTrim = JoyGetTrim(false);
	m_autofire = GetPropertySheet().GetAutofire();
	m_centeringControl = GetPropertySheet().GetJoystickCenteringControl();
	m_cursorControl = GetPropertySheet().GetJoystickCursorControl();
	m_swapButtons0and1 = GetPropertySheet().GetButtonsSwapState();
	m_shiftKeyMod = GetPropertySheet().GetShiftKeyMod();
	m_hookSystemKeys = GetPropertySheet().GetHookSystemKeys();
	m_hookAltTab = GetPropertySheet().GetHookAltTab();
	m_hookAltGrControl = GetPropertySheet().GetHookAltGrControl();
	m_hookAltEnter = GetPropertySheet().GetHookAltEnterForEmulation();

	// Slots
	CardManager& cardManager = GetCardMgr();
	for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
		m_Slot[slot] = cardManager.QuerySlot(slot);
	m_SlotAux = cardManager.QueryAux();

	for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
	{
		if (m_Slot[slot] == CT_Uthernet || m_Slot[slot] == CT_Uthernet2)
		{
			// Assume only one CT_Uthernet or CT_Uthernet2 inserted
			m_tfeInterface = PCapBackend::GetRegistryInterface(slot);
			m_tfeVirtualDNS = Uthernet2::GetRegistryVirtualDNS(slot);
		}
		else if (m_Slot[slot] == CT_Disk2)
		{
			Disk2InterfaceCard& card = dynamic_cast<Disk2InterfaceCard&>(cardManager.GetRef(slot));
			m_diskII13SectorFirmware[slot] = card.Get13SectorFirmware();

			for (UINT i = DRIVE_1; i < NUM_DRIVES; i++)
			{
				m_slotInfoForFDC[slot].pathname[i] = card.DiskGetFullPathName(i);
			}
		}
		else if (HarddiskInterfaceCard::SupportsDiskImages(m_Slot[slot]))
		{
			HarddiskInterfaceCard& card = dynamic_cast<HarddiskInterfaceCard&>(cardManager.GetRef(slot));
			if (m_Slot[slot] == CT_GenericHDD)
				m_hdcFirmware[slot] = card.GetHdcFirmwareMode();
			else
				m_appletini = static_cast<AppletiniCard&>(card).GetSettings();

			for (UINT i = HARDDISK_1; i < NUM_HARDDISKS; i++)
			{
				m_slotInfoForHDC[slot].pathname[i] = card.HarddiskGetFullPathName(i);
			}
		}
		else if (m_Slot[slot] == CT_Saturn128K)
		{
			m_SaturnMemorySize[slot] = dynamic_cast<Saturn128K&>(cardManager.GetRef(slot)).GetSaturnMemorySize();
		}
		else if (m_Slot[slot] == CT_MockingboardC || m_Slot[slot] == CT_Phasor)
		{
			MockingboardCard& card = dynamic_cast<MockingboardCard&>(cardManager.GetRef(slot));
			m_Mockingboard[slot].ssi263A = card.GetSocketSSI263(0);
			m_Mockingboard[slot].ssi263B = card.GetSocketSSI263(1);
			m_Mockingboard[slot].sc01 = card.GetSocketSC01();
		}
		else if (m_Slot[slot] == CT_Empty)
		{
			ResetAllCardOptions(slot);
		}
	}

	m_RamWorksMemorySize = GetRamWorksMemorySize();

	if (cardManager.IsParallelPrinterCardInstalled())
		m_parallelPrinterCard = *cardManager.GetParallelPrinterCard();	// copy object

	if (cardManager.IsSSCInstalled())
		m_serialPortItem = cardManager.GetSSC()->GetSerialPortItem();

	m_mouseShowCrosshair = GetPropertySheet().GetMouseShowCrosshair();
	m_mouseRestrictToWindow = GetPropertySheet().GetMouseRestrictToWindow();

	// Advanced
	m_uSaveLoadStateMsg = 0;
	m_saveStateOnExit = GetSaveStateOnExit();
	char ciderPressPathname[MAX_PATH];
	RegLoadString(REG_CONFIG, REGVALUE_CIDERPRESSLOC, true, ciderPressPathname, MAX_PATH, "");
	m_ciderPressPathname = ciderPressPathname;
	m_enableTheFreezesF8Rom = GetPropertySheet().GetTheFreezesF8Rom();
	m_gameIOConnectorType = GetCopyProtectionDongleType();
	m_NoSlotClock = MemHasNoSlotClock();
}

const CConfigNeedingRestart& CConfigNeedingRestart::operator= (const CConfigNeedingRestart& other)
{
	// Configuration
	m_Apple2Type = other.m_Apple2Type;
	m_CpuType = other.m_CpuType;
	m_confirmReboot = other.m_confirmReboot;
	m_masterVolume = other.m_masterVolume;
	m_videoType = other.m_videoType;
	m_videoStyle = other.m_videoStyle;
	m_videoRefreshRate = other.m_videoRefreshRate;
	m_monochromeRGB = other.m_monochromeRGB;
	m_fullScreen_ShowSubunitStatus = other.m_fullScreen_ShowSubunitStatus;
	m_enhanceDiskAccessSpeed = other.m_enhanceDiskAccessSpeed;
	m_scrollLockToggle = other.m_scrollLockToggle;
	m_machineSpeed = other.m_machineSpeed;

	// Input
	m_joystickType[JN_JOYSTICK0] = other.m_joystickType[JN_JOYSTICK0];
	m_joystickType[JN_JOYSTICK1] = other.m_joystickType[JN_JOYSTICK1];
	m_pdlXTrim = other.m_pdlXTrim;
	m_pdlYTrim = other.m_pdlYTrim;
	m_autofire = other.m_autofire;
	m_centeringControl = other.m_centeringControl;
	m_cursorControl = other.m_cursorControl;
	m_swapButtons0and1 = other.m_swapButtons0and1;
	m_shiftKeyMod = other.m_shiftKeyMod;
	m_hookSystemKeys = other.m_hookSystemKeys;
	m_hookAltTab = other.m_hookAltTab;
	m_hookAltGrControl = other.m_hookAltGrControl;
	m_hookAltEnter = other.m_hookAltEnter;

	// Slots
	memcpy(m_Slot, other.m_Slot, sizeof(m_Slot));
	m_SlotAux = other.m_SlotAux;
	m_tfeInterface = other.m_tfeInterface;
	m_tfeVirtualDNS = other.m_tfeVirtualDNS;
	m_RamWorksMemorySize = other.m_RamWorksMemorySize;
	m_appletini = other.m_appletini;
	memcpy(m_SaturnMemorySize, other.m_SaturnMemorySize, sizeof(m_SaturnMemorySize));
	m_parallelPrinterCard = other.m_parallelPrinterCard;
	m_serialPortItem = other.m_serialPortItem;
	m_mouseShowCrosshair = other.m_mouseShowCrosshair;
	m_mouseRestrictToWindow = other.m_mouseRestrictToWindow;
	memcpy(m_diskII13SectorFirmware, other.m_diskII13SectorFirmware, sizeof(m_diskII13SectorFirmware));
	memcpy(m_hdcFirmware, other.m_hdcFirmware, sizeof(m_hdcFirmware));
	memcpy(m_Mockingboard, other.m_Mockingboard, sizeof(m_Mockingboard));
	for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
	{
		for (UINT i = DRIVE_1; i < NUM_DRIVES; i++)
			m_slotInfoForFDC[slot].pathname[i] = other.m_slotInfoForFDC[slot].pathname[i];
		for (UINT i = HARDDISK_1; i < NUM_HARDDISKS; i++)
			m_slotInfoForHDC[slot].pathname[i] = other.m_slotInfoForHDC[slot].pathname[i];
	}

	// Advanced
	m_uSaveLoadStateMsg = other.m_uSaveLoadStateMsg;
	m_saveStateOnExit = other.m_saveStateOnExit;
	m_ciderPressPathname = other.m_ciderPressPathname;
	m_enableTheFreezesF8Rom = other.m_enableTheFreezesF8Rom;
	m_gameIOConnectorType = other.m_gameIOConnectorType;
	m_NoSlotClock = other.m_NoSlotClock;
	return *this;
}

bool CConfigNeedingRestart::operator== (const CConfigNeedingRestart& other) const
{
	// Ignore: (as they don't require the VM to be restarted)
	// . [Config] m_confirmReboot, m_masterVolume
	// . [Config] m_videoType, m_videoStyle, m_monochromeRGB, m_fullScreen_ShowSubunitStatus
	// . [Config] m_enhanceDiskAccessSpeed, m_scrollLockToggle, m_machineSpeed
	// . [Input] m_autofire, m_centeringControl, m_cursorControl, m_swapButtons0and1, m_shiftKeyMod
	// . [Input] m_hookSystemKeys, m_hookAltTab, m_hookAltGrControl, m_hookAltEnter
	// . [Input] m_joystickType[], m_pdlXTrim, m_pdlYTrim
	// . [Slots] m_parallelPrinterCard, m_mouseShowCrosshair, m_mouseRestrictToWindow
	// . [Advanced] m_uSaveLoadStateMsg, m_saveStateOnExit, m_ciderPressPathname, m_gameIOConnectorType

	const bool hasUthernet = HasUthernet();

	return	m_Apple2Type == other.m_Apple2Type &&
		m_CpuType == other.m_CpuType &&
		m_videoRefreshRate == other.m_videoRefreshRate &&
		memcmp(m_Slot, other.m_Slot, sizeof(m_Slot)) == 0 &&
		m_SlotAux == other.m_SlotAux &&
		(!hasUthernet || (m_tfeInterface == other.m_tfeInterface && m_tfeVirtualDNS == other.m_tfeVirtualDNS)) &&
		m_RamWorksMemorySize == other.m_RamWorksMemorySize &&
		(m_Slot[SLOT7] != CT_Appletini || m_appletini.ramWorksMB == other.m_appletini.ramWorksMB) &&
		memcmp(m_SaturnMemorySize, other.m_SaturnMemorySize, sizeof(m_SaturnMemorySize)) == 0 &&
		m_serialPortItem == other.m_serialPortItem &&
		memcmp(m_diskII13SectorFirmware, other.m_diskII13SectorFirmware, sizeof(m_diskII13SectorFirmware)) == 0 &&
		memcmp(m_hdcFirmware, other.m_hdcFirmware, sizeof(m_hdcFirmware)) == 0 &&
		memcmp(m_Mockingboard, other.m_Mockingboard, sizeof(m_Mockingboard)) == 0 &&
		m_enableTheFreezesF8Rom == other.m_enableTheFreezesF8Rom &&
		m_NoSlotClock == other.m_NoSlotClock;
}

bool CConfigNeedingRestart::operator!= (const CConfigNeedingRestart& other) const
{
	return !operator==(other);
}

void CConfigNeedingRestart::SetApple2Type(eApple2Type apple2Type)
{
	m_Apple2Type = apple2Type;
	if (apple2Type != A2TYPE_CLONE)
	{
		m_CpuType = ProbeMainCpuDefault(apple2Type);
	}
	else // A2TYPE_CLONE
	{
		// NB. A2TYPE_CLONE could be either 6502(Pravets) or 65C02(TK3000 //e)
		// - Set correctly in PageAdvanced.cpp for IDC_CLONETYPE
		m_CpuType = CPU_UNKNOWN;
	}

	if (IsApple2Original(apple2Type))
		m_Slot[SLOT0] = CT_Empty;
	else if (IsApple2PlusOrClone(apple2Type))
		m_Slot[SLOT0] = CT_LanguageCard;
	else
		m_Slot[SLOT0] = CT_LanguageCardIIe;
}

bool CConfigNeedingRestart::HasUthernet() const
{
	for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
	{
		if (m_Slot[slot] == CT_Uthernet || m_Slot[slot] == CT_Uthernet2)
			return true;
	}
	return false;
}

void CConfigNeedingRestart::SaveApple2Type(eApple2Type apple2Type)
{
	REGSAVE(REGVALUE_APPLE2_TYPE, apple2Type);
	LogFileOutput("Config: Apple2 Type changed to %d\n", apple2Type);
}

void CConfigNeedingRestart::SaveComputerType(eApple2Type apple2Type)
{
	if (apple2Type == A2TYPE_CLONE)	// Clone picked from Config tab, but no specific one picked from Advanced tab
		apple2Type = A2TYPE_PRAVETS82;

	SaveApple2Type(apple2Type);
}

void CConfigNeedingRestart::SaveCpuType(eCpuType cpuType)
{
	REGSAVE(REGVALUE_CPU_TYPE, cpuType);
}

void CConfigNeedingRestart::SetSlot(UINT slot, SS_CARDTYPE newCardType)
{
	if (slot <= SLOT7)
	{
		if (GetCardMgr().QuerySlot(slot) == newCardType)
			return;

		GetCardMgr().Insert(slot, newCardType);
	}
	else if (slot == SLOT_AUX)
	{
		if (GetCardMgr().QueryAux() == newCardType)
			return;

		GetCardMgr().InsertAux(newCardType);
	}
	else
	{
		_ASSERT(0);
	}
}

void CConfigNeedingRestart::ApplyForRestart(const CConfigNeedingRestart& oldConfig) const
{
	if (oldConfig.m_Apple2Type != m_Apple2Type)
		SaveComputerType(m_Apple2Type);

	if (oldConfig.m_CpuType != m_CpuType)
		SaveCpuType(m_CpuType);

	// For all slots (except aux) that have changed:
	// . first empty them
	// . then insert the new card
	// Reason: s1=empty, s2=SSC -> s1=SSC, s2=empty
	// . if we just insert, then we'll go via the intermediate state of "s1=SSC, s2=SSC" - but only 1 instance of SSC is permitted
	for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
	{
		if (oldConfig.m_Slot[slot] != m_Slot[slot])
			SetSlot(slot, CT_Empty);
	}

	for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
	{
		if (oldConfig.m_Slot[slot] != m_Slot[slot])
			SetSlot(slot, m_Slot[slot]);

		// Keep going, as card may not have changed, but card's config could have

		if (m_Slot[slot] == CT_Disk2)
		{
			if (oldConfig.m_diskII13SectorFirmware[slot] != m_diskII13SectorFirmware[slot])
				dynamic_cast<Disk2InterfaceCard&>(GetCardMgr().GetRef(slot)).Set13SectorFirmware(m_diskII13SectorFirmware[slot]);
		}

		if (m_Slot[slot] == CT_GenericHDD)
		{
			if (oldConfig.m_hdcFirmware[slot] != m_hdcFirmware[slot])
				dynamic_cast<HarddiskInterfaceCard&>(GetCardMgr().GetRef(slot)).SetHdcFirmwareMode(m_hdcFirmware[slot]);
		}

		if (m_Slot[slot] == CT_Appletini)
		{
			if (oldConfig.m_appletini.ramWorksMB != m_appletini.ramWorksMB)
			{
				AppletiniCard& card = dynamic_cast<AppletiniCard&>(GetCardMgr().GetRef(slot));
				AppletiniSettings settings = card.GetSettings();
				settings.ramWorksMB = m_appletini.ramWorksMB;
				card.ApplySettings(settings);
			}
		}

		if (m_Slot[slot] == CT_Uthernet || m_Slot[slot] == CT_Uthernet2)
		{
			// NB. Assume we don't have both cards inserted
			PCapBackend::SetRegistryInterface(slot, m_tfeInterface);
			Uthernet2::SetRegistryVirtualDNS(slot, m_tfeVirtualDNS);
		}

		if (m_Slot[slot] == CT_SSC)
		{
			if (oldConfig.m_serialPortItem != m_serialPortItem)
				GetCardMgr().GetSSC()->RescanCOMPortsAndSetSerialPortItem(m_serialPortItem);
		}

		if (m_Slot[slot] == CT_Saturn128K)
		{
			if (oldConfig.m_SaturnMemorySize[slot] != m_SaturnMemorySize[slot])
				dynamic_cast<Saturn128K&>(GetCardMgr().GetRef(slot)).SetSaturnMemorySize(m_SaturnMemorySize[slot]);
		}

		if (m_Slot[slot] == CT_MockingboardC || m_Slot[slot] == CT_Phasor)
		{
			if (oldConfig.m_Mockingboard[slot].ssi263A != m_Mockingboard[slot].ssi263A)
				dynamic_cast<MockingboardCard&>(GetCardMgr().GetRef(slot)).SetSocketSSI263(0, m_Mockingboard[slot].ssi263A);
			if (oldConfig.m_Mockingboard[slot].ssi263B != m_Mockingboard[slot].ssi263B)
				dynamic_cast<MockingboardCard&>(GetCardMgr().GetRef(slot)).SetSocketSSI263(1, m_Mockingboard[slot].ssi263B);
			if (oldConfig.m_Mockingboard[slot].sc01 != m_Mockingboard[slot].sc01)
				dynamic_cast<MockingboardCard&>(GetCardMgr().GetRef(slot)).SetSocketSC01(m_Mockingboard[slot].sc01);
		}
	}

	if (oldConfig.m_SlotAux != m_SlotAux)
	{
		::SetApple2Type(m_Apple2Type);	// Needed by InsertAux()
		SetSlot(SLOT_AUX, m_SlotAux);
	}

	if (oldConfig.m_RamWorksMemorySize != m_RamWorksMemorySize)
		SetRamWorksMemorySize(m_RamWorksMemorySize);

	if (oldConfig.m_videoRefreshRate != m_videoRefreshRate)
		REGSAVE(REGVALUE_VIDEO_REFRESH_RATE, m_videoRefreshRate);

	if (oldConfig.m_enableTheFreezesF8Rom != m_enableTheFreezesF8Rom)
		REGSAVE(REGVALUE_THE_FREEZES_F8_ROM, m_enableTheFreezesF8Rom);

	if (oldConfig.m_NoSlotClock != m_NoSlotClock)
		REGSAVE(REGVALUE_NO_SLOT_CLOCK, m_NoSlotClock);
}

std::string CConfigNeedingRestart::DescribeChanges(const CConfigNeedingRestart& oldConfig) const
{
	std::string strMsgMain;

	if (oldConfig.m_Apple2Type != m_Apple2Type)
		strMsgMain += ". Emulated computer has changed\n";

	if (oldConfig.m_CpuType != m_CpuType)
		strMsgMain += ". Emulated main CPU has changed\n";

	if (oldConfig.m_videoRefreshRate != m_videoRefreshRate)
		strMsgMain += ". Video refresh rate has changed\n";

	for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
	{
		if (oldConfig.m_Slot[slot] != m_Slot[slot])
			strMsgMain += DescribeSlotChange(oldConfig, slot);
	}

	if (oldConfig.m_SlotAux != m_SlotAux)
		strMsgMain += DescribeSlotChange(oldConfig, SLOT_AUX);
	else if (m_SlotAux == CT_RamWorksIII && oldConfig.m_RamWorksMemorySize != m_RamWorksMemorySize)
		strMsgMain += ". RamWorks III memory size changed\n";

	if (m_Slot[SLOT7] == CT_Appletini && oldConfig.m_appletini.ramWorksMB != m_appletini.ramWorksMB)
		strMsgMain += ". Appletini RamWorks configuration changed\n";

	if (memcmp(oldConfig.m_SaturnMemorySize, m_SaturnMemorySize, sizeof(oldConfig.m_SaturnMemorySize)) != 0)
	{
		for (UINT slot = SLOT0; slot < NUM_SLOTS; slot++)
		{
			if (oldConfig.m_Slot[slot] != m_Slot[slot])
				continue;

			if (oldConfig.m_SaturnMemorySize[slot] != m_SaturnMemorySize[slot])
			{
				strMsgMain += ". Slot ";
				strMsgMain += '0' + slot;
				strMsgMain += ": ";
				strMsgMain += "Saturn memory size has changed\n";
			}
		}
	}

	if (memcmp(oldConfig.m_Mockingboard, m_Mockingboard, sizeof(oldConfig.m_Mockingboard)) != 0)
		strMsgMain += ". Mockingboard/Phasor config has changed\n";

	if (memcmp(oldConfig.m_diskII13SectorFirmware, m_diskII13SectorFirmware, sizeof(oldConfig.m_diskII13SectorFirmware)) != 0)
		strMsgMain += ". Disk II firmware has changed\n";

	if (memcmp(oldConfig.m_hdcFirmware, m_hdcFirmware, sizeof(oldConfig.m_hdcFirmware)) != 0)
		strMsgMain += ". HDC firmware has changed\n";

	if (HasUthernet())
	{
		if (oldConfig.m_tfeInterface != m_tfeInterface)
			strMsgMain += ". Uthernet interface has changed\n";

		if (oldConfig.m_tfeVirtualDNS != m_tfeVirtualDNS)
			strMsgMain += ". Uthernet Virtual DNS has changed\n";
	}

	if (oldConfig.m_serialPortItem != m_serialPortItem)
		strMsgMain += ". SSC config has changed\n";

	if (oldConfig.m_enableTheFreezesF8Rom != m_enableTheFreezesF8Rom)
		strMsgMain += ". F8 ROM changed (The Freeze's F8 Rom)\n";

	if (oldConfig.m_NoSlotClock != m_NoSlotClock)
		strMsgMain += ". No-Slot clock has changed\n";

	return strMsgMain;
}

std::string CConfigNeedingRestart::DescribeSlotChange(const CConfigNeedingRestart& oldConfig, UINT slot) const
{
	std::string strMsg;
	SS_CARDTYPE oldCardType, newCardType;

	if (slot <= SLOT7)
	{
		strMsg = ". Slot ";
		strMsg += '0' + slot;
		strMsg += ": ";

		oldCardType = oldConfig.m_Slot[slot];
		newCardType = m_Slot[slot];
	}
	else if (slot == SLOT_AUX)
	{
		strMsg = ". Slot Aux: ";

		oldCardType = oldConfig.m_SlotAux;
		newCardType = m_SlotAux;
	}
	else
	{
		_ASSERT(0);
		return "Error: Illegal Slot!";
	}

	if (oldCardType == CT_LanguageCardIIe || newCardType == CT_LanguageCardIIe)
	{
		// Switch model: II/II+ (slot 0) <-> //e (no slot 0)
		if (newCardType == CT_LanguageCardIIe)
		{
			if (oldCardType != CT_Empty)
			{
				strMsg += Card::GetCardName(oldCardType);
				strMsg += " card removed\n";
			}
			else
			{
				strMsg = "";
			}
		}
		else
		{
			if (newCardType != CT_Empty)
			{
				strMsg += Card::GetCardName(newCardType);
				strMsg += " card added\n";
			}
			else
			{
				strMsg = "";
			}
		}
	}
	else if (oldCardType == CT_Empty || newCardType == CT_Empty)
	{
		if (newCardType == CT_Empty)
		{
			strMsg += Card::GetCardName(oldCardType);
			strMsg += " card removed\n";
		}
		else
		{
			strMsg += Card::GetCardName(newCardType);
			strMsg += " card added\n";
		}
	}
	else
	{
		strMsg += Card::GetCardName(oldCardType);
		strMsg += " card removed & ";
		strMsg += Card::GetCardName(newCardType);
		strMsg += " card added\n";
	}

	return strMsg;
}
