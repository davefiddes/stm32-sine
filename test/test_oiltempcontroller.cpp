/*
 * This file is part of the stm32-sine project.
 *
 * Copyright (C) 2025 David J. Fiddes <D.J@fiddes>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/* Unit tests for OilTempController to verify operation when idle, running and
 * at extremes of operation */

#include "oiltempcontroller.h"
#include "params.h"
#include "test.h"

class OilTempControllerTest : public UnitTest
{
public:
   OilTempControllerTest(const std::list<VoidFunction>* cases) : UnitTest(cases)
   {
   }

   void TestCaseSetup() override;
};

void OilTempControllerTest::TestCaseSetup()
{
   Param::LoadDefaults();

   // Configurable parameters for oil temp controller operation
   Param::SetInt(Param::tmpoilhigh, 60);
   Param::SetInt(Param::tmpoillow, 30);
   Param::SetInt(Param::pumpspeed, 55);
   Param::SetInt(Param::pumpspeedidle, 20);

   // Spot values
   Param::SetInt(Param::tmpoil, 25);
}

static void StartupHasMinimumPumpSpeed()
{
   OilTempController otc;

   // 0.9 LPM, never zero while the pump is meant to run
   ASSERT(otc.PumpSpeed() == 15);
}

static void IdleSpeedIsLow()
{
   OilTempController otc;

   otc.Ms100Task();

   ASSERT(otc.PumpSpeed() == 20);
}

static void NormalOperatingSpeedWhenInRunMode()
{
   OilTempController otc;
   Param::SetInt(Param::opmode, MOD_RUN);

   otc.Ms100Task();

   ASSERT(otc.PumpSpeed() == 55);
}

static void HotSpeedWhenHotInRunMode()
{
   OilTempController otc;
   Param::SetInt(Param::opmode, MOD_RUN);
   Param::SetInt(Param::tmpoil, 100);

   otc.Ms100Task();

   // 5.4 LPM, the highest normal demand. Never the maximum the byte can hold
   ASSERT(otc.PumpSpeed() == 90);
}

static void HotSpeedWhenHotButSwitchedOff()
{
   OilTempController otc;
   Param::SetInt(Param::tmpoil, 100);

   otc.Ms100Task();

   ASSERT(otc.PumpSpeed() == 90);
}

static void ConfiguredSpeedAboveHotSpeedIsNotReducedWhenHot()
{
   OilTempController otc;
   Param::SetInt(Param::opmode, MOD_RUN);
   Param::SetInt(Param::pumpspeed, 120);
   Param::SetInt(Param::tmpoil, 100);

   otc.Ms100Task();

   ASSERT(otc.PumpSpeed() == 120);
}

static void SpeedIsNeverAboveAbsoluteMaximum()
{
   OilTempController otc;
   Param::SetInt(Param::opmode, MOD_RUN);
   Param::SetInt(Param::tmpoil, 100);

   // Simulate an old value restored from flash, which skips the range check
   Param::SetInt(Param::pumpspeed, 255);
   otc.Ms100Task();

   ASSERT(otc.PumpSpeed() == 150);
}

static void SpeedIsNeverBelowMinimum()
{
   OilTempController otc;
   Param::SetInt(Param::opmode, MOD_RUN);

   // Simulate a zero restored from flash, which skips the range check
   Param::SetInt(Param::pumpspeed, 0);
   otc.Ms100Task();

   ASSERT(otc.PumpSpeed() == 15);
}

static void HotSpeedWhenOilTempNotValid()
{
   OilTempController otc;
   Param::SetInt(Param::opmode, MOD_RUN);

   // Cool oil reading, but it can't be trusted
   otc.SetOilTempValid(false);
   otc.Ms100Task();

   ASSERT(otc.PumpSpeed() == 90);
}

static void MidOperatingSpeedWhenMiddleTempAndRunning()
{
   OilTempController otc;
   Param::SetInt(Param::opmode, MOD_RUN);
   Param::SetInt(Param::tmpoil, 45);

   otc.Ms100Task();

   // Half way between 55 and the hot speed of 90
   ASSERT(otc.PumpSpeed() == 72);
}

static void HotSpeedWhenTempLimitsConfiguredWrong()
{
   OilTempController otc;
   Param::SetInt(Param::tmpoil, 45);
   Param::SetInt(Param::tmpoilhigh, 30);
   Param::SetInt(Param::tmpoillow, 60);

   otc.Ms100Task();

   ASSERT(otc.PumpSpeed() == 90);
}

REGISTER_TEST(
   OilTempControllerTest,
   StartupHasMinimumPumpSpeed,
   IdleSpeedIsLow,
   NormalOperatingSpeedWhenInRunMode,
   HotSpeedWhenHotInRunMode,
   HotSpeedWhenHotButSwitchedOff,
   ConfiguredSpeedAboveHotSpeedIsNotReducedWhenHot,
   SpeedIsNeverAboveAbsoluteMaximum,
   SpeedIsNeverBelowMinimum,
   HotSpeedWhenOilTempNotValid,
   MidOperatingSpeedWhenMiddleTempAndRunning,
   HotSpeedWhenTempLimitsConfiguredWrong);
