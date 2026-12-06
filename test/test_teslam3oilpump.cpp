/*
 * This file is part of the stm32-sine project.
 *
 * Copyright (C) 2026 Damien Maguire <info@evbmw.com>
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

/* Unit tests for TeslaM3OilPump. A fake LIN bus records what the controller
 * sends and plays back canned pump responses, so the frame contents, the
 * polling order and the handling of the pump's replies can be checked on a
 * PC. This does not show how a real pump behaves. */

#include "digio.h"
#include "errormessage.h"
#include "linbus.h"
#include "params.h"
#include "teslam3oilpump.h"
#include "test.h"
#include <string.h>
#include <vector>

// Last error posted, from the ErrorMessage stub in test_vcu.cpp
extern ERROR_MESSAGE_NUM errorMessage;

DigIo DigIo::lin_wake;
DigIo DigIo::lin_nslp;

// One request sent by the controller
struct LinRequest
{
   int     tick;
   uint8_t id;
   uint8_t len;
   uint8_t data[8];
};

// State of the fake LIN bus
static std::vector<LinRequest> requests;
static uint8_t pumpResponse[64][8]; // Canned 8 byte reply per frame id
static uint8_t pendingId = 0;       // Frame id with a reply waiting
static bool    pumpSilent = false;  // Pump does not answer at all
static int     currentTick = 0;

LinBus::LinBus() : hw(nullptr)
{
}

void LinBus::Request(uint8_t id, uint8_t* data, uint8_t len)
{
   LinRequest r = { currentTick, id, len, { 0 } };
   if (len > 0)
      memcpy(r.data, data, len);
   requests.push_back(r);

   // A header only request asks the pump to answer
   pendingId = (len == 0 && !pumpSilent) ? id : 0;
   if (pendingId)
      memcpy(&recvBuffer[payloadIndex], pumpResponse[id], 8);
}

bool LinBus::HasReceived(uint8_t id, uint8_t)
{
   return pendingId == id;
}

static LinBus lin;

class TeslaM3OilPumpTest : public UnitTest
{
public:
   TeslaM3OilPumpTest(const std::list<VoidFunction>* cases) : UnitTest(cases)
   {
   }

   void TestCaseSetup() override;
};

// Set what the pump reports: oil temp byte (degC + 40), flow byte and the
// first four bytes of the 0x32 fault/status frame
static void SetPumpReplies(uint8_t temp, uint8_t flow, uint32_t faults)
{
   memset(pumpResponse, 0, sizeof(pumpResponse));
   pumpResponse[0x2A][1] = flow;
   pumpResponse[0x2A][3] = temp;
   pumpResponse[0x32][0] = faults & 0xFF;
   pumpResponse[0x32][1] = (faults >> 8) & 0xFF;
   pumpResponse[0x32][2] = (faults >> 16) & 0xFF;
   pumpResponse[0x32][3] = (faults >> 24) & 0xFF;
   pumpResponse[0x30][0] = 121; // 12.1V
}

void TeslaM3OilPumpTest::TestCaseSetup()
{
   Param::LoadDefaults();
   requests.clear();
   pendingId = 0;
   pumpSilent = false;
   currentTick = 0;
   errorMessage = ERROR_NONE;
   SetPumpReplies(60 + 40, 40, 0);
}

// Run the controller for a number of 10ms ticks, as the scheduler would
static void RunTicks(TeslaM3OilPump& pump, int ticks)
{
   for (int i = 0; i < ticks; i++)
   {
      pump.Ms10Task();
      currentTick++;
      if ((currentTick % 10) == 0)
         pump.Ms100Task();
   }
}

// Most recent speed command sent
static const LinRequest& LastSpeedCommand()
{
   static LinRequest none = { 0, 0, 0, { 0 } };
   for (auto it = requests.rbegin(); it != requests.rend(); ++it)
      if (it->id == 0x0A)
         return *it;
   return none;
}

static void SpeedCommandIsFullLengthWithNoTempAtStart()
{
   TeslaM3OilPump pump;
   pump.SetLinInterface(&lin);

   RunTicks(pump, 1);

   const LinRequest& cmd = LastSpeedCommand();
   bool restZero = true;
   for (int i = 2; i < 8; i++)
      restZero = restZero && cmd.data[i] == 0;

   ASSERT(cmd.id == 0x0A && cmd.len == 8);
   ASSERT(cmd.data[0] == 0xFF);
   ASSERT(restZero);
}

static void PollsStatusFramesInOemOrder()
{
   TeslaM3OilPump pump;
   pump.SetLinInterface(&lin);

   RunTicks(pump, 10);

   const uint8_t order[] = { 0x0A, 0x2A, 0x32, 0x30, 0x31 };
   bool ok = requests.size() == 5;
   for (size_t i = 0; ok && i < 5; i++)
      ok = requests[i].id == order[i] && requests[i].tick == int(i * 2);

   ASSERT(ok);
}

static void ByteZeroCarriesOilTempOnceKnown()
{
   TeslaM3OilPump pump;
   pump.SetLinInterface(&lin);

   RunTicks(pump, 20);

   ASSERT(Param::GetInt(Param::tmpoil) == 60);
   ASSERT(LastSpeedCommand().data[0] == 100);
}

static void StatusFramesAreDecoded()
{
   TeslaM3OilPump pump;
   pump.SetLinInterface(&lin);
   SetPumpReplies(60 + 40, 50, 0x8001A55A);

   RunTicks(pump, 10);

   ASSERT(Param::GetFloat(Param::pmpflow) > 2.9f &&
          Param::GetFloat(Param::pmpflow) < 3.1f);
   ASSERT(Param::GetInt(Param::pmpflags) == 0xA55A);
   ASSERT(Param::GetInt(Param::pmpflags2) == 0x8001);
   ASSERT(Param::GetInt(Param::upmp) == 12);
}

static void NoReadingTempIsIgnored()
{
   TeslaM3OilPump pump;
   pump.SetLinInterface(&lin);
   SetPumpReplies(70 + 40, 40, 0);
   RunTicks(pump, 20);

   // A short spell of "no reading" keeps the last good value
   SetPumpReplies(0xFF, 0xFF, 0);
   RunTicks(pump, 100);

   ASSERT(Param::GetInt(Param::tmpoil) == 70);
   ASSERT(LastSpeedCommand().data[0] == 110);
   ASSERT(LastSpeedCommand().data[1] <= 90);
   ASSERT(errorMessage == ERROR_NONE);
}

static void StaleTempTimesOut()
{
   TeslaM3OilPump pump;
   pump.SetLinInterface(&lin);
   SetPumpReplies(30 + 40, 40, 0);
   RunTicks(pump, 20);

   // The pump keeps answering but never sends a temperature again
   SetPumpReplies(0xFF, 40, 0);
   RunTicks(pump, 320);

   ASSERT(LastSpeedCommand().data[0] == 0xFF);
   ASSERT(Param::GetInt(Param::tmpoil) == -30);
   ASSERT(errorMessage == ERR_OILPUMPFAULT);
   // Unknown temperature runs the pump at its hot speed (5.4 LPM)
   ASSERT(LastSpeedCommand().data[1] == 90);
}

static void TempRecoversAfterTimeout()
{
   TeslaM3OilPump pump;
   pump.SetLinInterface(&lin);
   SetPumpReplies(0xFF, 40, 0);
   RunTicks(pump, 320);

   SetPumpReplies(30 + 40, 40, 0);
   RunTicks(pump, 20);

   ASSERT(Param::GetInt(Param::tmpoil) == 30);
   ASSERT(LastSpeedCommand().data[0] == 70);
}

static void SilentPumpTimesOut()
{
   TeslaM3OilPump pump;
   pump.SetLinInterface(&lin);
   RunTicks(pump, 20);

   pumpSilent = true;
   RunTicks(pump, 520);

   ASSERT(LastSpeedCommand().data[0] == 0xFF);
   ASSERT(Param::GetInt(Param::tmpoil) == -30);
   ASSERT(errorMessage == ERR_OILPUMPFAULT);
}

REGISTER_TEST(
   TeslaM3OilPumpTest,
   SpeedCommandIsFullLengthWithNoTempAtStart,
   PollsStatusFramesInOemOrder,
   ByteZeroCarriesOilTempOnceKnown,
   StatusFramesAreDecoded,
   NoReadingTempIsIgnored,
   StaleTempTimesOut,
   TempRecoversAfterTimeout,
   SilentPumpTimesOut);
