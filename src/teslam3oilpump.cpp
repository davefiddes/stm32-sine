/*
 * This file is part of the stm32-sine project.
 *
 * Copyright (C) 2018 Johannes Huebner <dev@johanneshuebner.com>
 * Copyright (C) 2025 Damien Maguire <info@evbmw.com>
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
 *
 * Controls the 12V electric oil pump in the Tesla Model 3 Drive unit and reads
 * back information.
 *
 * LIN bus speed is 19.2kbps and uses protocol 2.1.
 * Message interval is 20ms from Master (inverter) to Slave (pump) and vice
 * versa. Message ID 0x0A from Inverter to Pump is a full 8 byte frame:
 *   byte 0 - oil temperature in degC with a +40 offset (0xFF = not known)
 *   byte 1 - commanded flow, 0.06 litres per minute (LPM) per bit
 *   bytes 2 to 7 - always zero
 *
 * Pump responds on 0x2A
 * Pump state in byte 0 bits 0 to 2 (7 = not available), fault in bit 3.
 * Flow actually delivered on byte 1 (0.06 LPM per bit, 0xFF = not known).
 * Oil pressure on byte 2 (2kPa per bit).
 * Oil temp on byte 3 offset -40 in degC (0xFF = not known).
 * Pump responds on 0x32
 * Fault/status bit field: all 16 bits of bytes 0 and 1, and the low 12 bits
 * of bytes 2 and 3 (individual bit meanings not known).
 * Pump responds on 0x30
 * Pump supply voltage in byte 0 multiply by 0.1. VDC.
 * Pump motor RPM in the low 13 bits of bytes 4 and 5. 5=msb. 1 RPM per bit,
 * 0x1FFF = not available.
 * Pump responds on 0x31
 * Phase voltage in byte 0 multiply by 0.1. Four temperatures in bytes 3 to 6
 * offset -40 in degC (which temperature is which is not known). 0xFF in any
 * of these = not available. Bytes 1, 2 and 7 are not decoded.
 *
 * The frame format, the 0.06 LPM/bit scale, the polling order, the 20ms
 * spacing and the status decoding come from a static analysis of the
 * original Tesla drive unit firmware. None of it has been checked against a
 * real pump.
 */

#include "teslam3oilpump.h"
#include "digio.h"
#include "errormessage.h"
#include "my_math.h"
#include "params.h"
#include <libopencm3/stm32/usart.h>

// LIN protocol PID definitions

static const uint8_t SpeedRequestPID = 0x0A;
//! \brief The pump expects a full length frame, not just the bytes we use
static const uint8_t SpeedRequestLen = 8;

static const uint8_t FlowPressureTempStatusPID = 0x2A;
static const uint8_t FlowPressureTempStatusLen = 8;

static const uint8_t FaultStatusPID = 0x32;
static const uint8_t FaultStatusLen = 8;

static const uint8_t VoltageSpeedStatusPID = 0x30;
static const uint8_t VoltageSpeedStatusLen = 8;

static const uint8_t ExtraStatusPID = 0x31;
static const uint8_t ExtraStatusLen = 8;

//! \brief Aim for a 100ms loop duration
static const uint8_t MaxLoopTicks = 10;

//! \brief Value the pump uses in a byte to mean "no reading available"
static const uint8_t NotAvailable = 0xFF;

//! \brief Pump RPM is a 13 bit value. All ones means "no reading available"
static const uint16_t RpmMask = 0x1FFF;

//! \brief Pump state value meaning "not available"
static const uint8_t StateNotAvailable = 7;

//! \brief Only these bits of 0x32 bytes 2 and 3 are read by the original
//! firmware. The top four bits are ignored
static const uint16_t FaultFlags2Mask = 0x0FFF;

//! \brief Number of polls in a row without a good reply before a status frame
//! is treated as lost (about 1 second). Same count as the original firmware
static const uint8_t LostFramePolls = 10;

//! \brief Number of 0x2A replies in a row with the fault bit set before we
//! log an oil pump fault (about 5 seconds). Same count as the original
//! firmware
static const uint8_t FaultBitPolls = 50;

//! \brief Number of clean 0x32 replies in a row before latched fault/status
//! bits are cleared (about 1 second). Same count as the original firmware
static const uint8_t CleanFaultPolls = 10;

//! \brief Offset of the temperature bytes (raw value = degC + 40)
static const int TempOffset = 40;

//! \brief Litres per minute represented by each bit of a flow byte
static const float FlowPerBit = 0.06;

//! \brief Maximum time we are prepared to wait for a valid response from the
//! pump in 10ms ticks
static const uint16_t StatusTimeout = 500;

//! \brief How long we accept no valid oil temperature from the pump before
//! treating the temperature as unknown, in 10ms ticks (3 seconds). The pump
//! reports temperature every 100ms, so this is about 30 missed readings in a
//! row: long enough to ride out the odd bad frame, short compared with how
//! quickly oil temperature can change. This is our choice, not a Tesla value
static const uint16_t OilTempTimeout = 300;

//! \brief Lowest permitted oil temperature
static const int MinimumOilTemp = -30;

/**
 * \brief Initialise the oil pump controller
 */
TeslaM3OilPump::TeslaM3OilPump()
: lin(nullptr), tickCount(0), ticksSinceLastResponse(0),
  ticksSinceValidTemp(0), oilTempValid(false), flowStatusMisses(0),
  faultStatusMisses(0), faultBitCount(0), cleanFaultCount(0),
  expectedReply(0), oilTempController()
{
}

/**
 * \brief Configure the LIN interface
 */
void TeslaM3OilPump::SetLinInterface(LinBus* l)
{
   lin = l;

   // Turn on the LIN transceiver
   DigIo::lin_wake.Clear();
   DigIo::lin_nslp.Set();

   // We know nothing about the pump state until it answers
   Param::SetInt(Param::pmpstate, StateNotAvailable);
}

/**
 * \brief Run the LIN state machine to send commands to the pump and retrieve
 * its status
 */
void TeslaM3OilPump::Ms10Task()
{
   ProcessStatusResponse();

   // Statically schedule requests in the same order as the original Tesla
   // firmware: speed command, then the four status frames. Each request gets
   // a 20ms slot (two 10ms ticks) which is plenty for a max length LIN frame
   switch (tickCount)
   {
   case 0:
      SendSpeedRequest();
      expectedReply = 0;
      break;

   case 2:
      lin->Request(FlowPressureTempStatusPID, 0, 0);
      expectedReply = FlowPressureTempStatusPID;
      CheckFlowStatusLost();
      break;

   case 4:
      lin->Request(FaultStatusPID, 0, 0);
      expectedReply = FaultStatusPID;
      CheckFaultStatusLost();
      break;

   case 6:
      lin->Request(VoltageSpeedStatusPID, 0, 0);
      expectedReply = VoltageSpeedStatusPID;
      break;

   case 8:
      lin->Request(ExtraStatusPID, 0, 0);
      expectedReply = ExtraStatusPID;
      break;

   default:
      break;
   }

   tickCount++;
   if (tickCount >= MaxLoopTicks)
      tickCount = 0;

   CheckForFaults();
}

/**
 * \brief Send the currently required pump speed and oil temperature to the
 * pump
 *
 * The pump wants a full 8 byte frame. Byte 0 carries the oil temperature
 * (+40 offset) and byte 1 the flow request. The remaining bytes are zero.
 */
void TeslaM3OilPump::SendSpeedRequest()
{
   uint8_t lindata[SpeedRequestLen] = { 0 };

   if (oilTempValid)
   {
      // Pass on the oil temperature the pump reported. Keep it clear of the
      // "not available" marker value
      int tmpoil = Param::GetInt(Param::tmpoil) + TempOffset;
      lindata[0] = MAX(0, MIN(tmpoil, NotAvailable - 1));
   }
   else
   {
      // We have not heard a valid temperature from the pump (yet)
      lindata[0] = NotAvailable;
   }

   lindata[1] = oilTempController.PumpSpeed();
   lin->Request(SpeedRequestPID, lindata, sizeof(lindata));
}

/**
 * \brief Process status responses from the pump updating spot values as
 * required
 */
void TeslaM3OilPump::ProcessStatusResponse()
{
   // A reply stays in the receive buffer until the next request. Only handle
   // it once so the counters below count replies, not 10ms ticks
   if (expectedReply == 0)
      return;

   if (lin->HasReceived(FlowPressureTempStatusPID, FlowPressureTempStatusLen))
   {
      expectedReply = 0;
      uint8_t* data = lin->GetReceivedBytes();

      // Motor oil temperature
      // The pump sends 0xFF when it has no reading. Ignore it rather than
      // treating it as a very hot oil temperature (which would send the pump
      // to maximum speed)
      if (data[3] != NotAvailable)
      {
         // We limit to a minimum value to avoid underflowing the common
         // OI CAN map temp offset
         int tmpoil = MAX(MinimumOilTemp, data[3] - TempOffset);
         Param::SetInt(Param::tmpoil, tmpoil);
         oilTempValid = true;
         ticksSinceValidTemp = 0;
      }

      // Flow the pump is actually delivering. This shows whether the pump is
      // following the speed we ask for
      if (data[1] != NotAvailable)
         Param::SetFloat(Param::pmpflow, data[1] * FlowPerBit);

      // Motor oil pressure in psi
      Param::SetFloat(Param::oilpres, (data[2] * 2) * 0.14503);

      // Pump state (bits 0 to 2) and pump fault bit (bit 3)
      bool faultBit = (data[0] & 0x08) != 0;
      Param::SetInt(Param::pmpstate, data[0] & 0x07);
      Param::SetInt(Param::pmpfault, faultBit);

      // Only log a fault once the pump has reported it for many replies in a
      // row, like the original firmware. This only logs the error, it does
      // not derate the drive
      if (!faultBit)
      {
         faultBitCount = 0;
      }
      else if (faultBitCount < FaultBitPolls)
      {
         faultBitCount++;
         if (faultBitCount == FaultBitPolls)
            ErrorMessage::Post(ERR_OILPUMPFAULT);
      }

      flowStatusMisses = 0;
      ticksSinceLastResponse = 0;
   }
   else if (lin->HasReceived(FaultStatusPID, FaultStatusLen))
   {
      expectedReply = 0;
      uint8_t* data = lin->GetReceivedBytes();

      // Fault/status bit field. It is split into two 16 bit values as a
      // spot value cannot hold all of it. The meaning of the bits is not
      // known so they are only shown, never used to raise an error.
      // Like the original firmware, a bit stays set (latched) once seen and
      // all bits clear only after several clean replies in a row
      uint16_t flags = (data[1] << 8) | data[0];
      uint16_t flags2 = ((data[3] << 8) | data[2]) & FaultFlags2Mask;

      if (flags != 0 || flags2 != 0)
      {
         cleanFaultCount = 0;
         Param::SetInt(Param::pmpflags, Param::GetInt(Param::pmpflags) | flags);
         Param::SetInt(
            Param::pmpflags2, Param::GetInt(Param::pmpflags2) | flags2);
      }
      else if (cleanFaultCount < CleanFaultPolls)
      {
         cleanFaultCount++;
         if (cleanFaultCount == CleanFaultPolls)
         {
            Param::SetInt(Param::pmpflags, 0);
            Param::SetInt(Param::pmpflags2, 0);
         }
      }

      faultStatusMisses = 0;
      ticksSinceLastResponse = 0;
   }
   else if (lin->HasReceived(VoltageSpeedStatusPID, VoltageSpeedStatusLen))
   {
      expectedReply = 0;
      uint8_t* data = lin->GetReceivedBytes();

      // Oil pump 12V supply Voltage. Keep the last good value if the pump
      // has no reading
      if (data[0] != NotAvailable)
         Param::SetFloat(Param::upmp, data[0] * 0.1);

      // Oil pump RPM. Only the low 13 bits are speed. Keep the last good
      // value if the pump has no reading, the same as for the temperatures
      uint16_t rpm = ((data[5] << 8) | data[4]) & RpmMask;
      if (rpm != RpmMask)
         Param::SetInt(Param::pmprev, rpm);

      ticksSinceLastResponse = 0;
   }
   else if (lin->HasReceived(ExtraStatusPID, ExtraStatusLen))
   {
      expectedReply = 0;
      uint8_t* data = lin->GetReceivedBytes();

      // Pump phase voltage
      if (data[0] != NotAvailable)
         Param::SetFloat(Param::upmpphs, data[0] * 0.1);

      // Four pump temperatures. Which part of the pump each one measures is
      // not known. Limited like the oil temperature to avoid underflowing
      // the common OI CAN map temp offset
      const Param::PARAM_NUM temps[] = {
         Param::pmptemp1, Param::pmptemp2, Param::pmptemp3, Param::pmptemp4
      };

      for (int i = 0; i < 4; i++)
      {
         if (data[3 + i] != NotAvailable)
            Param::SetInt(
               temps[i], MAX(MinimumOilTemp, data[3 + i] - TempOffset));
      }

      // The original firmware does not supervise this frame so it does not
      // count as a sign of life from the pump
   }
}

/**
 * \brief Called each time 0x2A is polled. If the pump has not answered it
 * for a while, show the pump state as not available
 */
void TeslaM3OilPump::CheckFlowStatusLost()
{
   if (flowStatusMisses < LostFramePolls)
   {
      flowStatusMisses++;
   }
   else
   {
      Param::SetInt(Param::pmpstate, StateNotAvailable);
      Param::SetInt(Param::pmpfault, 0);
      faultBitCount = 0;
   }
}

/**
 * \brief Called each time 0x32 is polled. If the pump has not answered it
 * for a while, clear the fault/status bits as they are no longer known
 */
void TeslaM3OilPump::CheckFaultStatusLost()
{
   if (faultStatusMisses < LostFramePolls)
   {
      faultStatusMisses++;
   }
   else
   {
      Param::SetInt(Param::pmpflags, 0);
      Param::SetInt(Param::pmpflags2, 0);
      cleanFaultCount = 0;
   }
}

/**
 * \brief Check to see if we are receiving timely status responses
 */
void TeslaM3OilPump::CheckForFaults()
{
   // The pump can keep answering while sending "no reading" for temperature.
   // Don't keep using an old temperature in that case
   if (ticksSinceValidTemp < OilTempTimeout)
   {
      ticksSinceValidTemp++;
   }
   else if (ticksSinceValidTemp == OilTempTimeout)
   {
      // Advance beyond the timeout to avoid posting the error repeatedly
      ticksSinceValidTemp++;

      // Log the oil pump fault. Posting it does not derate the drive
      ErrorMessage::Post(ERR_OILPUMPFAULT);

      // Send 0xFF to the pump and run it at its hot speed. Setting the
      // lowest temperature stops the oil temperature derate acting on a
      // frozen value, the same as when the pump stops answering
      oilTempValid = false;
      Param::SetInt(Param::tmpoil, MinimumOilTemp);
   }

   if (ticksSinceLastResponse < StatusTimeout)
   {
      ticksSinceLastResponse++;
   }
   else if (ticksSinceLastResponse == StatusTimeout)
   {
      // Advance beyond the timeout to avoid posting the error repeatedly
      ticksSinceLastResponse++;

      ErrorMessage::Post(ERR_OILPUMPFAULT);

      // Set default values to indicate a fault condition
      Param::SetInt(Param::tmpoil, MinimumOilTemp);
      Param::SetInt(Param::oilpres, 0);
      Param::SetInt(Param::upmp, 0);
      Param::SetInt(Param::pmprev, 0);
      Param::SetInt(Param::pmpflow, 0);
      Param::SetInt(Param::pmpflags, 0);
      Param::SetInt(Param::pmpflags2, 0);

      // The temperature we have is no longer trustworthy. Tell the pump so
      oilTempValid = false;
   }
}

/**
 * \brief Update the oil temperature controller state at a more leisurely
 * rate
 */
void TeslaM3OilPump::Ms100Task()
{
   oilTempController.SetOilTempValid(oilTempValid);
   oilTempController.Ms100Task();
}