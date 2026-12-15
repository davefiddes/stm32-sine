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
 */
/*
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

#ifndef TESLAM3OILPUMP_H
#define TESLAM3OILPUMP_H

#include "linbus.h"
#include "oiltempcontroller.h"
#include <stdint.h>

class TeslaM3OilPump
{
public:
   TeslaM3OilPump();

   void SetLinInterface(LinBus* l);
   void Ms10Task();
   void Ms100Task();

private:
   void SendSpeedRequest();
   void ProcessStatusResponse();
   void CheckForFaults();
   void CheckFlowStatusLost();
   void CheckFaultStatusLost();

private:
   LinBus*           lin;
   uint8_t           tickCount;
   uint16_t          ticksSinceLastResponse;
   uint16_t          ticksSinceValidTemp;
   bool              oilTempValid;
   uint8_t           flowStatusMisses;
   uint8_t           faultStatusMisses;
   uint8_t           faultBitCount;
   uint8_t           cleanFaultCount;
   uint8_t           expectedReply;
   OilTempController oilTempController;
};

#endif // TESLAM3OILPUMP_H
