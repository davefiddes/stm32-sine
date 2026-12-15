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
/*
 * Controls the temperature of the oil (and thus motor) in the Tesla Model 3
 * Drive unit.
 */

#ifndef OILTEMPCONTROLLER_H
#define OILTEMPCONTROLLER_H

#include <stdint.h>

/**
 * \brief Control the temperature of the oil in the Tesla Model 3 Drive Unit
 * by adjusting the speed of the electric oil pump
 *
 * Parameters used:
 *    tmpoillow - Temp below which the pump runs at nominal speed
 *    tmpoilhigh - Temp above which the pump runs at its hot speed
 *    pumpspeedidle - Nominal pump speed to use when not running
 *    pumpspeed - Nominal pump speed when running normally
 *
 * Pump speeds are in units of 0.06 litres per minute. The hot speed is 90
 * (5.4 LPM) or the nominal speed if that is higher. Nothing is ever
 * requested below 15 (0.9 LPM) or above 150 (9.0 LPM). Above tmpoilhigh the
 * speed holds at the hot speed, so a nominal speed below 90 has no effect
 * there. If the oil temperature is not valid the hot speed is used.
 *
 * Spot values used:
 *    tmpoil - Current oil temperature
 *    opmode - Current operation mode
 */
class OilTempController
{
public:
   OilTempController();

   uint8_t PumpSpeed() const;
   void    SetOilTempValid(bool valid);
   void    Ms100Task();

private:
   uint8_t ComputePumpSpeed(
      int16_t tmpoil,
      int16_t tmpoilhigh,
      int16_t tmpoillow,
      uint8_t pumpspeedlower);

private:
   uint8_t m_currentSpeed;
   bool    m_oilTempValid;
};

#endif // OILTEMPCONTROLLER_H
