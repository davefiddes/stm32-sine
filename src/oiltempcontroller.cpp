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

#include "oiltempcontroller.h"
#include "my_math.h"
#include "params.h"

//! \brief Absolute maximum pump speed we will ever command. The speed byte is
//! in units of 0.06 litres per minute (LPM) so 150 is 9.0 LPM, the highest
//! flow the original Tesla firmware asks for
static const uint8_t MaxPumpSpeed = 150;

//! \brief Pump speed the temperature controller ramps up to when the oil is
//! hot. 90 is 5.4 LPM, the highest normal demand in the original Tesla
//! firmware. It is never lower than the configured pump speed
static const uint8_t HotPumpSpeed = 90;

//! \brief Lowest pump speed we will command while the pump is meant to run.
//! 15 is 0.9 LPM, the lowest flow the original Tesla firmware asks for
static const uint8_t MinPumpSpeed = 15;

/**
 * \brief Keep a configured pump speed inside the permitted range
 *
 * Parameters restored from flash are not range checked, so an old saved value
 * (e.g. 255 from earlier firmware) could otherwise get through.
 */
static uint8_t LimitPumpSpeed(int speed)
{
   return MAX(int(MinPumpSpeed), MIN(speed, int(MaxPumpSpeed)));
}

/**
 * \brief Initialise the oil temperature controller
 */
OilTempController::OilTempController()
: m_currentSpeed(MinPumpSpeed), m_oilTempValid(true)
{
}

/**
 * \brief Tell the controller whether the oil temperature can be trusted
 *
 * When it can't, the pump is run at its hot speed so the motor keeps being
 * cooled, rather than relying on an old or missing reading.
 */
void OilTempController::SetOilTempValid(bool valid)
{
   m_oilTempValid = valid;
}

/**
 * \brief Return the current pump speed
 */
uint8_t OilTempController::PumpSpeed() const
{
   return m_currentSpeed;
}

/**
 * \brief Update the oil temperature controller state
 */
void OilTempController::Ms100Task()
{
   int16_t tmpoil = Param::GetInt(Param::tmpoil);
   int16_t tmpoilhigh = Param::GetInt(Param::tmpoilhigh);
   int16_t tmpoillow = Param::GetInt(Param::tmpoillow);
   uint8_t pumpspeed = LimitPumpSpeed(Param::GetInt(Param::pumpspeed));
   uint8_t pumpspeedidle = LimitPumpSpeed(Param::GetInt(Param::pumpspeedidle));

   // No trustworthy temperature: behave as if the oil is hot
   if (!m_oilTempValid)
      tmpoil = tmpoilhigh;

   // Fix possible misconfiguration of temperature limits in such a way that
   // the pump runs faster
   tmpoillow = MIN(tmpoillow, tmpoilhigh);

   // Determine desired pump speed based on oil temperature and operation mode
   if (Param::GetInt(Param::opmode) == MOD_OFF)
   {
      m_currentSpeed =
         ComputePumpSpeed(tmpoil, tmpoillow, tmpoilhigh, pumpspeedidle);
   }
   else
   {
      m_currentSpeed =
         ComputePumpSpeed(tmpoil, tmpoillow, tmpoilhigh, pumpspeed);
   }
}

/**
 * \brief Compute the desired pump speed based on oil temperature
 *
 * \param tmpoil Current oil temperature
 * \param tmpoillow Lower temperature threshold
 * \param tmpoilhigh Upper temperature threshold
 * \param pumpspeedlower Pump speed at lower temperature threshold
 *
 * \return Desired pump speed
 */
uint8_t OilTempController::ComputePumpSpeed(
   int16_t tmpoil,
   int16_t tmpoillow,
   int16_t tmpoilhigh,
   uint8_t pumpspeedlower)
{
   // Never ask for less than the user configured, and always stay between
   // the minimum and absolute maximum
   pumpspeedlower = LimitPumpSpeed(pumpspeedlower);
   uint8_t hotspeed = MAX(pumpspeedlower, HotPumpSpeed);

   if (tmpoil >= tmpoilhigh)
   {
      return hotspeed;
   }
   else if (tmpoil <= tmpoillow)
   {
      return pumpspeedlower;
   }
   else
   {
      // Linear interpolation between lower and upper speed
      float ratio = float(tmpoil - tmpoillow) / float(tmpoilhigh - tmpoillow);
      return pumpspeedlower + uint8_t(ratio * (hotspeed - pumpspeedlower));
   }
}
