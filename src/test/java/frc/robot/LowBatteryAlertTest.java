// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/**
 * {@link Robot#lowBatteryAlertOn}: the alert is for a battery that has sat disabled, not for a
 * voltage sag while driving, and it clears once the voltage recovers.
 */
class LowBatteryAlertTest {
    @Test
    void enabledAndSaggingIsOff() {
        // Hard driving sags a healthy battery below 11.8 V within seconds; that is not the alert.
        assertFalse(Robot.lowBatteryAlertOn(true, 11.0, 10.0, false));
        assertFalse(Robot.lowBatteryAlertOn(true, 11.0, 10.0, true));
    }

    @Test
    void disabledAndLowLongEnoughTurnsOn() {
        assertTrue(Robot.lowBatteryAlertOn(false, 11.0, 2.0, false));
    }

    @Test
    void disabledAndLowBrieflyStaysOff() {
        assertFalse(Robot.lowBatteryAlertOn(false, 11.0, 1.0, false));
    }

    @Test
    void recoveredVoltageClears() {
        assertFalse(Robot.lowBatteryAlertOn(false, 12.5, 10.0, true));
    }

    @Test
    void insideTheMarginKeepsThePreviousState() {
        // Between the threshold and threshold + margin the alert does not flap.
        assertTrue(Robot.lowBatteryAlertOn(false, 12.0, 10.0, true));
        assertFalse(Robot.lowBatteryAlertOn(false, 12.0, 10.0, false));
    }
}
