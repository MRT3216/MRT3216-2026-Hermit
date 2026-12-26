package frc.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

class AllianceFlipUtilTest {
    private static final double kEps = 1e-9;

    @BeforeAll
    static void initHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @AfterEach
    void reset() {
        setStation(AllianceStationID.Unknown);
    }

    private static void setStation(AllianceStationID station) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
        DriverStation.refreshData();
    }

    @Test
    void doesNotFlipOnBlue() {
        setStation(AllianceStationID.Blue1);
        assertFalse(AllianceFlipUtil.shouldFlip());
    }

    @Test
    void flipsOnRed() {
        setStation(AllianceStationID.Red2);
        assertTrue(AllianceFlipUtil.shouldFlip());
    }

    @Test
    void doesNotFlipWithNoAlliance() {
        setStation(AllianceStationID.Unknown);
        assertTrue(DriverStation.getAlliance().isEmpty());
        assertFalse(AllianceFlipUtil.shouldFlip());
    }

    @Test
    void rotationFlipsOnRedAndPassesThroughOnBlue() {
        Rotation2d r = Rotation2d.fromDegrees(30);

        setStation(AllianceStationID.Blue3);
        assertEquals(r, AllianceFlipUtil.apply(r));

        setStation(AllianceStationID.Red3);
        assertEquals(-150.0, AllianceFlipUtil.apply(r).getDegrees(), kEps);
    }
}
